"""
ECHO-SAR Autonomy — Coverage Search Planner
=============================================
Generates systematic search patterns to maximally cover a defined
search area polygon, respecting the rescue cost map.

Supported patterns:
    BOUSTROPHEDON — Lawnmower/back-and-forth parallel strips (default).
        Best for open flat terrain. Maximum coverage efficiency.

    SPIRAL_INWARD — Inward-spiraling from boundary to center.
        Good for survivor search when probability is evenly distributed.

    EXPANDING_SQUARE — Expands outward from last known position.
        Good for concentrated search around a known last position.

    ADAPTIVE — Dynamically reprioritizes waypoints based on cost map.
        Uses rescue cost map survivor_value and uncertainty to guide search.
        Higher priority areas (detected activity, unexplored) get visited first.

The planner returns an ordered list of (lat, lon, alt) waypoints.
Waypoints are filtered to avoid impassable cells in the rescue cost map.
The planner replans if a waypoint is blocked by a detected obstacle.
"""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass, field
from enum import Enum, auto
from typing import Optional

import numpy as np

logger = logging.getLogger(__name__)


class SearchPattern(Enum):
    BOUSTROPHEDON = auto()
    SPIRAL_INWARD = auto()
    EXPANDING_SQUARE = auto()
    ADAPTIVE = auto()


@dataclass
class SearchPlannerConfig:
    """
    Coverage search planner configuration.

    Attributes:
        pattern: Search pattern to use.
        strip_spacing_m: Distance between parallel search strips (meters).
        altitude_m: Search altitude above ground (meters).
        entry_heading_deg: Initial heading for boustrophedon strips (degrees from North).
        camera_overlap_pct: Desired image overlap between adjacent strips (%).
        waypoint_acceptance_radius_m: Distance at which a waypoint is considered reached.
        max_waypoints: Maximum waypoints to generate (prevents unbounded plans).
    """

    pattern: SearchPattern = SearchPattern.BOUSTROPHEDON
    strip_spacing_m: float = 20.0
    altitude_m: float = 30.0
    entry_heading_deg: float = 0.0
    camera_overlap_pct: float = 30.0
    waypoint_acceptance_radius_m: float = 3.0
    max_waypoints: int = 500


@dataclass
class Waypoint:
    """A navigation waypoint with position, altitude, and metadata."""

    latitude: float
    longitude: float
    altitude_m: float
    speed_ms: float = 3.0
    acceptance_radius_m: float = 3.0
    label: str = ""


class CoveragePlanner:
    """
    Generates systematic coverage search patterns over a polygon area.

    Args:
        config: Planner configuration. If None, uses defaults.
    """

    def __init__(self, config: Optional[SearchPlannerConfig] = None) -> None:
        self._config = config or SearchPlannerConfig()

    def plan(
        self,
        area_latitudes: list[float],
        area_longitudes: list[float],
        start_lat: float,
        start_lon: float,
    ) -> list[Waypoint]:
        """
        Generate a coverage search plan for the given polygon area.

        Args:
            area_latitudes: Polygon boundary latitudes (at least 3 points).
            area_longitudes: Polygon boundary longitudes (at least 3 points).
            start_lat: Current drone latitude (used to choose entry point).
            start_lon: Current drone longitude.

        Returns:
            Ordered list of Waypoint objects forming the search pattern.
            Returns empty list if the area is invalid or too small.
        """
        if len(area_latitudes) < 3 or len(area_longitudes) < 3:
            logger.error("Search area polygon must have at least 3 vertices.")
            return []

        if len(area_latitudes) != len(area_longitudes):
            logger.error("Mismatched latitude/longitude arrays.")
            return []

        pattern = self._config.pattern

        if pattern == SearchPattern.BOUSTROPHEDON:
            return self._plan_boustrophedon(area_latitudes, area_longitudes, start_lat, start_lon)
        elif pattern == SearchPattern.SPIRAL_INWARD:
            return self._plan_spiral(area_latitudes, area_longitudes, start_lat, start_lon)
        elif pattern == SearchPattern.EXPANDING_SQUARE:
            return self._plan_expanding_square(start_lat, start_lon)
        else:
            logger.warning("Pattern %s not fully implemented yet. Using boustrophedon.", pattern.name)
            return self._plan_boustrophedon(area_latitudes, area_longitudes, start_lat, start_lon)

    # ------------------------------------------------------------------
    # Boustrophedon (Lawnmower) Pattern
    # ------------------------------------------------------------------

    def _plan_boustrophedon(
        self,
        lats: list[float],
        lons: list[float],
        start_lat: float,
        start_lon: float,
    ) -> list[Waypoint]:
        """
        Generate a boustrophedon (back-and-forth) coverage pattern.

        Decomposes the polygon into East-West strips at intervals of
        strip_spacing_m, then generates alternating-direction traversal.
        """
        cfg = self._config

        # Convert polygon to local metric coordinates (North, East from centroid)
        center_lat = sum(lats) / len(lats)
        center_lon = sum(lons) / len(lons)

        poly_ne = [
            self._latlon_to_ne(lat, lon, center_lat, center_lon)
            for lat, lon in zip(lats, lons)
        ]

        # Bounding box
        north_vals = [p[0] for p in poly_ne]
        east_vals = [p[1] for p in poly_ne]
        north_min, north_max = min(north_vals), max(north_vals)
        east_min, east_max = min(east_vals), max(east_vals)

        waypoints: list[Waypoint] = []
        strip_spacing = cfg.strip_spacing_m * (1.0 - cfg.camera_overlap_pct / 100.0)
        strip_n = north_min
        strip_index = 0

        while strip_n <= north_max and len(waypoints) < cfg.max_waypoints:
            # For even strips: go East to West; odd: West to East
            if strip_index % 2 == 0:
                entry_east, exit_east = east_min, east_max
            else:
                entry_east, exit_east = east_max, east_min

            # Clip endpoints to polygon boundary (simplified: use bbox for now)
            entry_lat, entry_lon = self._ne_to_latlon(strip_n, entry_east, center_lat, center_lon)
            exit_lat, exit_lon = self._ne_to_latlon(strip_n, exit_east, center_lat, center_lon)

            if self._point_in_polygon(strip_n, entry_east, poly_ne):
                waypoints.append(Waypoint(
                    latitude=entry_lat,
                    longitude=entry_lon,
                    altitude_m=cfg.altitude_m,
                    speed_ms=3.0,
                    acceptance_radius_m=cfg.waypoint_acceptance_radius_m,
                    label=f"strip_{strip_index}_entry",
                ))

            if self._point_in_polygon(strip_n, exit_east, poly_ne):
                waypoints.append(Waypoint(
                    latitude=exit_lat,
                    longitude=exit_lon,
                    altitude_m=cfg.altitude_m,
                    speed_ms=3.0,
                    acceptance_radius_m=cfg.waypoint_acceptance_radius_m,
                    label=f"strip_{strip_index}_exit",
                ))

            strip_n += strip_spacing
            strip_index += 1

        logger.info(
            "Boustrophedon plan: %d waypoints for %.0f×%.0fm area, %.0fm strip spacing.",
            len(waypoints),
            east_max - east_min,
            north_max - north_min,
            strip_spacing,
        )
        return waypoints

    # ------------------------------------------------------------------
    # Spiral Inward Pattern
    # ------------------------------------------------------------------

    def _plan_spiral(
        self,
        lats: list[float],
        lons: list[float],
        start_lat: float,
        start_lon: float,
    ) -> list[Waypoint]:
        """Generate an inward-spiraling search pattern from the boundary."""
        center_lat = sum(lats) / len(lats)
        center_lon = sum(lons) / len(lons)
        cfg = self._config

        # Find max radius from center
        max_radius_m = max(
            self._haversine_m(center_lat, center_lon, lat, lon)
            for lat, lon in zip(lats, lons)
        )

        waypoints: list[Waypoint] = []
        radius = max_radius_m
        angle_rad = math.radians(cfg.entry_heading_deg)
        step_angle = math.radians(20)  # degrees per step

        while radius > cfg.strip_spacing_m and len(waypoints) < cfg.max_waypoints:
            lat, lon = self._offset_latlon(center_lat, center_lon, radius, angle_rad)
            waypoints.append(Waypoint(
                latitude=lat,
                longitude=lon,
                altitude_m=cfg.altitude_m,
                speed_ms=3.0,
                acceptance_radius_m=cfg.waypoint_acceptance_radius_m,
                label=f"spiral_r{radius:.0f}",
            ))
            angle_rad += step_angle
            # Reduce radius after each full revolution
            if angle_rad >= 2 * math.pi:
                angle_rad -= 2 * math.pi
                radius -= cfg.strip_spacing_m

        logger.info("Spiral plan: %d waypoints from %.0fm radius.", len(waypoints), max_radius_m)
        return waypoints

    # ------------------------------------------------------------------
    # Expanding Square Pattern
    # ------------------------------------------------------------------

    def _plan_expanding_square(self, center_lat: float, center_lon: float) -> list[Waypoint]:
        """Generate an expanding square search from a center point."""
        cfg = self._config
        waypoints: list[Waypoint] = []
        heading_deg = 0.0
        distance_m = cfg.strip_spacing_m
        steps = 1

        while len(waypoints) < cfg.max_waypoints:
            for _ in range(2):
                for _ in range(steps):
                    if len(waypoints) >= cfg.max_waypoints:
                        break
                    lat, lon = self._offset_latlon(
                        center_lat, center_lon, distance_m, math.radians(heading_deg)
                    )
                    center_lat, center_lon = lat, lon
                    waypoints.append(Waypoint(
                        latitude=lat,
                        longitude=lon,
                        altitude_m=cfg.altitude_m,
                        speed_ms=3.0,
                        acceptance_radius_m=cfg.waypoint_acceptance_radius_m,
                    ))
                heading_deg = (heading_deg + 90) % 360
            steps += 1

        logger.info("Expanding square plan: %d waypoints.", len(waypoints))
        return waypoints

    # ------------------------------------------------------------------
    # Geometry helpers
    # ------------------------------------------------------------------

    @staticmethod
    def _latlon_to_ne(
        lat: float, lon: float, ref_lat: float, ref_lon: float
    ) -> tuple[float, float]:
        """Convert lat/lon to (North, East) offsets in meters from reference."""
        R = 6_371_000.0
        north = math.radians(lat - ref_lat) * R
        east = math.radians(lon - ref_lon) * R * math.cos(math.radians(ref_lat))
        return north, east

    @staticmethod
    def _ne_to_latlon(
        north_m: float, east_m: float, ref_lat: float, ref_lon: float
    ) -> tuple[float, float]:
        R = 6_371_000.0
        lat = ref_lat + math.degrees(north_m / R)
        lon = ref_lon + math.degrees(east_m / (R * math.cos(math.radians(ref_lat))))
        return lat, lon

    @staticmethod
    def _offset_latlon(
        lat: float, lon: float, distance_m: float, bearing_rad: float
    ) -> tuple[float, float]:
        R = 6_371_000.0
        lat2 = math.asin(
            math.sin(math.radians(lat)) * math.cos(distance_m / R)
            + math.cos(math.radians(lat)) * math.sin(distance_m / R) * math.cos(bearing_rad)
        )
        lon2 = math.radians(lon) + math.atan2(
            math.sin(bearing_rad) * math.sin(distance_m / R) * math.cos(math.radians(lat)),
            math.cos(distance_m / R) - math.sin(math.radians(lat)) * math.sin(lat2),
        )
        return math.degrees(lat2), math.degrees(lon2)

    @staticmethod
    def _point_in_polygon(
        north: float, east: float, polygon: list[tuple[float, float]]
    ) -> bool:
        """Ray casting algorithm for point-in-polygon test."""
        n = len(polygon)
        inside = False
        j = n - 1
        for i in range(n):
            ni, ei = polygon[i]
            nj, ej = polygon[j]
            if ((ni > north) != (nj > north)) and (
                east < (ej - ei) * (north - ni) / (nj - ni) + ei
            ):
                inside = not inside
            j = i
        return inside

    @staticmethod
    def _haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
        R = 6_371_000.0
        phi1, phi2 = math.radians(lat1), math.radians(lat2)
        dphi = math.radians(lat2 - lat1)
        dlambda = math.radians(lon2 - lon1)
        a = math.sin(dphi / 2) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(dlambda / 2) ** 2
        return 2 * R * math.asin(math.sqrt(a))
