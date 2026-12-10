"""
ECHO-SAR Autonomy — Geofence
==============================
Enforces geographic boundaries to keep the drone within
the authorized operational area.

The geofence is a combination of:
    1. Circular exclusion zone (radius from home position).
    2. Polygon boundary (defined by the mission search area + buffer).
    3. Altitude ceiling (hard maximum altitude).
    4. No-fly zones (static exclusion regions, e.g., populated areas).

The geofence is evaluated BEFORE any navigation command is forwarded
to the Flight layer. Commands that would violate the geofence are
rejected and replaced with a hold/hover command.

Types of violations:
    BOUNDARY_BREACH    — Would exit the defined mission area.
    ALTITUDE_CEILING   — Would exceed maximum altitude.
    NO_FLY_ZONE        — Would enter a designated exclusion zone.
    HOME_DISTANCE      — Would exceed maximum distance from home.
"""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass, field
from enum import Enum, auto
from typing import Optional

logger = logging.getLogger(__name__)


class GeofenceViolationType(Enum):
    NONE = auto()
    BOUNDARY_BREACH = auto()
    ALTITUDE_CEILING = auto()
    NO_FLY_ZONE = auto()
    HOME_DISTANCE = auto()


@dataclass
class GeofenceViolation:
    violation_type: GeofenceViolationType
    description: str
    suggested_action: str = "HOVER"


@dataclass
class GeofenceConfig:
    """
    Geofence configuration.

    Attributes:
        max_distance_from_home_m: Maximum allowed distance from home (meters).
        max_altitude_m: Maximum altitude above takeoff point (meters).
        boundary_buffer_m: Buffer inside the boundary polygon (meters).
        enable_polygon_fence: Whether to enforce the polygon boundary.
        enable_home_distance_fence: Whether to enforce max home distance.
    """

    max_distance_from_home_m: float = 500.0
    max_altitude_m: float = 120.0
    boundary_buffer_m: float = 5.0
    enable_polygon_fence: bool = True
    enable_home_distance_fence: bool = True


@dataclass
class NoFlyZone:
    """A circular no-fly exclusion zone."""

    center_lat: float
    center_lon: float
    radius_m: float
    description: str = ""


class Geofence:
    """
    Enforces geographic boundaries for the drone.

    Args:
        config: Geofence configuration.
        home_lat: Home/takeoff latitude.
        home_lon: Home/takeoff longitude.
    """

    def __init__(
        self,
        config: Optional[GeofenceConfig] = None,
        home_lat: float = 0.0,
        home_lon: float = 0.0,
    ) -> None:
        self._config = config or GeofenceConfig()
        self._home_lat = home_lat
        self._home_lon = home_lon
        self._boundary_lats: list[float] = []
        self._boundary_lons: list[float] = []
        self._no_fly_zones: list[NoFlyZone] = []

    def set_boundary(self, lats: list[float], lons: list[float]) -> None:
        """Set the mission polygon boundary."""
        if len(lats) < 3 or len(lats) != len(lons):
            logger.error("Invalid boundary polygon — must have at least 3 matching points.")
            return
        self._boundary_lats = list(lats)
        self._boundary_lons = list(lons)
        logger.info("Geofence boundary set: %d vertices.", len(lats))

    def add_no_fly_zone(self, zone: NoFlyZone) -> None:
        """Add a circular no-fly exclusion zone."""
        self._no_fly_zones.append(zone)
        logger.info(
            "No-fly zone added: %s at (%.6f, %.6f) r=%.0fm",
            zone.description, zone.center_lat, zone.center_lon, zone.radius_m,
        )

    def check(
        self,
        lat: float,
        lon: float,
        altitude_m: float,
    ) -> GeofenceViolation:
        """
        Check whether a target position violates the geofence.

        Args:
            lat: Target latitude.
            lon: Target longitude.
            altitude_m: Target altitude (relative to home).

        Returns:
            GeofenceViolation with type NONE if safe, or the violation type if not.
        """
        # Altitude ceiling check
        if altitude_m > self._config.max_altitude_m:
            return GeofenceViolation(
                violation_type=GeofenceViolationType.ALTITUDE_CEILING,
                description=f"Target altitude {altitude_m:.1f}m exceeds ceiling {self._config.max_altitude_m:.1f}m.",
                suggested_action="DESCEND",
            )

        # Home distance check
        if self._config.enable_home_distance_fence:
            dist = self._haversine_m(self._home_lat, self._home_lon, lat, lon)
            if dist > self._config.max_distance_from_home_m:
                return GeofenceViolation(
                    violation_type=GeofenceViolationType.HOME_DISTANCE,
                    description=f"Target is {dist:.0f}m from home, exceeds limit {self._config.max_distance_from_home_m:.0f}m.",
                    suggested_action="HOVER",
                )

        # No-fly zones check
        for zone in self._no_fly_zones:
            dist = self._haversine_m(zone.center_lat, zone.center_lon, lat, lon)
            if dist < zone.radius_m:
                return GeofenceViolation(
                    violation_type=GeofenceViolationType.NO_FLY_ZONE,
                    description=f"Target is inside no-fly zone '{zone.description}' ({dist:.0f}m from center).",
                    suggested_action="AVOID",
                )

        # Polygon boundary check
        if (
            self._config.enable_polygon_fence
            and len(self._boundary_lats) >= 3
            and not self._point_in_polygon(lat, lon)
        ):
            return GeofenceViolation(
                violation_type=GeofenceViolationType.BOUNDARY_BREACH,
                description=f"Target ({lat:.6f}, {lon:.6f}) is outside the mission boundary.",
                suggested_action="HOVER",
            )

        return GeofenceViolation(
            violation_type=GeofenceViolationType.NONE,
            description="Position within geofence.",
        )

    def _point_in_polygon(self, lat: float, lon: float) -> bool:
        """Ray casting algorithm for point-in-polygon test."""
        n = len(self._boundary_lats)
        inside = False
        j = n - 1
        for i in range(n):
            xi, yi = self._boundary_lats[i], self._boundary_lons[i]
            xj, yj = self._boundary_lats[j], self._boundary_lons[j]
            if ((xi > lat) != (xj > lat)) and (
                lon < (yj - yi) * (lat - xi) / (xj - xi) + yi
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
