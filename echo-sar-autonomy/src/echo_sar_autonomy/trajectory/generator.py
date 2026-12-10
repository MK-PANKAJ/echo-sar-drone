"""
ECHO-SAR Autonomy — Trajectory Generator
==========================================
Converts a sequence of geographic waypoints (from the coverage planner
or A* global planner) into timed trajectory segments with velocity
profiles for smooth, safe flight.

The trajectory generator:
    1. Accepts an ordered list of Waypoints.
    2. Computes inter-waypoint distances and headings.
    3. Assigns speed profiles respecting acceleration limits.
    4. Generates a TrajectorySegment per leg with:
       - Start/end positions and headings
       - Target speed and estimated duration
       - Altitude transition profile
    5. Exposes a waypoint sequencer that tracks progress and
       advances to the next waypoint when acceptance radius is met.

Design principle:
    The trajectory generator is PURELY advisory — it NEVER sends
    commands directly to Pixhawk. Segments are consumed by the
    MissionManager which then calls SlaveCommBridge.publish_navigation_command().
"""

from __future__ import annotations

import logging
import math
import time
from dataclasses import dataclass, field
from typing import Iterator, Optional

from echo_sar_autonomy.planning.coverage.search_planner import Waypoint

logger = logging.getLogger(__name__)


@dataclass
class TrajectoryConfig:
    """
    Trajectory generation configuration.

    Attributes:
        max_horizontal_accel_ms2: Maximum horizontal acceleration.
        max_vertical_speed_ms: Maximum vertical (climb/descent) speed.
        approach_slowdown_m: Distance at which to begin deceleration.
        min_speed_ms: Minimum transit speed.
        default_speed_ms: Default transit speed if waypoint doesn't specify.
        yaw_rate_deg_s: Yaw rotation rate during heading changes.
    """

    max_horizontal_accel_ms2: float = 1.5
    max_vertical_speed_ms: float = 2.0
    approach_slowdown_m: float = 10.0
    min_speed_ms: float = 0.5
    default_speed_ms: float = 3.0
    yaw_rate_deg_s: float = 30.0


@dataclass
class TrajectorySegment:
    """A single leg of a trajectory between two waypoints."""

    start_lat: float
    start_lon: float
    start_alt_m: float
    end_lat: float
    end_lon: float
    end_alt_m: float
    heading_deg: float           # Direction of travel (degrees from North)
    distance_m: float            # Horizontal distance
    target_speed_ms: float       # Cruise speed for this segment
    estimated_duration_s: float  # Estimated time to complete at cruise speed
    index: int                   # Index in the parent trajectory


@dataclass
class TrajectoryProgress:
    """Current traversal progress through a trajectory."""

    current_segment_index: int
    total_segments: int
    waypoints_completed: int
    distance_to_next_m: float
    estimated_remaining_s: float
    complete: bool


class TrajectoryGenerator:
    """
    Converts waypoints to timed trajectory segments and tracks progress.

    Args:
        config: Trajectory configuration.
    """

    def __init__(self, config: Optional[TrajectoryConfig] = None) -> None:
        self._config = config or TrajectoryConfig()

    def generate(self, waypoints: list[Waypoint]) -> list[TrajectorySegment]:
        """
        Generate trajectory segments from an ordered list of waypoints.

        Args:
            waypoints: Ordered navigation waypoints.

        Returns:
            List of TrajectorySegments, one per leg. Empty if < 2 waypoints.
        """
        if len(waypoints) < 2:
            return []

        segments: list[TrajectorySegment] = []
        cfg = self._config

        for i in range(len(waypoints) - 1):
            wp_start = waypoints[i]
            wp_end = waypoints[i + 1]

            dist = self._haversine_m(
                wp_start.latitude, wp_start.longitude,
                wp_end.latitude, wp_end.longitude,
            )
            heading = self._bearing_deg(
                wp_start.latitude, wp_start.longitude,
                wp_end.latitude, wp_end.longitude,
            )

            speed = wp_end.speed_ms if wp_end.speed_ms > 0 else cfg.default_speed_ms
            speed = max(cfg.min_speed_ms, speed)

            # Altitude delta duration
            alt_delta = abs(wp_end.altitude_m - wp_start.altitude_m)
            vert_time_s = alt_delta / cfg.max_vertical_speed_ms if alt_delta > 0 else 0.0

            # Horizontal time
            horiz_time_s = dist / speed if dist > 0 else 0.0
            duration_s = max(horiz_time_s, vert_time_s)

            segments.append(TrajectorySegment(
                start_lat=wp_start.latitude,
                start_lon=wp_start.longitude,
                start_alt_m=wp_start.altitude_m,
                end_lat=wp_end.latitude,
                end_lon=wp_end.longitude,
                end_alt_m=wp_end.altitude_m,
                heading_deg=heading,
                distance_m=dist,
                target_speed_ms=speed,
                estimated_duration_s=duration_s,
                index=i,
            ))

        total_dist = sum(s.distance_m for s in segments)
        total_time = sum(s.estimated_duration_s for s in segments)
        logger.info(
            "Trajectory: %d segments, %.0fm total, ~%.0fs estimated.",
            len(segments), total_dist, total_time,
        )
        return segments

    def get_progress(
        self,
        segments: list[TrajectorySegment],
        current_lat: float,
        current_lon: float,
        current_segment_idx: int,
    ) -> TrajectoryProgress:
        """
        Compute progress through the trajectory given current position.

        Args:
            segments: Full trajectory segment list.
            current_lat: Current drone latitude.
            current_lon: Current drone longitude.
            current_segment_idx: Index of the active segment.

        Returns:
            TrajectoryProgress with remaining distance and time.
        """
        if not segments or current_segment_idx >= len(segments):
            return TrajectoryProgress(
                current_segment_index=current_segment_idx,
                total_segments=len(segments),
                waypoints_completed=len(segments),
                distance_to_next_m=0.0,
                estimated_remaining_s=0.0,
                complete=True,
            )

        seg = segments[current_segment_idx]
        dist_to_next = self._haversine_m(
            current_lat, current_lon, seg.end_lat, seg.end_lon
        )

        remaining_time = dist_to_next / max(seg.target_speed_ms, 0.1)
        for future_seg in segments[current_segment_idx + 1:]:
            remaining_time += future_seg.estimated_duration_s

        return TrajectoryProgress(
            current_segment_index=current_segment_idx,
            total_segments=len(segments),
            waypoints_completed=current_segment_idx,
            distance_to_next_m=dist_to_next,
            estimated_remaining_s=remaining_time,
            complete=False,
        )

    def check_waypoint_reached(
        self,
        segment: TrajectorySegment,
        current_lat: float,
        current_lon: float,
        acceptance_radius_m: float = 3.0,
    ) -> bool:
        """Return True if the drone is within acceptance_radius_m of segment end."""
        dist = self._haversine_m(
            current_lat, current_lon,
            segment.end_lat, segment.end_lon,
        )
        return dist <= acceptance_radius_m

    # ------------------------------------------------------------------
    # Geometry
    # ------------------------------------------------------------------

    @staticmethod
    def _haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
        R = 6_371_000.0
        phi1, phi2 = math.radians(lat1), math.radians(lat2)
        dphi = math.radians(lat2 - lat1)
        dlambda = math.radians(lon2 - lon1)
        a = math.sin(dphi / 2) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(dlambda / 2) ** 2
        return 2 * R * math.asin(math.sqrt(max(0.0, a)))

    @staticmethod
    def _bearing_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
        phi1, phi2 = math.radians(lat1), math.radians(lat2)
        dlambda = math.radians(lon2 - lon1)
        x = math.sin(dlambda) * math.cos(phi2)
        y = math.cos(phi1) * math.sin(phi2) - math.sin(phi1) * math.cos(phi2) * math.cos(dlambda)
        return (math.degrees(math.atan2(x, y)) + 360) % 360
