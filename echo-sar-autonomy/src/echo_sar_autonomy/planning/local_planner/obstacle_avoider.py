"""
ECHO-SAR Autonomy — Local Obstacle Avoider
============================================
Reactive obstacle avoidance using LiDAR sector analysis.

Receives obstacle proximity data from the Intelligence LiDAR processor
and modifies incoming velocity commands to avoid collisions.

Strategy — Vector Field Histogram (VFH-lite):
    1. Divide LiDAR scan into N angular sectors (default: 36 × 10°).
    2. Mark sectors as BLOCKED (obstacle within safety_clearance_m).
    3. Mark sectors as CLEAR (no obstacle within look-ahead_m).
    4. Find the steering direction closest to the goal heading
       that passes through a CLEAR sector.
    5. Output a modified velocity command with the safe heading.

Safety layers:
    - STOP zone (< stop_distance_m): Zero all horizontal velocity. Hold altitude.
    - BRAKE zone (< brake_distance_m): Reduce speed proportionally to distance.
    - STEER zone (< steer_distance_m): Redirect velocity around obstacle.
    - CLEAR zone: Pass velocity through unchanged.

IMPORTANT:
    This module operates on NED velocity commands from the Mission Manager.
    It does NOT generate RTH or emergency land — those are handled by the
    SlaveWatchdog and SafetyCommandValidator respectively.
    It ONLY modifies velocity magnitude and direction.
"""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass
from typing import Optional

import numpy as np

logger = logging.getLogger(__name__)


@dataclass
class ObstacleAvoiderConfig:
    """
    Local obstacle avoider configuration.

    Attributes:
        stop_distance_m: Distance at which to zero horizontal velocity.
        brake_distance_m: Distance at which to start reducing speed.
        steer_distance_m: Distance at which to start steering around obstacle.
        look_ahead_m: Maximum range to consider for avoidance.
        n_sectors: Number of angular sectors for VFH analysis.
        min_clear_sectors: Minimum consecutive clear sectors to consider a gap navigable.
    """

    stop_distance_m: float = 1.5
    brake_distance_m: float = 3.0
    steer_distance_m: float = 5.0
    look_ahead_m: float = 8.0
    n_sectors: int = 36          # 36 sectors × 10° = 360°
    min_clear_sectors: int = 3   # Minimum 30° clear gap to navigate through


@dataclass
class AvoidanceResult:
    """Result of obstacle avoidance computation."""

    vn_ms: float          # Safe north velocity (m/s)
    ve_ms: float          # Safe east velocity (m/s)
    vd_ms: float          # Vertical velocity (pass-through)
    modified: bool        # True if original velocity was changed
    action: str           # "PASS", "BRAKE", "STEER", "STOP"
    nearest_obstacle_m: float


class LocalObstacleAvoider:
    """
    Reactive obstacle avoidance using VFH sector analysis.

    Consumes LiDAR scan data and modifies velocity commands
    to maintain safe clearance from detected obstacles.

    Args:
        config: Avoider configuration. If None, uses defaults.
    """

    def __init__(self, config: Optional[ObstacleAvoiderConfig] = None) -> None:
        self._config = config or ObstacleAvoiderConfig()
        self._latest_ranges: Optional[np.ndarray] = None
        self._latest_angles: Optional[np.ndarray] = None
        self._sector_costs: np.ndarray = np.zeros(self._config.n_sectors)

    def update_scan(self, angles_rad: np.ndarray, ranges_m: np.ndarray) -> None:
        """
        Update the obstacle map from a new LiDAR scan.

        Call this from the LiDAR processor callback before calling avoid().

        Args:
            angles_rad: Array of beam angles in radians [0, 2π].
            ranges_m: Array of range readings in meters.
        """
        self._latest_angles = angles_rad
        self._latest_ranges = ranges_m
        self._sector_costs = self._compute_sector_costs(angles_rad, ranges_m)

    def avoid(
        self,
        vn_ms: float,
        ve_ms: float,
        vd_ms: float,
        goal_heading_deg: Optional[float] = None,
    ) -> AvoidanceResult:
        """
        Apply obstacle avoidance to a velocity command.

        Args:
            vn_ms: Commanded north velocity (m/s).
            ve_ms: Commanded east velocity (m/s).
            vd_ms: Commanded down velocity (m/s).
            goal_heading_deg: Desired heading (degrees from North). If None,
                derived from vn/ve.

        Returns:
            AvoidanceResult with safe velocity and action taken.
        """
        if self._latest_ranges is None:
            # No scan data yet — pass through unchanged
            return AvoidanceResult(vn_ms, ve_ms, vd_ms, False, "PASS", float("inf"))

        cfg = self._config
        nearest = self._nearest_obstacle()

        # --- STOP zone ---
        if nearest <= cfg.stop_distance_m:
            logger.warning(
                "OBSTACLE STOP: nearest=%.1fm <= stop=%.1fm. Zeroing velocity.",
                nearest, cfg.stop_distance_m,
            )
            return AvoidanceResult(0.0, 0.0, vd_ms, True, "STOP", nearest)

        speed = math.sqrt(vn_ms ** 2 + ve_ms ** 2)
        if speed < 0.01:
            return AvoidanceResult(vn_ms, ve_ms, vd_ms, False, "PASS", nearest)

        # Derive heading from velocity if not provided
        if goal_heading_deg is None:
            goal_heading_deg = math.degrees(math.atan2(ve_ms, vn_ms)) % 360.0

        # --- BRAKE zone ---
        if nearest <= cfg.brake_distance_m:
            brake_factor = (nearest - cfg.stop_distance_m) / (
                cfg.brake_distance_m - cfg.stop_distance_m
            )
            brake_factor = max(0.0, min(1.0, brake_factor))
            safe_speed = speed * brake_factor
            heading_rad = math.radians(goal_heading_deg)
            return AvoidanceResult(
                vn_ms=safe_speed * math.cos(heading_rad),
                ve_ms=safe_speed * math.sin(heading_rad),
                vd_ms=vd_ms,
                modified=True,
                action="BRAKE",
                nearest_obstacle_m=nearest,
            )

        # --- STEER zone ---
        if nearest <= cfg.steer_distance_m:
            safe_heading = self._find_safe_heading(goal_heading_deg)
            if safe_heading is None:
                # No clear heading — brake hard
                logger.warning("No clear heading found — braking.")
                return AvoidanceResult(0.0, 0.0, vd_ms, True, "STOP", nearest)

            heading_rad = math.radians(safe_heading)
            angle_diff = abs(safe_heading - goal_heading_deg)
            if angle_diff > 180:
                angle_diff = 360 - angle_diff
            modified = angle_diff > 5.0

            # Reduce speed proportional to steering angle
            speed_factor = max(0.3, 1.0 - angle_diff / 90.0)
            safe_speed = speed * speed_factor

            return AvoidanceResult(
                vn_ms=safe_speed * math.cos(heading_rad),
                ve_ms=safe_speed * math.sin(heading_rad),
                vd_ms=vd_ms,
                modified=modified,
                action="STEER" if modified else "PASS",
                nearest_obstacle_m=nearest,
            )

        # --- CLEAR zone ---
        return AvoidanceResult(vn_ms, ve_ms, vd_ms, False, "PASS", nearest)

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    def _compute_sector_costs(
        self,
        angles_rad: np.ndarray,
        ranges_m: np.ndarray,
    ) -> np.ndarray:
        """Compute per-sector obstacle density costs."""
        cfg = self._config
        n = cfg.n_sectors
        sector_width = 2 * math.pi / n
        costs = np.zeros(n, dtype=np.float32)

        valid = (ranges_m > 0.1) & (ranges_m <= cfg.look_ahead_m)
        valid_angles = angles_rad[valid]
        valid_ranges = ranges_m[valid]

        for angle, rng in zip(valid_angles, valid_ranges):
            sector_idx = int((angle % (2 * math.pi)) / sector_width) % n
            # Cost inversely proportional to range
            cost = max(0.0, 1.0 - rng / cfg.look_ahead_m)
            costs[sector_idx] = max(costs[sector_idx], cost)

        return costs

    def _nearest_obstacle(self) -> float:
        """Return nearest obstacle range from current scan."""
        if self._latest_ranges is None or len(self._latest_ranges) == 0:
            return float("inf")
        cfg = self._config
        valid = (self._latest_ranges > 0.1) & (self._latest_ranges <= cfg.look_ahead_m)
        if not np.any(valid):
            return float("inf")
        return float(np.min(self._latest_ranges[valid]))

    def _find_safe_heading(self, goal_heading_deg: float) -> Optional[float]:
        """
        Find the navigable heading closest to goal_heading_deg.

        Uses VFH gap detection: finds the CLEAR sector closest to the goal.
        """
        cfg = self._config
        n = cfg.n_sectors
        sector_width = 360.0 / n
        threshold = 0.3  # Sector is blocked if cost > this

        # Find all clear sectors
        clear = self._sector_costs < threshold

        # Extend clear mask using min_clear_sectors requirement
        navigable: list[int] = []
        for i in range(n):
            # Check if sector i and min_clear_sectors neighbors are all clear
            if all(clear[(i + j) % n] for j in range(cfg.min_clear_sectors)):
                navigable.append(i)

        if not navigable:
            return None

        # Convert navigable sector indices to headings
        goal_sector = int(goal_heading_deg / sector_width) % n
        best_sector = min(navigable, key=lambda s: min(abs(s - goal_sector), n - abs(s - goal_sector)))
        return best_sector * sector_width + sector_width / 2.0
