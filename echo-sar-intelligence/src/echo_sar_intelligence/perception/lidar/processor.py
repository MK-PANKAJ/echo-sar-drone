"""
ECHO-SAR Intelligence — LiDAR Scan Processor (YDLIDAR X2)
===========================================================
Processes 2D LiDAR scans from the YDLIDAR X2 into:
    - Polar obstacle maps (range + angle)
    - Cartesian point clouds (for occupancy grid updates)
    - Obstacle events (detected objects within proximity threshold)
    - Free-space sectors (used for safe navigation heading selection)

CRITICAL CONSTRAINT:
    The YDLIDAR X2 is a 2D horizontal planar scanner.
    A horizontal 2D LiDAR must NOT be treated as a 3D terrain scanner.
    It produces a single 360° horizontal slice at sensor height.
    It cannot see objects above or below the scan plane reliably.

Use cases:
    - Horizontal obstacle detection within flight altitude band
    - Building/wall edge detection
    - Corridor width estimation
    - Proximity safety (supplement to rangefinder)
"""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass, field
from typing import Optional

import numpy as np

from echo_sar_intelligence.perception.sync import LiDARScan

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------


@dataclass
class LiDARProcessorConfig:
    """
    YDLIDAR X2 processing configuration.

    Attributes:
        max_range_m: Maximum valid range reading in meters.
        min_range_m: Minimum valid range reading (too-close returns are noise).
        proximity_warn_m: Range below which an obstacle generates a warning.
        proximity_critical_m: Range below which an obstacle generates a critical alert.
        obstacle_cluster_min_points: Minimum points to form an obstacle cluster.
        angular_resolution_deg: Expected angular resolution of the scanner.
    """

    max_range_m: float = 8.0          # YDLIDAR X2 max reliable range
    min_range_m: float = 0.10         # Minimum valid range
    proximity_warn_m: float = 3.0
    proximity_critical_m: float = 1.5
    obstacle_cluster_min_points: int = 3
    angular_resolution_deg: float = 1.0


# ---------------------------------------------------------------------------
# Output Types
# ---------------------------------------------------------------------------


@dataclass
class ObstacleCluster:
    """A group of LiDAR points forming a detected obstacle."""

    centroid_range_m: float          # Range to centroid in meters
    centroid_angle_rad: float        # Angle to centroid in radians (0=front, CCW+)
    min_range_m: float               # Closest point in the cluster
    point_count: int                 # Number of contributing LiDAR points
    arc_width_rad: float             # Angular width of the cluster
    is_proximity_warn: bool          # Within warning threshold
    is_proximity_critical: bool      # Within critical threshold


@dataclass
class FreeSector:
    """An angular sector with no detected obstacles."""

    start_angle_rad: float
    end_angle_rad: float

    @property
    def center_angle_rad(self) -> float:
        return (self.start_angle_rad + self.end_angle_rad) / 2.0

    @property
    def width_rad(self) -> float:
        return self.end_angle_rad - self.start_angle_rad


@dataclass
class LiDARProcessingResult:
    """Output of processing a single LiDAR scan."""

    timestamp_ns: int
    obstacle_clusters: list[ObstacleCluster]
    free_sectors: list[FreeSector]
    cartesian_points: np.ndarray      # shape (N, 2): [x_m, y_m] in body frame
    nearest_obstacle_m: float         # Closest obstacle range, inf if none
    nearest_obstacle_angle_rad: float  # Angle to nearest obstacle
    scan_coverage_pct: float           # Percentage of angular range with valid returns


# ---------------------------------------------------------------------------
# LiDAR Processor
# ---------------------------------------------------------------------------


class LiDARProcessor:
    """
    Processes YDLIDAR X2 2D scans into structured obstacle information.

    The YDLIDAR X2 produces up to 5000 samples/second at 6-12Hz scan rate.
    Each scan contains range and intensity values at discrete angles.

    Args:
        config: Processing configuration. If None, uses defaults.
    """

    def __init__(self, config: Optional[LiDARProcessorConfig] = None) -> None:
        self._config = config or LiDARProcessorConfig()

    def process(self, scan: LiDARScan) -> LiDARProcessingResult:
        """
        Process a single YDLIDAR X2 scan.

        Args:
            scan: Raw LiDAR scan from the sensor driver.

        Returns:
            LiDARProcessingResult with obstacle clusters, free sectors,
            cartesian points, and proximity alerts.
        """
        ranges = scan.ranges_m
        angles = scan.angles_rad

        if len(ranges) == 0 or len(angles) == 0:
            return self._empty_result(scan.timestamp_ns)

        # --- Filter invalid readings ---
        valid_mask = (
            (ranges >= self._config.min_range_m)
            & (ranges <= self._config.max_range_m)
            & np.isfinite(ranges)
        )
        valid_ranges = ranges[valid_mask]
        valid_angles = angles[valid_mask]

        scan_coverage_pct = 100.0 * valid_mask.sum() / max(len(ranges), 1)

        if len(valid_ranges) == 0:
            return self._empty_result(scan.timestamp_ns)

        # --- Cartesian conversion (body frame: x=forward, y=left) ---
        x = valid_ranges * np.cos(valid_angles)
        y = valid_ranges * np.sin(valid_angles)
        cartesian_points = np.stack([x, y], axis=1)

        # --- Nearest obstacle ---
        min_idx = int(np.argmin(valid_ranges))
        nearest_range = float(valid_ranges[min_idx])
        nearest_angle = float(valid_angles[min_idx])

        # --- Obstacle clustering ---
        clusters = self._cluster_obstacles(valid_ranges, valid_angles)

        # --- Free sector detection ---
        free_sectors = self._find_free_sectors(valid_ranges, valid_angles)

        return LiDARProcessingResult(
            timestamp_ns=scan.timestamp_ns,
            obstacle_clusters=clusters,
            free_sectors=free_sectors,
            cartesian_points=cartesian_points,
            nearest_obstacle_m=nearest_range,
            nearest_obstacle_angle_rad=nearest_angle,
            scan_coverage_pct=scan_coverage_pct,
        )

    def _cluster_obstacles(
        self,
        ranges: np.ndarray,
        angles: np.ndarray,
    ) -> list[ObstacleCluster]:
        """
        Group adjacent LiDAR points into obstacle clusters.

        Two points belong to the same cluster if:
        - Their angular separation is <= 2× the angular resolution, AND
        - Their range difference is <= 0.5m (same physical object).
        """
        if len(ranges) == 0:
            return []

        cfg = self._config
        res_rad = math.radians(cfg.angular_resolution_deg * 2)
        sort_idx = np.argsort(angles)
        sorted_angles = angles[sort_idx]
        sorted_ranges = ranges[sort_idx]

        clusters: list[ObstacleCluster] = []
        current_indices: list[int] = [0]

        for i in range(1, len(sorted_angles)):
            angle_diff = abs(sorted_angles[i] - sorted_angles[i - 1])
            range_diff = abs(sorted_ranges[i] - sorted_ranges[i - 1])

            if angle_diff <= res_rad and range_diff <= 0.5:
                current_indices.append(i)
            else:
                if len(current_indices) >= cfg.obstacle_cluster_min_points:
                    clusters.append(self._make_cluster(
                        sorted_ranges[current_indices],
                        sorted_angles[current_indices],
                    ))
                current_indices = [i]

        # Last group
        if len(current_indices) >= cfg.obstacle_cluster_min_points:
            clusters.append(self._make_cluster(
                sorted_ranges[current_indices],
                sorted_angles[current_indices],
            ))

        return clusters

    def _make_cluster(self, ranges: np.ndarray, angles: np.ndarray) -> ObstacleCluster:
        """Build an ObstacleCluster from a set of points."""
        centroid_range = float(np.mean(ranges))
        centroid_angle = float(np.mean(angles))
        min_range = float(np.min(ranges))
        arc_width = float(angles[-1] - angles[0]) if len(angles) > 1 else 0.0

        return ObstacleCluster(
            centroid_range_m=centroid_range,
            centroid_angle_rad=centroid_angle,
            min_range_m=min_range,
            point_count=len(ranges),
            arc_width_rad=abs(arc_width),
            is_proximity_warn=min_range <= self._config.proximity_warn_m,
            is_proximity_critical=min_range <= self._config.proximity_critical_m,
        )

    def _find_free_sectors(
        self,
        ranges: np.ndarray,
        angles: np.ndarray,
    ) -> list[FreeSector]:
        """
        Identify angular sectors with no obstacles within the warning threshold.

        Returns sectors (in radians) where no obstacle was detected
        within proximity_warn_m. Used by navigation to select safe headings.
        """
        if len(angles) == 0:
            return []

        sort_idx = np.argsort(angles)
        sorted_angles = angles[sort_idx]
        sorted_ranges = ranges[sort_idx]

        # A sector is "free" if ranges exceed the warning threshold
        free_mask = sorted_ranges > self._config.proximity_warn_m
        free_sectors: list[FreeSector] = []
        in_free = False
        sector_start = 0.0

        for i, (angle, is_free) in enumerate(zip(sorted_angles, free_mask)):
            if is_free and not in_free:
                sector_start = angle
                in_free = True
            elif not is_free and in_free:
                free_sectors.append(FreeSector(
                    start_angle_rad=sector_start,
                    end_angle_rad=sorted_angles[i - 1],
                ))
                in_free = False

        if in_free:
            free_sectors.append(FreeSector(
                start_angle_rad=sector_start,
                end_angle_rad=sorted_angles[-1],
            ))

        return free_sectors

    @staticmethod
    def _empty_result(timestamp_ns: int) -> LiDARProcessingResult:
        return LiDARProcessingResult(
            timestamp_ns=timestamp_ns,
            obstacle_clusters=[],
            free_sectors=[],
            cartesian_points=np.zeros((0, 2), dtype=np.float32),
            nearest_obstacle_m=float("inf"),
            nearest_obstacle_angle_rad=0.0,
            scan_coverage_pct=0.0,
        )
