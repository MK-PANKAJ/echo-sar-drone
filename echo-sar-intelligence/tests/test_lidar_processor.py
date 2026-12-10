"""Tests for the LiDAR processor."""

import math
import numpy as np
import pytest
from echo_sar_intelligence.perception.lidar.processor import (
    LiDARProcessor,
    LiDARProcessorConfig,
)
from echo_sar_intelligence.perception.sync import LiDARScan


def _make_scan(
    n_points: int = 360,
    uniform_range_m: float = 5.0,
    timestamp_ns: int = 1_000_000_000,
) -> LiDARScan:
    """Create a uniform LiDAR scan for testing."""
    angles = np.linspace(0, 2 * math.pi, n_points, endpoint=False).astype(np.float32)
    ranges = np.full(n_points, uniform_range_m, dtype=np.float32)
    return LiDARScan(
        timestamp_ns=timestamp_ns,
        angles_rad=angles,
        ranges_m=ranges,
        intensities=np.ones(n_points, dtype=np.float32),
    )


def _make_scan_with_obstacle(
    obstacle_angle_rad: float = 0.0,
    obstacle_range_m: float = 1.0,
    obstacle_width_points: int = 10,
    background_range_m: float = 5.0,
) -> LiDARScan:
    """Create a scan with a simulated obstacle cluster."""
    n = 360
    angles = np.linspace(0, 2 * math.pi, n, endpoint=False).astype(np.float32)
    ranges = np.full(n, background_range_m, dtype=np.float32)
    center_idx = int(obstacle_angle_rad / (2 * math.pi) * n)
    for i in range(obstacle_width_points):
        idx = (center_idx + i - obstacle_width_points // 2) % n
        ranges[idx] = obstacle_range_m
    return LiDARScan(
        timestamp_ns=1_000_000_000,
        angles_rad=angles,
        ranges_m=ranges,
        intensities=np.ones(n, dtype=np.float32),
    )


class TestLiDARProcessor:

    def test_no_obstacles_in_clear_scan(self) -> None:
        proc = LiDARProcessor()
        scan = _make_scan(uniform_range_m=5.0)
        result = proc.process(scan)
        assert result.nearest_obstacle_m == pytest.approx(5.0, abs=0.1)

    def test_no_proximity_warning_for_distant_obstacles(self) -> None:
        config = LiDARProcessorConfig(proximity_warn_m=3.0)
        proc = LiDARProcessor(config)
        scan = _make_scan(uniform_range_m=5.0)
        result = proc.process(scan)
        warning_clusters = [c for c in result.obstacle_clusters if c.is_proximity_warn]
        assert len(warning_clusters) == 0

    def test_proximity_critical_detected(self) -> None:
        config = LiDARProcessorConfig(
            proximity_critical_m=1.5,
            obstacle_cluster_min_points=3,
        )
        proc = LiDARProcessor(config)
        scan = _make_scan_with_obstacle(
            obstacle_angle_rad=0.0,
            obstacle_range_m=0.8,
            obstacle_width_points=10,
        )
        result = proc.process(scan)
        critical_clusters = [c for c in result.obstacle_clusters if c.is_proximity_critical]
        assert len(critical_clusters) > 0
        assert result.nearest_obstacle_m < config.proximity_critical_m

    def test_invalid_ranges_filtered(self) -> None:
        proc = LiDARProcessor()
        scan = _make_scan(uniform_range_m=100.0)  # Beyond max_range_m=8.0
        result = proc.process(scan)
        # All readings are out of range — should return empty
        assert result.nearest_obstacle_m == float("inf") or result.scan_coverage_pct == 0.0

    def test_empty_scan_returns_empty_result(self) -> None:
        proc = LiDARProcessor()
        scan = LiDARScan(
            timestamp_ns=0,
            angles_rad=np.array([], dtype=np.float32),
            ranges_m=np.array([], dtype=np.float32),
            intensities=np.array([], dtype=np.float32),
        )
        result = proc.process(scan)
        assert result.nearest_obstacle_m == float("inf")
        assert len(result.obstacle_clusters) == 0

    def test_cartesian_conversion_correct(self) -> None:
        proc = LiDARProcessor()
        # Single point at angle=0, range=3m → x=3, y=0
        scan = LiDARScan(
            timestamp_ns=1_000_000_000,
            angles_rad=np.array([0.0], dtype=np.float32),
            ranges_m=np.array([3.0], dtype=np.float32),
            intensities=np.array([1.0], dtype=np.float32),
        )
        result = proc.process(scan)
        assert result.cartesian_points.shape[1] == 2
        assert result.cartesian_points[0, 0] == pytest.approx(3.0, abs=0.01)
        assert result.cartesian_points[0, 1] == pytest.approx(0.0, abs=0.01)
