"""Tests for the local obstacle avoider (VFH-lite)."""

import math
import numpy as np
import pytest

from echo_sar_autonomy.planning.local_planner.obstacle_avoider import (
    LocalObstacleAvoider,
    ObstacleAvoiderConfig,
)


def _avoider() -> LocalObstacleAvoider:
    config = ObstacleAvoiderConfig(
        stop_distance_m=1.5,
        brake_distance_m=3.0,
        steer_distance_m=5.0,
        look_ahead_m=8.0,
        n_sectors=36,
        min_clear_sectors=3,
    )
    return LocalObstacleAvoider(config=config)


def _scan(n: int = 360, default_range: float = 8.0) -> tuple[np.ndarray, np.ndarray]:
    angles = np.linspace(0, 2 * math.pi, n, endpoint=False, dtype=np.float32)
    ranges = np.full(n, default_range, dtype=np.float32)
    return angles, ranges


class TestLocalObstacleAvoider:

    def test_no_scan_data_passes_through(self) -> None:
        av = _avoider()
        result = av.avoid(vn_ms=2.0, ve_ms=0.0, vd_ms=0.0)
        assert result.action == "PASS"
        assert not result.modified

    def test_clear_scan_passes_through(self) -> None:
        av = _avoider()
        angles, ranges = _scan(default_range=8.0)
        av.update_scan(angles, ranges)
        result = av.avoid(vn_ms=2.0, ve_ms=0.0, vd_ms=0.0)
        assert result.action == "PASS"
        assert not result.modified

    def test_stop_zone_zeros_velocity(self) -> None:
        av = _avoider()
        angles, ranges = _scan(default_range=8.0)
        ranges[:20] = 1.0   # Obstacle at 1.0m — inside 1.5m stop zone
        av.update_scan(angles, ranges)
        result = av.avoid(vn_ms=3.0, ve_ms=0.0, vd_ms=0.0)
        assert result.action == "STOP"
        assert abs(result.vn_ms) < 0.01
        assert abs(result.ve_ms) < 0.01

    def test_brake_zone_reduces_speed(self) -> None:
        av = _avoider()
        angles, ranges = _scan(default_range=8.0)
        ranges[:15] = 2.5   # 2.5m — inside brake zone (1.5–3.0m)
        av.update_scan(angles, ranges)
        result = av.avoid(vn_ms=3.0, ve_ms=0.0, vd_ms=0.0)
        assert result.action == "BRAKE"
        speed = math.sqrt(result.vn_ms ** 2 + result.ve_ms ** 2)
        assert speed < 3.0

    def test_vertical_velocity_passes_through(self) -> None:
        av = _avoider()
        angles, ranges = _scan(default_range=8.0)
        av.update_scan(angles, ranges)
        result = av.avoid(vn_ms=0.0, ve_ms=0.0, vd_ms=1.5)
        assert result.vd_ms == pytest.approx(1.5, abs=0.01)

    def test_zero_horizontal_velocity_with_obstacle_passes(self) -> None:
        """Hovering with obstacle in stop zone — should still STOP (not crash)."""
        av = _avoider()
        angles, ranges = _scan(default_range=8.0)
        ranges[:20] = 1.0
        av.update_scan(angles, ranges)
        result = av.avoid(vn_ms=0.0, ve_ms=0.0, vd_ms=-0.5)
        # Zero horizontal — even in STOP zone: just return zeros for horizontal
        assert abs(result.vn_ms) < 0.01
        assert abs(result.ve_ms) < 0.01

    def test_nearest_obstacle_reported(self) -> None:
        av = _avoider()
        angles, ranges = _scan(default_range=8.0)
        ranges[0] = 4.0  # Single point at 4.0m
        av.update_scan(angles, ranges)
        result = av.avoid(vn_ms=2.0, ve_ms=0.0, vd_ms=0.0)
        assert result.nearest_obstacle_m < 5.0
