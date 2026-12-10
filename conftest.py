"""
pytest conftest.py — ECHO-SAR shared fixtures.

Provides:
    - sys.path manipulation for all three sub-packages
    - Shared test fixtures (synthetic frames, positions, scans)
    - Pytest markers and hooks
"""

import math
import sys
from pathlib import Path

import numpy as np
import pytest

# ── Ensure all three package src directories are on the path ──────────────
_DRONE_ROOT = Path(__file__).parent
_SRC_PATHS = [
    _DRONE_ROOT / "echo-sar-intelligence" / "src",
    _DRONE_ROOT / "echo-sar-autonomy" / "src",
    _DRONE_ROOT / "echo-sar-flight" / "src",
]
for p in _SRC_PATHS:
    s = str(p)
    if s not in sys.path:
        sys.path.insert(0, s)


# ──────────────────────────────────────────────────────────────────────────────
# Shared test fixtures
# ──────────────────────────────────────────────────────────────────────────────


@pytest.fixture
def uniform_lidar_scan():
    """A uniform 360-point LiDAR scan at 5m range."""
    from echo_sar_intelligence.perception.sync import LiDARScan
    import time

    n = 360
    angles = np.linspace(0, 2 * math.pi, n, endpoint=False).astype(np.float32)
    ranges = np.full(n, 5.0, dtype=np.float32)
    return LiDARScan(
        timestamp_ns=time.time_ns(),
        angles_rad=angles,
        ranges_m=ranges,
        intensities=np.ones(n, dtype=np.float32),
    )


@pytest.fixture
def obstacle_lidar_scan():
    """A LiDAR scan with a cluster of obstacles at 0°, range 1.2m."""
    from echo_sar_intelligence.perception.sync import LiDARScan
    import time

    n = 360
    angles = np.linspace(0, 2 * math.pi, n, endpoint=False).astype(np.float32)
    ranges = np.full(n, 5.0, dtype=np.float32)
    ranges[:15] = 1.2   # Obstacle cluster at 0°
    return LiDARScan(
        timestamp_ns=time.time_ns(),
        angles_rad=angles,
        ranges_m=ranges,
        intensities=np.ones(n, dtype=np.float32),
    )


@pytest.fixture
def blue_frame():
    """A blue BGR frame simulating water/flood surface."""
    frame = np.zeros((480, 640, 3), dtype=np.uint8)
    frame[:, :, 0] = 180  # Blue channel high
    frame[:, :, 1] = 90
    frame[:, :, 2] = 20
    return frame


@pytest.fixture
def orange_frame():
    """An orange BGR frame simulating fire."""
    frame = np.zeros((240, 320, 3), dtype=np.uint8)
    frame[:, :, 0] = 10    # Low blue
    frame[:, :, 1] = 100   # Medium green
    frame[:, :, 2] = 220   # High red → orange in BGR
    return frame


@pytest.fixture
def uniform_thermal_frame():
    """A uniform 32×24 thermal frame at body temperature."""
    from echo_sar_intelligence.perception.sync import ThermalFrame
    import time

    temps = np.full((24, 32), 37.0, dtype=np.float32)
    return ThermalFrame(
        timestamp_ns=time.time_ns(),
        temperatures_celsius=temps,
        frame_id=1,
    )


@pytest.fixture
def geo_position():
    """A default geo position for testing."""
    from echo_sar_intelligence.types import GeoPosition
    return GeoPosition(latitude=51.5, longitude=-0.1, altitude_m=30.0, uncertainty_m=5.0)


@pytest.fixture
def search_area():
    """A rectangular search area polygon (approx 1km × 1km)."""
    return {
        "latitudes": [51.495, 51.495, 51.505, 51.505],
        "longitudes": [-0.105, -0.095, -0.095, -0.105],
    }


@pytest.fixture
def mission_params():
    """Default mission parameters for testing."""
    from echo_sar_autonomy.mission.manager import MissionParameters
    return MissionParameters(
        home_latitude=51.5,
        home_longitude=-0.1,
        search_altitude_m=30.0,
        search_speed_ms=3.0,
        max_battery_return_pct=30.0,
    )
