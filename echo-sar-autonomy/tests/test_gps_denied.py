"""Tests for GPS-denied state estimator."""

import math
import pytest
from echo_sar_autonomy.localization.gps_denied import (
    GPSDeniedEstimator,
    LocalizationConfig,
    LocalizationMode,
)


class TestGPSDeniedEstimator:

    def _estimator(self) -> GPSDeniedEstimator:
        config = LocalizationConfig(
            gps_good_min_sats=6,
            gps_good_max_hdop=2.0,
            gps_degraded_min_sats=4,
            gps_degraded_max_hdop=4.0,
        )
        return GPSDeniedEstimator(config=config, origin_lat=51.5, origin_lon=-0.1)

    def test_initial_estimate_at_origin(self) -> None:
        est = self._estimator()
        assert est.estimate.north_m == 0.0
        assert est.estimate.east_m == 0.0

    def test_good_gps_sets_healthy_mode(self) -> None:
        est = self._estimator()
        mode = est.update_gps(51.5, -0.1, 100.0, sats=10, hdop=1.0)
        assert mode == LocalizationMode.GPS_GOOD
        assert est.mode == LocalizationMode.GPS_GOOD

    def test_degraded_gps_sets_degraded_mode(self) -> None:
        est = self._estimator()
        mode = est.update_gps(51.5, -0.1, 100.0, sats=5, hdop=3.0)
        assert mode == LocalizationMode.GPS_DEGRADED

    def test_poor_gps_sets_denied_mode(self) -> None:
        est = self._estimator()
        mode = est.update_gps(51.5, -0.1, 100.0, sats=2, hdop=8.0)
        assert mode == LocalizationMode.GPS_DENIED

    def test_gps_fix_updates_position(self) -> None:
        est = self._estimator()
        # Move ~111m north (0.001 degree in latitude ≈ 111m)
        est.update_gps(51.501, -0.1, 100.0, sats=10, hdop=1.0)
        # Position should be updated northward
        assert est.estimate.north_m > 50  # At least partially updated

    def test_optical_flow_integrates_position_when_gps_denied(self) -> None:
        est = self._estimator()
        est.update_gps(51.5, -0.1, 100.0, sats=2, hdop=8.0)  # GPS denied
        assert est.mode == LocalizationMode.GPS_DENIED

        initial_north = est.estimate.north_m
        # Simulate 1 m/s northward flow at 2m height for 1 second
        est.update_optical_flow(flow_x=1.0, flow_y=0.0, range_m=2.0, dt_s=1.0)
        assert est.estimate.north_m != initial_north

    def test_confidence_decreases_over_time_in_gps_denied(self) -> None:
        """Confidence should decay as GPS-denied duration increases."""
        config = LocalizationConfig(max_dead_reckoning_s=10.0)
        est = GPSDeniedEstimator(config=config, origin_lat=51.5, origin_lon=-0.1)
        est.update_gps(51.5, -0.1, 100.0, sats=2, hdop=8.0)
        initial_confidence = est.estimate.confidence

        # Force the timer back in time
        import time
        est._gps_denied_start = time.monotonic() - 8.0  # 8 out of 10 seconds
        est._update_confidence()
        assert est.estimate.confidence < initial_confidence

    def test_return_path_recorded_as_drone_moves(self) -> None:
        est = self._estimator()
        # Move the drone
        for _ in range(20):
            est.update_gps(51.5 + _ * 0.0001, -0.1, 100.0, sats=10, hdop=1.0)
        path = est.get_return_path()
        assert len(path) > 0, "Outbound path should be recorded"
        # Return path should be reversed
        assert path[0] != path[-1] or len(path) == 1
