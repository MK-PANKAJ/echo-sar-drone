"""Tests for the Safety Validator."""

import pytest
from echo_sar_autonomy.safety.validator import (
    SafetyConfig,
    SafetyValidator,
    ValidationStatus,
)


class TestSafetyValidator:

    def _validator(self) -> SafetyValidator:
        config = SafetyConfig(
            max_horizontal_speed_ms=5.0,
            max_vertical_speed_ms=2.0,
            max_descent_speed_ms=1.5,
            min_altitude_m=2.0,
            max_altitude_m=120.0,
            geofence_radius_m=100.0,
            battery_return_threshold_pct=30.0,
            battery_critical_threshold_pct=15.0,
            battery_emergency_threshold_pct=8.0,
            min_estimator_confidence=0.4,
        )
        return SafetyValidator(config=config)

    # --- Velocity validation ---

    def test_valid_velocity_accepted(self) -> None:
        v = self._validator()
        result = v.validate_velocity_command(2.0, 1.5, 0.5)
        assert result.status == ValidationStatus.ACCEPTED

    def test_horizontal_overspeed_rejected(self) -> None:
        v = self._validator()
        result = v.validate_velocity_command(4.0, 4.0, 0.0)  # ~5.66 m/s horizontal
        assert result.status == ValidationStatus.REJECTED
        assert "horizontal" in result.reason.lower()

    def test_descent_overspeed_rejected(self) -> None:
        v = self._validator()
        result = v.validate_velocity_command(0.0, 0.0, 2.0)  # 2.0 m/s down
        assert result.status == ValidationStatus.REJECTED

    def test_ascent_overspeed_rejected(self) -> None:
        v = self._validator()
        result = v.validate_velocity_command(0.0, 0.0, -2.5)  # 2.5 m/s up
        assert result.status == ValidationStatus.REJECTED

    # --- Altitude validation ---

    def test_valid_altitude_accepted(self) -> None:
        v = self._validator()
        assert v.validate_altitude(30.0).status == ValidationStatus.ACCEPTED

    def test_below_minimum_altitude_rejected(self) -> None:
        v = self._validator()
        result = v.validate_altitude(1.0)
        assert result.status == ValidationStatus.REJECTED

    def test_above_ceiling_rejected(self) -> None:
        v = self._validator()
        result = v.validate_altitude(125.0)
        assert result.status == ValidationStatus.REJECTED

    def test_exactly_at_limits_accepted(self) -> None:
        v = self._validator()
        assert v.validate_altitude(2.0).status == ValidationStatus.ACCEPTED
        assert v.validate_altitude(120.0).status == ValidationStatus.ACCEPTED

    # --- Geofence ---

    def test_within_geofence_accepted(self) -> None:
        v = self._validator()
        result = v.validate_geofence(0.0005, 0.0, 0.0, 0.0)  # ~55m from home
        assert result.status == ValidationStatus.ACCEPTED

    def test_outside_geofence_rejected(self) -> None:
        v = self._validator()
        result = v.validate_geofence(0.01, 0.01, 0.0, 0.0)  # ~1.5km from home
        assert result.status == ValidationStatus.REJECTED

    # --- Battery ---

    def test_good_battery_accepted(self) -> None:
        v = self._validator()
        assert v.validate_battery(80.0).status == ValidationStatus.ACCEPTED

    def test_battery_at_emergency_rejected(self) -> None:
        v = self._validator()
        result = v.validate_battery(5.0)
        assert result.status == ValidationStatus.REJECTED

    def test_battery_at_critical_rejected(self) -> None:
        v = self._validator()
        result = v.validate_battery(12.0)
        assert result.status == ValidationStatus.REJECTED

    # --- Estimator ---

    def test_good_estimator_accepted(self) -> None:
        v = self._validator()
        assert v.validate_estimator_confidence(0.9).status == ValidationStatus.ACCEPTED

    def test_low_estimator_rejected(self) -> None:
        v = self._validator()
        result = v.validate_estimator_confidence(0.2)
        assert result.status == ValidationStatus.REJECTED

    # --- Rejection count ---

    def test_rejection_count_increments(self) -> None:
        v = self._validator()
        v.validate_altitude(200.0)
        v.validate_altitude(0.0)
        v.validate_battery(5.0)
        assert v.total_rejections == 3
