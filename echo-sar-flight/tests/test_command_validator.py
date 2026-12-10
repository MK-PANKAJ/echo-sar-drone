"""Tests for the Safety Command Validator."""

import pytest
from echo_sar_flight.safety.command_validator import (
    CommandValidationStatus,
    CommandValidatorConfig,
    SafetyCommandValidator,
)


def _validator() -> SafetyCommandValidator:
    config = CommandValidatorConfig(
        max_horizontal_speed_ms=5.0,
        max_vertical_speed_ms=2.0,
        max_descent_speed_ms=1.5,
        min_altitude_m=2.0,
        max_altitude_m=120.0,
        geofence_radius_m=500.0,
        battery_emergency_pct=8.0,
        battery_critical_pct=15.0,
        battery_return_pct=30.0,
        min_estimator_confidence=0.4,
        min_gps_satellites=6,
        max_gps_hdop=2.5,
        min_obstacle_clearance_m=2.0,
    )
    v = SafetyCommandValidator(config=config)
    v.update_telemetry(
        battery_pct=80.0,
        gps_sats=10,
        gps_hdop=1.2,
        estimator_confidence=0.9,
        altitude_m=30.0,
        is_airborne=True,
    )
    v.update_home_position(0.0, 0.0)
    v.update_obstacle_proximity(10.0)
    return v


class TestSafetyCommandValidator:

    def test_rth_always_approved(self) -> None:
        v = _validator()
        # Even with critical battery
        v.update_telemetry(5.0, 0, 99.0, 0.0, 30.0, True)
        result = v.validate({"command_type": "RETURN_TO_HOME"})
        assert result.status == CommandValidationStatus.APPROVED

    def test_land_always_approved(self) -> None:
        v = _validator()
        v.update_telemetry(3.0, 0, 99.0, 0.0, 30.0, True)
        result = v.validate({"command_type": "LAND"})
        assert result.status == CommandValidationStatus.APPROVED

    def test_hover_always_approved(self) -> None:
        v = _validator()
        result = v.validate({"command_type": "HOVER"})
        assert result.status == CommandValidationStatus.APPROVED

    def test_battery_emergency_rejects_goto(self) -> None:
        v = _validator()
        v.update_telemetry(5.0, 10, 1.0, 0.9, 30.0, True)
        result = v.validate({"command_type": "GO_TO", "target_latitude": 0.001, "target_longitude": 0.001})
        assert result.status == CommandValidationStatus.REJECTED_SAFETY
        assert result.fallback_command is not None

    def test_battery_critical_rejects_goto(self) -> None:
        v = _validator()
        v.update_telemetry(10.0, 10, 1.0, 0.9, 30.0, True)
        result = v.validate({"command_type": "GO_TO", "target_latitude": 0.001, "target_longitude": 0.001})
        assert result.status == CommandValidationStatus.REJECTED_SAFETY

    def test_good_goto_approved(self) -> None:
        v = _validator()
        # Target ~55m from home — within 500m geofence
        result = v.validate({
            "command_type": "GO_TO",
            "target_latitude": 0.0005,
            "target_longitude": 0.0,
            "target_altitude_m": 30.0,
        })
        assert result.status in (
            CommandValidationStatus.APPROVED,
            CommandValidationStatus.APPROVED_MODIFIED,
        )

    def test_geofence_violation_rejects_goto(self) -> None:
        v = _validator()
        # Target ~15km from home — WAY outside 500m geofence
        result = v.validate({
            "command_type": "GO_TO",
            "target_latitude": 0.1,
            "target_longitude": 0.1,
            "target_altitude_m": 30.0,
        })
        assert result.status == CommandValidationStatus.REJECTED_SAFETY

    def test_altitude_above_ceiling_clamped(self) -> None:
        v = _validator()
        result = v.validate({
            "command_type": "GO_TO",
            "target_latitude": 0.0005,
            "target_longitude": 0.0,
            "target_altitude_m": 200.0,  # Above 120m ceiling
        })
        assert result.status == CommandValidationStatus.APPROVED_MODIFIED
        assert result.command["target_altitude_m"] <= 120.0

    def test_horizontal_overspeed_clamped(self) -> None:
        v = _validator()
        result = v.validate({
            "command_type": "VELOCITY",
            "velocity_north_ms": 10.0,  # Above 5 m/s limit
            "velocity_east_ms": 0.0,
            "velocity_down_ms": 0.0,
        })
        assert result.status == CommandValidationStatus.APPROVED_MODIFIED
        assert result.command["velocity_north_ms"] <= 5.0

    def test_obstacle_proximity_rejects_velocity(self) -> None:
        v = _validator()
        v.update_obstacle_proximity(1.0)  # 1.0m < 2.0m clearance
        result = v.validate({
            "command_type": "VELOCITY",
            "velocity_north_ms": 2.0,
            "velocity_east_ms": 0.0,
            "velocity_down_ms": 0.0,
        })
        assert result.status == CommandValidationStatus.REJECTED_SAFETY

    def test_poor_gps_rejects_goto(self) -> None:
        v = _validator()
        v.update_telemetry(80.0, 3, 5.0, 0.9, 30.0, True)  # Poor GPS
        result = v.validate({
            "command_type": "GO_TO",
            "target_latitude": 0.0005,
            "target_longitude": 0.0,
        })
        assert result.status == CommandValidationStatus.REJECTED_SAFETY

    def test_rejection_count_increments(self) -> None:
        v = _validator()
        v.update_telemetry(5.0, 10, 1.0, 0.9, 30.0, True)  # Emergency battery
        v.validate({"command_type": "GO_TO"})
        v.validate({"command_type": "TAKEOFF"})
        assert v.total_rejections >= 2
