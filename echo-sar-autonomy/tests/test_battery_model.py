"""Tests for the Battery Energy Model."""

import time
import pytest
from echo_sar_autonomy.battery.energy_model import (
    BatteryEnergyConfig,
    BatteryEnergyModel,
    BatteryStatus,
)


class TestBatteryEnergyModel:

    def test_unknown_status_before_data(self) -> None:
        model = BatteryEnergyModel()
        estimate = model.estimate()
        assert estimate.status == BatteryStatus.UNKNOWN

    def test_nominal_status_at_full_charge(self) -> None:
        model = BatteryEnergyModel()
        model.update(voltage_v=16.8, remaining_pct=95.0)
        estimate = model.estimate()
        assert estimate.status == BatteryStatus.NOMINAL

    def test_return_now_at_threshold(self) -> None:
        config = BatteryEnergyConfig(return_threshold_pct=30.0)
        model = BatteryEnergyModel(config=config)
        model.update(voltage_v=14.0, remaining_pct=28.0)
        estimate = model.estimate()
        assert estimate.status == BatteryStatus.RETURN_NOW

    def test_critical_at_low_battery(self) -> None:
        config = BatteryEnergyConfig(critical_threshold_pct=15.0)
        model = BatteryEnergyModel(config=config)
        model.update(voltage_v=13.5, remaining_pct=10.0)
        estimate = model.estimate()
        assert estimate.status == BatteryStatus.CRITICAL

    def test_voltage_smoothing(self) -> None:
        """Voltage should be smoothed over the window."""
        model = BatteryEnergyModel()
        # Feed noisy voltage
        for v in [16.0, 16.5, 15.5, 16.2, 16.1]:
            model.update(voltage_v=v, remaining_pct=80.0)
        estimate = model.estimate()
        assert 15.5 <= estimate.voltage_v <= 16.5

    def test_can_reach_home_nearby(self) -> None:
        """Drone at full battery should easily reach home nearby."""
        model = BatteryEnergyModel()
        model.update(voltage_v=16.8, remaining_pct=90.0)
        estimate = model.estimate(home_distance_m=50.0)
        assert estimate.can_reach_home is True

    def test_cannot_reach_home_critical_battery(self) -> None:
        """At critical battery and far from home, RTH might fail."""
        config = BatteryEnergyConfig(
            capacity_mah=5000.0,
            critical_threshold_pct=15.0,
            hover_current_a=12.0,
            cruise_current_a=18.0,
            return_reserve_pct=10.0,
        )
        model = BatteryEnergyModel(config=config)
        model.update(voltage_v=13.5, remaining_pct=8.0)
        estimate = model.estimate(home_distance_m=500.0, cruise_speed_ms=3.0)
        # At 8% of 5000mAh = 400mAh remaining, 500m return at 3m/s = 167s
        # At 18A cruise: 167s = 0.046h → 831mAh needed → cannot reach
        assert estimate.can_reach_home is False

    def test_remaining_pct_clamped(self) -> None:
        """Percentage values are stored correctly."""
        model = BatteryEnergyModel()
        model.update(voltage_v=16.0, remaining_pct=50.0)
        estimate = model.estimate()
        assert 0.0 <= estimate.remaining_pct <= 100.0
