"""
ECHO-SAR Autonomy — Battery Energy Model
==========================================
Estimates battery state, flight time remaining, and whether the drone
has sufficient energy to complete planned waypoints and return home.

The energy model is used by the Mission Manager to:
    - Trigger RTH at the configured battery threshold.
    - Reject waypoints that would leave insufficient energy to return home.
    - Estimate remaining flight time for mission planning.
    - Publish battery telemetry to the GCS.

IMPORTANT:
    This model is advisory. The hard battery safety cutoffs are enforced
    by the Flight layer's SafetyValidator independently of this module.
    This model adds mission-level energy planning on top of the hard cutoffs.
"""

from __future__ import annotations

import logging
import time
from collections import deque
from dataclasses import dataclass
from enum import Enum, auto
from typing import Optional

logger = logging.getLogger(__name__)


class BatteryStatus(Enum):
    """Mission-level battery status."""

    NOMINAL = auto()          # Sufficient energy for continued operation
    RETURN_SOON = auto()      # Approaching return threshold — plan to RTH soon
    RETURN_NOW = auto()       # At or below return threshold — RTH immediately
    CRITICAL = auto()         # Critical — emergency landing may be needed
    UNKNOWN = auto()          # Insufficient data to estimate


@dataclass
class BatteryEnergyConfig:
    """
    Battery energy model configuration.

    Attributes:
        capacity_mah: Nominal battery capacity in mAh.
        cell_count: Number of LiPo cells (e.g., 4 for 4S).
        nominal_voltage_v: Nominal cell voltage (e.g., 3.7V for LiPo).
        min_voltage_v: Minimum safe cell voltage before cutoff (e.g., 3.5V).
        return_threshold_pct: Battery % at which to begin RTH planning.
        critical_threshold_pct: Battery % at which RTH is mandatory.
        hover_current_a: Estimated hover current draw in amps.
        cruise_current_a: Estimated cruise current draw in amps.
        return_reserve_pct: Percentage to keep in reserve for RTH.
    """

    capacity_mah: float = 5000.0
    cell_count: int = 4
    nominal_voltage_v: float = 3.7
    min_voltage_v: float = 3.5
    return_threshold_pct: float = 30.0
    critical_threshold_pct: float = 15.0
    hover_current_a: float = 12.0
    cruise_current_a: float = 18.0
    return_reserve_pct: float = 10.0


@dataclass
class BatteryEstimate:
    """Current battery state estimate."""

    remaining_pct: float         # Remaining capacity percentage [0, 100]
    voltage_v: float             # Current pack voltage
    estimated_flight_time_s: float   # Estimated remaining flight time (seconds)
    status: BatteryStatus
    can_reach_home: bool         # Whether energy is sufficient to RTH
    home_distance_m: float = 0.0


class BatteryEnergyModel:
    """
    Models battery state and energy budget for mission planning.

    Tracks voltage history, capacity consumed, and estimates flight time.
    Uses a rolling window for voltage smoothing to reduce sensor noise.

    Args:
        config: Energy model configuration. If None, uses defaults.
    """

    def __init__(self, config: Optional[BatteryEnergyConfig] = None) -> None:
        self._config = config or BatteryEnergyConfig()
        self._voltage_history: deque[float] = deque(maxlen=20)
        self._pct_history: deque[float] = deque(maxlen=20)
        self._last_update_time: float = 0.0
        self._consumed_mah: float = 0.0
        self._current_a: float = 0.0

    def update(self, voltage_v: float, remaining_pct: float, current_a: float = 0.0) -> None:
        """
        Update the energy model with new telemetry.

        Args:
            voltage_v: Battery pack voltage.
            remaining_pct: Remaining capacity from flight controller [0, 100].
            current_a: Current draw in amps (if available from telemetry).
        """
        now = time.monotonic()

        if voltage_v > 0:
            self._voltage_history.append(voltage_v)
        if 0 <= remaining_pct <= 100:
            self._pct_history.append(remaining_pct)

        if current_a > 0:
            self._current_a = current_a

        # Estimate consumed mAh from current integration
        if self._last_update_time > 0 and current_a > 0:
            dt_h = (now - self._last_update_time) / 3600.0
            self._consumed_mah += current_a * 1000.0 * dt_h

        self._last_update_time = now

    def estimate(
        self,
        home_distance_m: float = 0.0,
        cruise_speed_ms: float = 3.0,
    ) -> BatteryEstimate:
        """
        Produce a current battery state estimate.

        Args:
            home_distance_m: Distance to home position in meters.
            cruise_speed_ms: Cruise speed for return time estimation.

        Returns:
            BatteryEstimate with remaining capacity, flight time, and RTH feasibility.
        """
        if not self._pct_history:
            return BatteryEstimate(
                remaining_pct=0.0,
                voltage_v=0.0,
                estimated_flight_time_s=0.0,
                status=BatteryStatus.UNKNOWN,
                can_reach_home=False,
                home_distance_m=home_distance_m,
            )

        remaining_pct = float(sum(self._pct_history) / len(self._pct_history))
        voltage_v = float(sum(self._voltage_history) / len(self._voltage_history)) if self._voltage_history else 0.0

        # Estimate remaining capacity in mAh
        remaining_mah = self._config.capacity_mah * (remaining_pct / 100.0)

        # Estimate hover time from remaining capacity and hover current
        hover_time_s = (remaining_mah / 1000.0) / self._config.hover_current_a * 3600.0

        # Estimate energy needed to return home
        return_time_s = home_distance_m / max(cruise_speed_ms, 0.1)
        return_mah = (
            self._config.cruise_current_a * (return_time_s / 3600.0) * 1000.0
            + self._config.hover_current_a * 30.0 / 3600.0 * 1000.0  # 30s landing buffer
        )
        reserve_mah = self._config.capacity_mah * (self._config.return_reserve_pct / 100.0)
        can_reach_home = remaining_mah >= (return_mah + reserve_mah)

        # Determine status
        if remaining_pct <= self._config.critical_threshold_pct:
            status = BatteryStatus.CRITICAL
        elif remaining_pct <= self._config.return_threshold_pct:
            status = BatteryStatus.RETURN_NOW
        elif remaining_pct <= self._config.return_threshold_pct + 10.0:
            status = BatteryStatus.RETURN_SOON
        else:
            status = BatteryStatus.NOMINAL

        return BatteryEstimate(
            remaining_pct=remaining_pct,
            voltage_v=voltage_v,
            estimated_flight_time_s=hover_time_s,
            status=status,
            can_reach_home=can_reach_home,
            home_distance_m=home_distance_m,
        )
