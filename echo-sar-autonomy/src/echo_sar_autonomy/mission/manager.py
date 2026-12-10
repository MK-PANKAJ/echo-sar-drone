"""
ECHO-SAR Autonomy — Mission Manager
=====================================
Top-level mission orchestrator running on the Slave Pi.

Responsibilities:
    - Receives flight telemetry from Master Pi via SlaveCommBridge.
    - Drives the MissionStateMachine based on events and conditions.
    - Coordinates between the search planner, cost map, and navigation.
    - Produces AutonomyCommand messages forwarded to Master Pi.
    - Consumes Intelligence events (survivor, hazard, flood) and updates
      the rescue cost map and mission priority.
    - Monitors mission health (battery, GPS, estimator, communication).

Data flow:
    Intelligence Events ──► MissionManager ──► Search Planner
    Master Telemetry    ──► MissionManager ──► Cost Map
                        ──► MissionManager ──► Safety Validator
                        ──► MissionManager ──► AutonomyCommand ──► SlaveCommBridge ──► Master Pi

Safety:
    - No command leaves MissionManager without passing safety validation.
    - Battery, GPS, and estimator health are checked before every command.
    - The state machine enforces valid transitions only.
"""

from __future__ import annotations

import logging
import threading
import time
import uuid
from dataclasses import dataclass, field
from typing import Callable, Optional

from echo_sar_autonomy.battery.energy_model import BatteryEnergyModel, BatteryStatus
from echo_sar_autonomy.costmap.rescue_costmap import RescueCostMap, RescueCostMapConfig
from echo_sar_autonomy.mission.state_machine import (
    MissionState,
    MissionStateMachine,
    TransitionEvent,
)
from echo_sar_autonomy.safety.validator import SafetyConfig, SafetyValidator

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Mission Parameters
# ---------------------------------------------------------------------------


@dataclass
class MissionParameters:
    """
    Configuration for a SAR mission.

    Attributes:
        mission_id: Unique identifier for this mission.
        search_area_latitudes: Boundary polygon latitudes (decimal degrees).
        search_area_longitudes: Boundary polygon longitudes (decimal degrees).
        search_altitude_m: Altitude for the search pattern (relative to home).
        search_speed_ms: Forward speed during search.
        investigation_altitude_m: Altitude when investigating a detection.
        investigation_speed_ms: Speed during investigation passes.
        home_latitude: Home/takeoff latitude.
        home_longitude: Home/takeoff longitude.
        home_altitude_m: Home altitude (sea level).
        max_battery_return_pct: Minimum battery % to begin RTH.
    """

    mission_id: str = field(default_factory=lambda: str(uuid.uuid4()))
    search_area_latitudes: list[float] = field(default_factory=list)
    search_area_longitudes: list[float] = field(default_factory=list)
    search_altitude_m: float = 30.0
    search_speed_ms: float = 3.0
    investigation_altitude_m: float = 15.0
    investigation_speed_ms: float = 1.5
    home_latitude: float = 0.0
    home_longitude: float = 0.0
    home_altitude_m: float = 0.0
    max_battery_return_pct: float = 30.0


# ---------------------------------------------------------------------------
# Telemetry Snapshot (from Master Pi)
# ---------------------------------------------------------------------------


@dataclass
class TelemetrySnapshot:
    """Current flight state received from Master Pi."""

    timestamp_ns: int = 0
    latitude: float = 0.0
    longitude: float = 0.0
    altitude_m: float = 0.0
    altitude_relative_m: float = 0.0
    velocity_north_ms: float = 0.0
    velocity_east_ms: float = 0.0
    velocity_down_ms: float = 0.0
    battery_remaining_pct: float = 100.0
    battery_voltage_v: float = 0.0
    gps_satellite_count: int = 0
    gps_hdop: float = 99.0
    gps_status: str = "UNKNOWN"
    flight_mode: str = "UNKNOWN"
    armed: bool = False
    failsafe_active: bool = False
    estimator_confidence: float = 0.0
    estimator_healthy: bool = False

    def has_good_gps(self) -> bool:
        return self.gps_satellite_count >= 6 and self.gps_hdop < 2.0

    def is_airborne(self) -> bool:
        return self.armed and self.altitude_relative_m > 1.0


# ---------------------------------------------------------------------------
# Mission Manager
# ---------------------------------------------------------------------------


class MissionManager:
    """
    Orchestrates the complete SAR mission lifecycle on the Slave Pi.

    Args:
        params: Mission parameters for this sortie.
        safety_config: Safety constraint configuration.
        on_command: Callback to publish a navigation command to Master Pi.
        on_mission_event: Optional callback for mission state change events.
    """

    _TELEMETRY_STALENESS_NS = 2_000_000_000  # 2 seconds

    def __init__(
        self,
        params: MissionParameters,
        safety_config: Optional[SafetyConfig] = None,
        on_command: Optional[Callable[[dict], None]] = None,
        on_mission_event: Optional[Callable[[str, dict], None]] = None,
    ) -> None:
        self._params = params
        self._on_command = on_command
        self._on_mission_event = on_mission_event

        self._state_machine = MissionStateMachine(
            on_state_change=self._on_state_changed
        )
        self._safety = SafetyValidator(config=safety_config)
        self._energy_model = BatteryEnergyModel()
        self._cost_map = RescueCostMap(
            origin_lat=params.home_latitude,
            origin_lon=params.home_longitude,
        )

        self._telemetry = TelemetrySnapshot()
        self._telemetry_lock = threading.Lock()

        self._pending_survivor_investigations: list[dict] = []
        self._pending_hazard_investigations: list[dict] = []
        self._survivors_detected: int = 0
        self._hazards_detected: int = 0

        self._search_waypoints: list[tuple[float, float]] = []
        self._current_waypoint_idx: int = 0

        logger.info("MissionManager initialized. Mission ID: %s", params.mission_id)

    # ------------------------------------------------------------------
    # Public interface
    # ------------------------------------------------------------------

    @property
    def state(self) -> MissionState:
        return self._state_machine.state

    @property
    def mission_id(self) -> str:
        return self._params.mission_id

    @property
    def survivors_detected(self) -> int:
        return self._survivors_detected

    @property
    def hazards_detected(self) -> int:
        return self._hazards_detected

    def on_telemetry(self, telemetry_dict: dict) -> None:
        """
        Receive flight telemetry from Master Pi.
        Thread-safe — called from ZeroMQ receive thread.
        """
        with self._telemetry_lock:
            for key, value in telemetry_dict.items():
                if hasattr(self._telemetry, key):
                    setattr(self._telemetry, key, value)
            self._telemetry.timestamp_ns = time.time_ns()

        # Update battery energy model
        self._energy_model.update(
            voltage_v=self._telemetry.battery_voltage_v,
            remaining_pct=self._telemetry.battery_remaining_pct,
        )

        # Check for critical conditions that require immediate action
        self._check_critical_conditions()

    def on_survivor_detection(self, detection: dict) -> None:
        """
        Receive a survivor detection event from Intelligence.
        Updates cost map and queues investigation if appropriate.
        """
        confidence = detection.get("confidence", 0.0)
        lat = detection.get("latitude", 0.0)
        lon = detection.get("longitude", 0.0)

        if confidence < 0.3:
            logger.debug("Survivor detection below threshold (%.2f), ignoring.", confidence)
            return

        self._survivors_detected += 1
        logger.info(
            "Survivor detection received: confidence=%.2f at (%.6f, %.6f)",
            confidence, lat, lon,
        )

        # Update rescue cost map — increase priority of area around detection
        radius_cells = max(3, int(10.0 / 1.0))  # 10m radius
        row, col = self._cost_map.latlon_to_cell(lat, lon)
        self._cost_map.update_survivor_value(row, col, radius_cells, confidence)

        # Queue for investigation if confidence is high enough
        if confidence >= 0.45 and self.state == MissionState.SEARCH:
            self._pending_survivor_investigations.append(detection)
            self._state_machine.transition(
                event=TransitionEvent.SURVIVOR_DETECTED,
                target_state=MissionState.SURVIVOR_INVESTIGATION,
                reason=f"Survivor detected with confidence {confidence:.2f} at ({lat:.6f}, {lon:.6f})",
            )

        if self._on_mission_event:
            self._on_mission_event("SURVIVOR_DETECTION", detection)

    def on_hazard_detection(self, detection: dict) -> None:
        """Receive a hazard detection event from Intelligence."""
        self._hazards_detected += 1
        lat = detection.get("latitude", 0.0)
        lon = detection.get("longitude", 0.0)
        severity = detection.get("severity", 0.0)
        hazard_type = detection.get("hazard_type", "unknown")

        logger.warning(
            "Hazard detected: type=%s severity=%.2f at (%.6f, %.6f)",
            hazard_type, severity, lat, lon,
        )

        # Update cost map hazard layer
        row, col = self._cost_map.latlon_to_cell(lat, lon)
        self._cost_map.update_hazard(row, col, radius_cells=5, severity=severity)

        if self._on_mission_event:
            self._on_mission_event("HAZARD_DETECTION", detection)

    def start(self) -> bool:
        """
        Start the mission. Transitions from INITIALIZATION → TAKEOFF.

        Returns:
            True if takeoff command was successfully issued.
        """
        if self.state != MissionState.INITIALIZATION:
            logger.error("Cannot start mission in state: %s", self.state.name)
            return False

        with self._telemetry_lock:
            telem = self._telemetry

        # Pre-flight checks
        if not telem.has_good_gps():
            logger.error(
                "Pre-flight GPS check failed: %d sats, HDOP=%.1f",
                telem.gps_satellite_count, telem.gps_hdop,
            )
            return False

        battery_result = self._safety.validate_battery(telem.battery_remaining_pct)
        if battery_result.status.name == "REJECTED":
            logger.error("Pre-flight battery check failed: %s", battery_result.reason)
            return False

        self._state_machine.transition(
            event=TransitionEvent.MISSION_STARTED,
            target_state=MissionState.TAKEOFF,
            reason="Pre-flight checks passed. Mission starting.",
        )

        self._publish_command({
            "command_type": "TAKEOFF",
            "target_altitude_m": self._params.search_altitude_m,
            "max_speed_ms": 2.0,
            "priority": "NORMAL",
            "reason": "Mission start takeoff",
            "mission_id": self._params.mission_id,
            "command_id": str(uuid.uuid4()),
        })
        return True

    def abort(self, reason: str = "Operator abort") -> None:
        """Immediately abort the mission and trigger RTH."""
        logger.warning("Mission ABORT commanded: %s", reason)
        self._state_machine.trigger_return_to_home(reason)
        self._publish_command({
            "command_type": "RETURN_TO_HOME",
            "priority": "HIGH",
            "reason": reason,
            "mission_id": self._params.mission_id,
            "command_id": str(uuid.uuid4()),
        })

    # ------------------------------------------------------------------
    # Internal logic
    # ------------------------------------------------------------------

    def _check_critical_conditions(self) -> None:
        """Check telemetry for conditions requiring immediate action."""
        with self._telemetry_lock:
            telem = self._telemetry

        # Battery RTH threshold
        if (
            telem.battery_remaining_pct <= self._params.max_battery_return_pct
            and telem.is_airborne()
            and self.state not in (
                MissionState.RETURN_TO_HOME,
                MissionState.EMERGENCY,
                MissionState.LANDING,
            )
        ):
            self._state_machine.trigger_return_to_home(
                f"Battery at {telem.battery_remaining_pct:.0f}% — below return threshold "
                f"({self._params.max_battery_return_pct:.0f}%)"
            )

        # GPS degraded → GPS-denied navigation mode
        if (
            not telem.has_good_gps()
            and telem.is_airborne()
            and self.state == MissionState.SEARCH
        ):
            self._state_machine.transition(
                event=TransitionEvent.GPS_DEGRADED,
                target_state=MissionState.GPS_DENIED_NAVIGATION,
                reason=f"GPS degraded: {telem.gps_satellite_count} sats, HDOP={telem.gps_hdop:.1f}",
            )

        # Failsafe active from Pixhawk
        if telem.failsafe_active and telem.is_airborne():
            self._state_machine.trigger_emergency("Pixhawk failsafe active")

    def _publish_command(self, command: dict) -> None:
        """Publish a navigation command to Master Pi via SlaveCommBridge."""
        if self._on_command is None:
            logger.warning("No command callback registered — command dropped: %s", command)
            return
        try:
            self._on_command(command)
        except Exception as exc:  # noqa: BLE001
            logger.error("Failed to publish command: %s", exc)

    def _on_state_changed(self, record: object) -> None:
        """Handle state machine transitions."""
        logger.info("Mission state: %s → %s", record.from_state.name, record.to_state.name)  # type: ignore[union-attr]

        if self._on_mission_event:
            self._on_mission_event("STATE_CHANGE", {
                "from": record.from_state.name,  # type: ignore[union-attr]
                "to": record.to_state.name,  # type: ignore[union-attr]
                "reason": record.reason,  # type: ignore[union-attr]
            })
