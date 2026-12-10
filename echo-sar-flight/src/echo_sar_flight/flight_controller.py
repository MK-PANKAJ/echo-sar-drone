"""
ECHO-SAR Flight — Master Flight Controller
===========================================
Top-level orchestrator running on the Master Pi.

Flight Controller: Prometheus-FC (ArduCopter V4.8.x, STM32H743)
Connection:        SERIAL2 (USART2) → Pi /dev/serial0 @ 115200 baud

Wires together:
    - MAVLink connection to Prometheus-FC
    - Inter-Pi communication bridge (SlaveWatchdog + MasterCommBridge)
    - Safety validator
    - RTH / emergency land commands

Failure modes handled:
    1. Slave Pi DEAD → Smart RTL triggered automatically via SlaveWatchdog
    2. Prometheus-FC heartbeat lost → ArduCopter built-in failsafe activates;
       Pi also attempts RTL mode set as belt-and-braces.
    3. Battery critical → RTH triggered by telemetry monitor
    4. GPS lost → ArduCopter switches to ALT_HOLD; GCS alerted

ArduCopter note:
    MAV_CMD_NAV_RETURN_TO_LAUNCH via COMMAND_LONG does NOT work reliably
    on ArduCopter. Use SET_MODE with custom_mode=6 (RTL) instead.
    This module uses MAVLinkConnection.send_rtl() / send_smart_rtl().

This module must be running at all times the drone is in the air.
"""

from __future__ import annotations

import logging
import time
from dataclasses import dataclass
from typing import Optional

from echo_sar_flight.companion.master_bridge import (
    InterPiConfig,
    MasterCommBridge,
    SlaveHealthState,
    SlaveWatchdog,
)
from echo_sar_flight.mavlink.connection import (
    MAVLinkConfig,
    MAVLinkConnection,
    FlightTelemetry,
)

logger = logging.getLogger(__name__)


@dataclass
class FlightControllerConfig:
    """Top-level configuration for the Master Pi flight controller."""

    mavlink: MAVLinkConfig
    inter_pi: InterPiConfig
    home_latitude: float = 0.0
    home_longitude: float = 0.0
    home_altitude_m: float = 0.0


class MasterFlightController:
    """
    Master Pi top-level flight controller.

    Connects to Pixhawk via MAVLink, starts the inter-Pi bridge,
    and handles Slave Pi failure by triggering RTH.

    Args:
        config: Flight controller configuration.
    """

    def __init__(self, config: FlightControllerConfig) -> None:
        self._config = config
        self._latest_telemetry: Optional[FlightTelemetry] = None

        # MAVLink connection to Prometheus-FC
        self._mavlink = MAVLinkConnection(
            config=config.mavlink,
            on_telemetry_update=self._on_telemetry_update,
            on_heartbeat_lost=self._on_fc_heartbeat_lost,
        )

        # Slave watchdog — triggers RTH when Slave Pi is dead
        self._watchdog = SlaveWatchdog(
            config=config.inter_pi,
            on_slave_dead=self._on_slave_dead,
            on_slave_degraded=self._on_slave_degraded,
            on_slave_reconnected=self._on_slave_reconnected,
        )

        # Inter-Pi communication bridge
        self._bridge = MasterCommBridge(
            config=config.inter_pi,
            watchdog=self._watchdog,
            on_nav_command=self._on_nav_command_received,
            on_survivor_detection=self._on_survivor_detection,
            on_hazard_detection=self._on_hazard_detection,
        )

    def start(self) -> bool:
        """
        Start the flight controller:
        1. Connect to Prometheus-FC via MAVLink.
        2. Start the inter-Pi bridge.
        3. Start the Slave watchdog.

        Returns:
            True if all components started successfully.
        """
        logger.info("=== ECHO-SAR Master Flight Controller Starting ===")
        logger.info("FC: Prometheus-FC (ArduCopter, STM32H743, Board 7121)")
        logger.info("MAVLink: %s", self._config.mavlink.connection_string)

        if not self._mavlink.connect():
            logger.critical("Failed to connect to Prometheus-FC. Aborting startup.")
            return False

        # Start inter-Pi bridge (best-effort — system works without Slave at startup)
        if not self._bridge.start():
            logger.warning(
                "Inter-Pi bridge failed to start. "
                "Operating in flight-only mode (no perception/planning)."
            )

        self._watchdog.start()
        logger.info("Master Flight Controller ready. Slave watchdog active.")
        return True

    def stop(self) -> None:
        """Cleanly stop all subsystems."""
        logger.info("Master Flight Controller shutting down.")
        self._watchdog.stop()
        self._bridge.stop()
        self._mavlink.disconnect()

    # ------------------------------------------------------------------
    # RTH / Emergency commands
    # ------------------------------------------------------------------

    def command_return_to_home(self, reason: str) -> bool:
        """
        Command Prometheus-FC to Smart RTL (retraces path back to home).

        Uses SET_MODE with custom_mode=21 (SMART_RTL), falling back to
        mode=6 (RTL) if Smart RTL is unavailable.

        NOTE: MAV_CMD_NAV_RETURN_TO_LAUNCH via COMMAND_LONG is unreliable
        on ArduCopter 4.x. SET_MODE is the correct method.

        This is a DIRECT MAVLink command — bypasses Slave Pi and Autonomy.
        Used for safety-critical RTH only.

        Args:
            reason: Human-readable reason for RTH (logged).

        Returns:
            True if the MAVLink command was sent successfully.
        """
        logger.warning("RTH COMMANDED: %s", reason)
        # Prefer Smart RTL (retraces path, avoids obstacles along the return)
        if self._mavlink.send_smart_rtl():
            logger.warning("Smart RTL activated (mode 21).")
            return True
        # Fallback to standard RTL
        ok = self._mavlink.send_rtl()
        if ok:
            logger.warning("Standard RTL activated (mode 6).")
        return ok

    def command_emergency_land(self, reason: str) -> bool:
        """
        Command an immediate LAND in place (ArduCopter mode 9).

        Args:
            reason: Human-readable reason (logged).

        Returns:
            True if MAVLink command was sent.
        """
        logger.critical("EMERGENCY LAND COMMANDED: %s", reason)
        ok = self._mavlink.send_land()
        if ok:
            logger.critical("LAND mode activated (mode 9).")
        return ok

    def command_loiter(self, reason: str = "hold") -> bool:
        """Command position-hold LOITER (mode 5)."""
        logger.info("LOITER commanded: %s", reason)
        return self._mavlink.send_loiter()

    def command_brake(self, reason: str = "obstacle") -> bool:
        """Command BRAKE mode — immediate velocity stop (mode 17)."""
        logger.warning("BRAKE commanded: %s", reason)
        return self._mavlink.send_brake()

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------

    def _on_telemetry_update(self, telemetry: FlightTelemetry) -> None:
        """Receive telemetry from MAVLink and publish to Slave Pi."""
        self._latest_telemetry = telemetry

        # Forward to Slave Pi (non-blocking — bridge handles socket state)
        self._bridge.publish_telemetry(telemetry.__dict__)

        # Safety: check battery level
        if 0 < telemetry.battery_remaining_pct <= 8.0:
            self.command_emergency_land(
                f"Battery EMERGENCY: {telemetry.battery_remaining_pct:.0f}%"
            )
        elif 0 < telemetry.battery_remaining_pct <= 15.0:
            self.command_return_to_home(
                f"Battery CRITICAL: {telemetry.battery_remaining_pct:.0f}%"
            )

    def _on_fc_heartbeat_lost(self) -> None:
        """
        Handle Prometheus-FC heartbeat loss.

        ArduCopter's built-in GCS failsafe activates after ~5s of heartbeat
        loss (configurable via FS_GCS_ENABLE param). The Pi also sends
        an explicit RTL mode set as belt-and-braces.
        """
        logger.critical(
            "Prometheus-FC heartbeat LOST. "
            "ArduCopter GCS failsafe should activate. "
            "Attempting explicit RTL mode set."
        )
        # Belt-and-braces: explicitly command RTL in case GCS failsafe
        # is configured to only RTH (not fully autonomous)
        self._mavlink.send_rtl()

    def _on_slave_dead(self) -> None:
        """
        Slave Pi declared DEAD by watchdog.

        Trigger RTH immediately. The Slave Pi failure means:
        - No more navigation commands will be processed.
        - No more perception events.
        - Drone must return home and land safely.
        """
        logger.critical(
            "SLAVE PI DEAD — Triggering RTH. "
            "Drone will return home without perception/planning capability."
        )
        self.command_return_to_home("Slave Pi heartbeat lost. Autonomous RTH activated.")

    def _on_slave_degraded(self) -> None:
        """Slave Pi heartbeat is late — warn but don't yet RTH."""
        logger.warning(
            "Slave Pi heartbeat LATE. Watchdog will trigger RTH if not restored within %.1fs.",
            self._config.inter_pi.slave_heartbeat_timeout_s
            - self._config.inter_pi.slave_heartbeat_warn_s,
        )

    def _on_slave_reconnected(self) -> None:
        """Slave Pi reconnected after being declared dead."""
        logger.info(
            "Slave Pi RECONNECTED. Resuming normal operation. "
            "Note: If RTH was in progress, it must be manually cancelled by operator."
        )

    def _on_nav_command_received(self, command: dict) -> None:
        """
        Receive a navigation command from the Slave Pi.

        Commands are only forwarded to MAVLink if the Slave is healthy
        (enforced in MasterCommBridge._dispatch_message).

        TODO: Apply safety validation before forwarding to MAVLink.
        """
        logger.debug("Navigation command received from Slave: %s", command)
        # Safety validation goes here before forwarding to MAVLink
        # For now, log and acknowledge

    def _on_survivor_detection(self, detection: dict) -> None:
        """Log survivor detection event received from Slave Pi."""
        logger.info(
            "Survivor detection from Slave: confidence=%.2f lat=%.6f lon=%.6f",
            detection.get("confidence", 0.0),
            detection.get("latitude", 0.0),
            detection.get("longitude", 0.0),
        )

    def _on_hazard_detection(self, detection: dict) -> None:
        """Log hazard detection event received from Slave Pi."""
        logger.warning(
            "Hazard detection from Slave: type=%s severity=%.2f",
            detection.get("hazard_type", "unknown"),
            detection.get("severity", 0.0),
        )
