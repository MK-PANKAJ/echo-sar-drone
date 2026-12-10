"""
ECHO-SAR Autonomy — Inter-Pi Communication (Slave Side)
=========================================================
Slave Pi (compute node) side of the inter-Pi communication bridge.

The Slave Pi:
    - Subscribes to telemetry published by the Master Pi.
    - Subscribes to mission commands from the Master Pi.
    - Publishes navigation commands to the Master Pi.
    - Publishes survivor/hazard detection events to the Master Pi.
    - Publishes a heartbeat every second so Master can detect failure.

IMPORTANT:
    - If the Master Pi heartbeat is lost, the Slave must stop publishing
      navigation commands (Master is managing the failure independently).
    - The Slave should log the event and attempt reconnection.
    - The Slave does NOT control Pixhawk directly — only the Master does.

Architecture:
    Slave Pi:
        Intelligence events ──► SlaveCommBridge ──► ZeroMQ PUB :5550
        Mission planning    ──► nav_commands     ──► ZeroMQ PUB :5550
        Heartbeat           ──► every 1s         ──► ZeroMQ PUB :5550
        ZeroMQ SUB :5551    ──► telemetry        ──► state estimator
        ZeroMQ SUB :5551    ──► mission_cmd      ──► mission manager
"""

from __future__ import annotations

import logging
import threading
import time
from dataclasses import asdict
from enum import Enum, auto
from typing import Callable, Optional

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Slave Configuration (mirrors InterPiConfig from master side)
# ---------------------------------------------------------------------------


from dataclasses import dataclass


@dataclass
class SlaveCommConfig:
    """
    Inter-Pi communication configuration for the Slave Pi.

    Attributes:
        master_ip: Master Pi IP address.
        slave_ip: Slave Pi own IP address.
        nav_command_port: Port for publishing navigation commands (PUB).
        telemetry_subscribe_port: Port for subscribing to telemetry from Master (SUB).
        heartbeat_interval_s: Interval between Slave heartbeat publications.
        master_heartbeat_timeout_s: Seconds before Master is considered dead.
    """

    master_ip: str = "192.168.10.1"
    slave_ip: str = "192.168.10.2"
    nav_command_port: int = 5550
    telemetry_subscribe_port: int = 5551
    heartbeat_interval_s: float = 1.0
    master_heartbeat_timeout_s: float = 15.0


# ---------------------------------------------------------------------------
# Master Health State (from Slave perspective)
# ---------------------------------------------------------------------------


class MasterHealthState(Enum):
    """Health state of the Master Pi as seen from Slave."""

    UNKNOWN = auto()
    HEALTHY = auto()
    DEGRADED = auto()
    DEAD = auto()


# ---------------------------------------------------------------------------
# Slave Communication Bridge
# ---------------------------------------------------------------------------


class SlaveCommBridge:
    """
    Slave Pi inter-Pi communication bridge.

    Handles all ZeroMQ communication between the Slave Pi (this module)
    and the Master Pi (master_bridge.py).

    Navigation commands are only published when the Master is HEALTHY.
    If Master is DEAD, the Slave stops publishing commands and awaits reconnection.

    Args:
        config: Slave communication configuration.
        on_telemetry: Callback invoked with telemetry dict from Master.
        on_mission_command: Callback invoked with mission command from Master.
        on_master_dead: Optional callback when Master heartbeat is lost.
    """

    def __init__(
        self,
        config: Optional[SlaveCommConfig] = None,
        on_telemetry: Optional[Callable[[dict], None]] = None,
        on_mission_command: Optional[Callable[[dict], None]] = None,
        on_master_dead: Optional[Callable[[], None]] = None,
    ) -> None:
        self._config = config or SlaveCommConfig()
        self._on_telemetry = on_telemetry
        self._on_mission_command = on_mission_command
        self._on_master_dead = on_master_dead

        self._pub_socket = None
        self._sub_socket = None
        self._zmq_context = None
        self._running = False

        self._last_master_heartbeat: float = 0.0
        self._master_health = MasterHealthState.UNKNOWN
        self._health_lock = threading.Lock()

        self._receive_thread: Optional[threading.Thread] = None
        self._heartbeat_thread: Optional[threading.Thread] = None
        self._master_watchdog_thread: Optional[threading.Thread] = None

    @property
    def master_health(self) -> MasterHealthState:
        with self._health_lock:
            return self._master_health

    def start(self) -> bool:
        """Initialize ZeroMQ sockets and start background threads."""
        try:
            import zmq  # type: ignore[import]

            self._zmq_context = zmq.Context()

            # PUB socket — publishes nav commands, detections, heartbeat to Master
            self._pub_socket = self._zmq_context.socket(zmq.PUB)
            self._pub_socket.bind(
                f"tcp://{self._config.slave_ip}:{self._config.nav_command_port}"
            )

            # SUB socket — subscribes to telemetry and heartbeat from Master
            self._sub_socket = self._zmq_context.socket(zmq.SUB)
            self._sub_socket.connect(
                f"tcp://{self._config.master_ip}:{self._config.telemetry_subscribe_port}"
            )
            self._sub_socket.setsockopt_string(zmq.SUBSCRIBE, "")
            self._sub_socket.setsockopt(zmq.RCVTIMEO, 100)

            self._last_master_heartbeat = time.monotonic()
            self._running = True

            for target, name in [
                (self._receive_loop, "slave-receive"),
                (self._heartbeat_loop, "slave-heartbeat"),
                (self._master_watchdog_loop, "slave-master-watchdog"),
            ]:
                t = threading.Thread(target=target, daemon=True, name=name)
                t.start()

            logger.info(
                "SlaveCommBridge started. PUB=%s:%d, SUB=%s:%d",
                self._config.slave_ip,
                self._config.nav_command_port,
                self._config.master_ip,
                self._config.telemetry_subscribe_port,
            )
            return True

        except ImportError:
            logger.error("pyzmq not installed. Install with: pip install pyzmq")
            return False
        except Exception as exc:
            logger.error("Failed to start SlaveCommBridge: %s", exc)
            return False

    def stop(self) -> None:
        self._running = False
        if self._pub_socket:
            self._pub_socket.close()
        if self._sub_socket:
            self._sub_socket.close()
        if self._zmq_context:
            self._zmq_context.term()
        logger.info("SlaveCommBridge stopped.")

    # ------------------------------------------------------------------
    # Publish methods — called by Mission Manager / Intelligence pipeline
    # ------------------------------------------------------------------

    def publish_navigation_command(self, command: dict) -> None:
        """
        Publish a navigation command to the Master Pi.

        Commands are only forwarded when Master is HEALTHY.
        The Master's safety validator will validate the command
        before it reaches Pixhawk.

        Args:
            command: Navigation command dict (AutonomyCommand fields).
        """
        if self.master_health not in (MasterHealthState.HEALTHY,):
            logger.warning(
                "Navigation command NOT sent: Master health=%s", self.master_health.name
            )
            return

        self._publish({"topic": "NAVIGATION_COMMAND", "data": command})

    def publish_survivor_detection(self, detection: dict) -> None:
        """Publish a survivor detection event to the Master Pi / GCS."""
        self._publish({"topic": "SURVIVOR_DETECTION", "data": detection})

    def publish_hazard_detection(self, detection: dict) -> None:
        """Publish a hazard detection event to the Master Pi / GCS."""
        self._publish({"topic": "HAZARD_DETECTION", "data": detection})

    def _publish(self, msg: dict) -> None:
        if self._pub_socket is None or not self._running:
            return
        try:
            msg["ts"] = time.time()
            self._pub_socket.send_json(msg, flags=1)
        except Exception:
            pass

    # ------------------------------------------------------------------
    # Background threads
    # ------------------------------------------------------------------

    def _receive_loop(self) -> None:
        """Receive messages from Master Pi."""
        while self._running:
            if self._sub_socket is None:
                time.sleep(0.1)
                continue
            try:
                msg = self._sub_socket.recv_json()
                topic = msg.get("topic", "")

                if topic == "MASTER_HEARTBEAT":
                    with self._health_lock:
                        self._last_master_heartbeat = time.monotonic()
                        if self._master_health != MasterHealthState.HEALTHY:
                            logger.info("Master Pi heartbeat RESTORED.")
                        self._master_health = MasterHealthState.HEALTHY

                elif topic == "TELEMETRY":
                    if self._on_telemetry:
                        try:
                            self._on_telemetry(msg.get("data", {}))
                        except Exception as exc:  # noqa: BLE001
                            logger.error("on_telemetry callback error: %s", exc)

                elif topic == "MISSION_COMMAND":
                    if self._on_mission_command:
                        try:
                            self._on_mission_command(msg.get("data", {}))
                        except Exception as exc:  # noqa: BLE001
                            logger.error("on_mission_command callback error: %s", exc)

            except Exception:
                pass  # Timeout or transient error

    def _heartbeat_loop(self) -> None:
        """Publish Slave heartbeat to Master every second."""
        while self._running:
            self._publish({"topic": "SLAVE_HEARTBEAT"})
            time.sleep(self._config.heartbeat_interval_s)

    def _master_watchdog_loop(self) -> None:
        """Monitor Master Pi heartbeat and update health state."""
        while self._running:
            time.sleep(0.5)
            with self._health_lock:
                if self._last_master_heartbeat == 0.0:
                    continue
                elapsed = time.monotonic() - self._last_master_heartbeat
                current = self._master_health

            if elapsed >= self._config.master_heartbeat_timeout_s:
                if current != MasterHealthState.DEAD:
                    logger.critical(
                        "MASTER PI DEAD: No heartbeat for %.1fs. "
                        "Stopping navigation command publication.",
                        elapsed,
                    )
                    with self._health_lock:
                        self._master_health = MasterHealthState.DEAD
                    if self._on_master_dead:
                        try:
                            self._on_master_dead()
                        except Exception as exc:  # noqa: BLE001
                            logger.error("on_master_dead callback error: %s", exc)
