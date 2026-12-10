"""
ECHO-SAR Flight — Inter-Pi Communication (Master Side)
=======================================================
Manages communication between Master Pi (flight-critical) and
Slave Pi (compute-intensive) via ZeroMQ over Gigabit Ethernet.

Master Pi role:
    - Publishes flight telemetry to the Slave Pi (10 Hz).
    - Receives navigation commands from the Slave Pi.
    - Receives survivor/hazard detection events from the Slave Pi.
    - Monitors Slave Pi heartbeat via SlaveWatchdog.
    - Triggers RTH autonomously if Slave heartbeat is lost.

CRITICAL SAFETY RULE:
    The Master Pi MUST be able to return the drone safely even if
    the Slave Pi is completely non-functional (crash, power loss, etc.).

    When SlaveWatchdog declares SLAVE_DEAD:
        → Master commands RTH via MAVLink directly.
        → No navigation commands are accepted from Slave.
        → Drone returns home and lands autonomously.

Architecture:
    Slave Pi (192.168.10.2)              Master Pi (192.168.10.1)
    ─────────────────────────────────    ──────────────────────────
    PUB :5550  ──── nav_commands ────►   SUB :5550
               ──── detections ──────►
               ──── heartbeat ───────►
    SUB :5551  ◄─── telemetry ───────    PUB :5551
               ◄─── mission_cmd ──────
               ◄─── heartbeat ─────────
"""

from __future__ import annotations

import json
import logging
import threading
import time
from dataclasses import asdict, dataclass
from enum import Enum, auto
from typing import Callable, Optional

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------


@dataclass
class InterPiConfig:
    """
    Inter-Pi communication configuration for the Master Pi.

    Attributes:
        master_ip: Master Pi IP address.
        slave_ip: Slave Pi IP address.
        nav_command_port: Port for receiving navigation commands from Slave (SUB).
        telemetry_publish_port: Port for publishing telemetry to Slave (PUB).
        slave_heartbeat_warn_s: Seconds without Slave heartbeat before warning.
        slave_heartbeat_timeout_s: Seconds without Slave heartbeat before RTH.
        heartbeat_interval_s: How often Master publishes its own heartbeat.
        telemetry_publish_rate_hz: Telemetry publish rate.
    """

    master_ip: str = "192.168.10.1"
    slave_ip: str = "192.168.10.2"
    nav_command_port: int = 5550
    telemetry_publish_port: int = 5551
    slave_heartbeat_warn_s: float = 5.0
    slave_heartbeat_timeout_s: float = 10.0
    heartbeat_interval_s: float = 1.0
    telemetry_publish_rate_hz: int = 10


# ---------------------------------------------------------------------------
# Slave Health State
# ---------------------------------------------------------------------------


class SlaveHealthState(Enum):
    """Health state of the Slave Pi as seen from Master."""

    UNKNOWN = auto()           # No heartbeat received yet since startup
    HEALTHY = auto()           # Heartbeats arriving normally
    DEGRADED = auto()          # Heartbeat late (warn threshold exceeded)
    DEAD = auto()              # Heartbeat timeout — RTH will be triggered
    RECONNECTED = auto()       # Slave recovered after DEAD state


# ---------------------------------------------------------------------------
# Slave Watchdog
# ---------------------------------------------------------------------------


class SlaveWatchdog:
    """
    Monitors the Slave Pi's heartbeat and triggers RTH on failure.

    Runs as a background thread. On failure detection, calls
    the on_slave_dead callback, which should command RTH via MAVLink.

    Args:
        config: Inter-Pi configuration.
        on_slave_dead: Callback invoked when Slave is declared DEAD.
            This MUST trigger RTH via the MAVLink connection.
        on_slave_degraded: Optional callback for early warning (heartbeat late).
        on_slave_reconnected: Optional callback when Slave recovers.
    """

    def __init__(
        self,
        config: InterPiConfig,
        on_slave_dead: Callable[[], None],
        on_slave_degraded: Optional[Callable[[], None]] = None,
        on_slave_reconnected: Optional[Callable[[], None]] = None,
    ) -> None:
        self._config = config
        self._on_slave_dead = on_slave_dead
        self._on_slave_degraded = on_slave_degraded
        self._on_slave_reconnected = on_slave_reconnected

        self._last_heartbeat_time: float = 0.0
        self._health_state = SlaveHealthState.UNKNOWN
        self._lock = threading.Lock()
        self._running = False
        self._thread: Optional[threading.Thread] = None

    @property
    def health_state(self) -> SlaveHealthState:
        with self._lock:
            return self._health_state

    def record_heartbeat(self) -> None:
        """
        Called when a SLAVE_HEARTBEAT message is received.
        Thread-safe — can be called from the ZeroMQ receive thread.
        """
        now = time.monotonic()
        with self._lock:
            was_dead = self._health_state == SlaveHealthState.DEAD
            self._last_heartbeat_time = now
            self._health_state = SlaveHealthState.HEALTHY

        if was_dead:
            logger.info("Slave Pi heartbeat RESTORED. Slave reconnected.")
            if self._on_slave_reconnected:
                try:
                    self._on_slave_reconnected()
                except Exception as exc:  # noqa: BLE001
                    logger.error("on_slave_reconnected callback error: %s", exc)

    def start(self) -> None:
        """Start the watchdog background thread."""
        self._last_heartbeat_time = time.monotonic()  # Grace period on startup
        self._running = True
        self._thread = threading.Thread(
            target=self._watch_loop,
            daemon=True,
            name="slave-watchdog",
        )
        self._thread.start()
        logger.info(
            "SlaveWatchdog started. Timeout=%.1fs, Warn=%.1fs",
            self._config.slave_heartbeat_timeout_s,
            self._config.slave_heartbeat_warn_s,
        )

    def stop(self) -> None:
        """Stop the watchdog thread."""
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)

    def _watch_loop(self) -> None:
        """Background thread: periodically checks heartbeat age."""
        interval = min(0.05, max(0.01, self._config.slave_heartbeat_warn_s / 2.0))
        while self._running:
            time.sleep(interval)

            with self._lock:
                if self._last_heartbeat_time == 0.0:
                    continue  # Not yet started
                elapsed = time.monotonic() - self._last_heartbeat_time
                current_state = self._health_state

            if elapsed >= self._config.slave_heartbeat_timeout_s:
                if current_state != SlaveHealthState.DEAD:
                    logger.critical(
                        "SLAVE PI DEAD: No heartbeat for %.1fs. Triggering RTH.", elapsed
                    )
                    with self._lock:
                        self._health_state = SlaveHealthState.DEAD
                    try:
                        self._on_slave_dead()
                    except Exception as exc:  # noqa: BLE001
                        logger.critical("on_slave_dead callback FAILED: %s", exc)

            elif elapsed >= self._config.slave_heartbeat_warn_s:
                if current_state not in (SlaveHealthState.DEGRADED, SlaveHealthState.DEAD):
                    logger.warning(
                        "Slave Pi heartbeat LATE: %.1fs since last heartbeat.", elapsed
                    )
                    with self._lock:
                        self._health_state = SlaveHealthState.DEGRADED
                    if self._on_slave_degraded:
                        try:
                            self._on_slave_degraded()
                        except Exception as exc:  # noqa: BLE001
                            logger.error("on_slave_degraded callback error: %s", exc)
            else:
                with self._lock:
                    if self._health_state not in (
                        SlaveHealthState.DEAD,
                        SlaveHealthState.RECONNECTED,
                    ):
                        self._health_state = SlaveHealthState.HEALTHY


# ---------------------------------------------------------------------------
# Master Communication Bridge
# ---------------------------------------------------------------------------


class MasterCommBridge:
    """
    Master Pi inter-Pi communication bridge.

    Publishes telemetry to the Slave Pi and receives navigation commands
    and detection events from the Slave Pi.

    Commands from the Slave are ONLY accepted when the Slave is HEALTHY.
    When the Slave is DEAD/DEGRADED, navigation commands are rejected and
    RTH is maintained.

    Args:
        config: Inter-Pi configuration.
        watchdog: Pre-configured SlaveWatchdog instance.
        on_nav_command: Callback invoked with a validated navigation command dict.
        on_survivor_detection: Callback for survivor detection events from Slave.
        on_hazard_detection: Callback for hazard detection events from Slave.
    """

    def __init__(
        self,
        config: InterPiConfig,
        watchdog: SlaveWatchdog,
        on_nav_command: Optional[Callable[[dict], None]] = None,
        on_survivor_detection: Optional[Callable[[dict], None]] = None,
        on_hazard_detection: Optional[Callable[[dict], None]] = None,
    ) -> None:
        self._config = config
        self._watchdog = watchdog
        self._on_nav_command = on_nav_command
        self._on_survivor_detection = on_survivor_detection
        self._on_hazard_detection = on_hazard_detection

        self._pub_socket = None
        self._sub_socket = None
        self._zmq_context = None
        self._running = False
        self._receive_thread: Optional[threading.Thread] = None
        self._heartbeat_thread: Optional[threading.Thread] = None

    def start(self) -> bool:
        """
        Initialize ZeroMQ context, sockets, and start background threads.

        Returns:
            True if ZeroMQ is available and sockets are bound, False otherwise.
        """
        try:
            import zmq  # type: ignore[import]

            self._zmq_context = zmq.Context()

            # PUB socket — publishes telemetry and heartbeat to Slave
            self._pub_socket = self._zmq_context.socket(zmq.PUB)
            self._pub_socket.bind(
                f"tcp://{self._config.master_ip}:{self._config.telemetry_publish_port}"
            )

            # SUB socket — subscribes to navigation commands and heartbeat from Slave
            self._sub_socket = self._zmq_context.socket(zmq.SUB)
            self._sub_socket.connect(
                f"tcp://{self._config.slave_ip}:{self._config.nav_command_port}"
            )
            self._sub_socket.setsockopt_string(zmq.SUBSCRIBE, "")  # Subscribe to all topics
            self._sub_socket.setsockopt(zmq.RCVTIMEO, 100)  # 100ms receive timeout

            self._running = True

            # Start receive thread
            self._receive_thread = threading.Thread(
                target=self._receive_loop,
                daemon=True,
                name="inter-pi-receive",
            )
            self._receive_thread.start()

            # Start heartbeat publisher thread
            self._heartbeat_thread = threading.Thread(
                target=self._heartbeat_loop,
                daemon=True,
                name="inter-pi-heartbeat",
            )
            self._heartbeat_thread.start()

            logger.info(
                "MasterCommBridge started. PUB=%s:%d SUB=%s:%d",
                self._config.master_ip,
                self._config.telemetry_publish_port,
                self._config.slave_ip,
                self._config.nav_command_port,
            )
            return True

        except ImportError:
            logger.error(
                "pyzmq not installed. Inter-Pi communication unavailable. "
                "Install with: pip install pyzmq"
            )
            return False
        except Exception as exc:
            logger.error("Failed to start MasterCommBridge: %s", exc)
            return False

    def stop(self) -> None:
        """Stop all threads and close ZeroMQ sockets."""
        self._running = False
        for t in (self._receive_thread, self._heartbeat_thread):
            if t and t.is_alive():
                t.join(timeout=2.0)

        if self._pub_socket:
            self._pub_socket.close()
        if self._sub_socket:
            self._sub_socket.close()
        if self._zmq_context:
            self._zmq_context.term()

        logger.info("MasterCommBridge stopped.")

    def publish_telemetry(self, telemetry: dict) -> None:
        """
        Publish flight telemetry to the Slave Pi.

        Args:
            telemetry: Telemetry dict (matches FlightTelemetry dataclass fields).
        """
        if self._pub_socket is None or not self._running:
            return
        try:
            msg = {"topic": "TELEMETRY", "data": telemetry, "ts": time.time()}
            self._pub_socket.send_json(msg, flags=1)  # NOBLOCK
        except Exception:
            pass  # Non-critical — telemetry will be resent next cycle

    # ------------------------------------------------------------------
    # Background threads
    # ------------------------------------------------------------------

    def _receive_loop(self) -> None:
        """Background thread: receive messages from Slave Pi."""
        while self._running:
            if self._sub_socket is None:
                time.sleep(0.1)
                continue
            try:
                msg = self._sub_socket.recv_json()
                self._dispatch_message(msg)
            except Exception:
                pass  # Timeout or transient error — continue

    def _dispatch_message(self, msg: dict) -> None:
        """Dispatch a received message from the Slave Pi."""
        topic = msg.get("topic", "")

        if topic == "SLAVE_HEARTBEAT":
            self._watchdog.record_heartbeat()

        elif topic == "NAVIGATION_COMMAND":
            # Only accept navigation commands when Slave is healthy
            if self._watchdog.health_state in (
                SlaveHealthState.HEALTHY,
                SlaveHealthState.RECONNECTED,
            ):
                if self._on_nav_command:
                    try:
                        self._on_nav_command(msg.get("data", {}))
                    except Exception as exc:  # noqa: BLE001
                        logger.error("on_nav_command callback error: %s", exc)
            else:
                logger.warning(
                    "Navigation command REJECTED: Slave health=%s",
                    self._watchdog.health_state.name,
                )

        elif topic == "SURVIVOR_DETECTION":
            if self._on_survivor_detection:
                try:
                    self._on_survivor_detection(msg.get("data", {}))
                except Exception as exc:  # noqa: BLE001
                    logger.error("on_survivor_detection callback error: %s", exc)

        elif topic == "HAZARD_DETECTION":
            if self._on_hazard_detection:
                try:
                    self._on_hazard_detection(msg.get("data", {}))
                except Exception as exc:  # noqa: BLE001
                    logger.error("on_hazard_detection callback error: %s", exc)

        else:
            logger.debug("Unknown inter-Pi topic: %s", topic)

    def _heartbeat_loop(self) -> None:
        """Background thread: publish Master heartbeat to Slave."""
        while self._running:
            if self._pub_socket is not None:
                try:
                    msg = {"topic": "MASTER_HEARTBEAT", "ts": time.time()}
                    self._pub_socket.send_json(msg, flags=1)
                except Exception:
                    pass
            time.sleep(self._config.heartbeat_interval_s)
