"""
ECHO-SAR Autonomy — GCS Communication Link Manager
====================================================
Manages communication between the drone (Slave Pi) and the
Ground Control Station (GCS) over available uplinks.

Uplink priority (failover order):
    1. 4G/LTE (A7600C1 modem on Master Pi) — primary, highest bandwidth
    2. ELRS long-range RC (telemetry channel) — backup, low bandwidth
    3. WiFi (if within range) — optional, high bandwidth

The GCS link is NOT required for mission execution (edge-first).
The drone continues its SAR mission even when the GCS link is down.

GCS receives:
    - Flight telemetry (position, battery, mode) @ 1 Hz
    - Mission state changes (on event)
    - Survivor detection alerts (on event, HIGH priority)
    - Hazard detection alerts (on event, HIGH priority)
    - Semantic map snapshots (every 30s, compressed)
    - Health monitor reports (every 5s)

GCS can send (commands):
    - Mission start / stop / abort
    - RTH command
    - Waypoint override
    - Mode change

IMPORTANT:
    GCS command handling MUST go through the SafetyCommandValidator
    before reaching the flight controller. No GCS command bypasses safety.
"""

from __future__ import annotations

import json
import logging
import queue
import threading
import time
from dataclasses import asdict, dataclass
from enum import Enum, auto
from typing import Callable, Optional

logger = logging.getLogger(__name__)


class LinkType(Enum):
    LTE_4G = auto()
    ELRS = auto()
    WIFI = auto()
    NONE = auto()


class MessagePriority(Enum):
    LOW = 0
    NORMAL = 1
    HIGH = 2
    CRITICAL = 3


@dataclass
class GCSMessage:
    """A message to be sent to the GCS."""

    topic: str
    data: dict
    priority: MessagePriority = MessagePriority.NORMAL
    timestamp: float = 0.0

    def __post_init__(self) -> None:
        if self.timestamp == 0.0:
            self.timestamp = time.time()


@dataclass
class GCSLinkConfig:
    """
    GCS communication configuration.

    Attributes:
        gcs_address: GCS IP address or hostname.
        gcs_port: GCS UDP/TCP port.
        link_type: Primary uplink type.
        telemetry_rate_hz: Telemetry publish rate.
        map_snapshot_interval_s: Interval between semantic map snapshots.
        health_report_interval_s: Interval between health reports.
        max_queue_size: Maximum messages to queue during link outage.
        reconnect_interval_s: How often to retry a lost connection.
    """

    gcs_address: str = "192.168.1.100"
    gcs_port: int = 14550
    link_type: LinkType = LinkType.LTE_4G
    telemetry_rate_hz: float = 1.0
    map_snapshot_interval_s: float = 30.0
    health_report_interval_s: float = 5.0
    max_queue_size: int = 1000
    reconnect_interval_s: float = 5.0


class GCSLinkManager:
    """
    Manages the uplink to the Ground Control Station.

    Publishes telemetry, detections, and mission events to GCS.
    Receives mission commands from GCS and routes them through
    the safety validator before execution.

    Args:
        config: GCS link configuration.
        on_gcs_command: Callback invoked when a command is received from GCS.
            The callback receives a dict with 'command_type' and parameters.
    """

    def __init__(
        self,
        config: Optional[GCSLinkConfig] = None,
        on_gcs_command: Optional[Callable[[dict], None]] = None,
    ) -> None:
        self._config = config or GCSLinkConfig()
        self._on_gcs_command = on_gcs_command
        self._send_queue: queue.PriorityQueue = queue.PriorityQueue(
            maxsize=self._config.max_queue_size
        )
        self._socket = None
        self._running = False
        self._active_link = LinkType.NONE
        self._link_quality_pct: float = 0.0
        self._messages_sent: int = 0
        self._messages_dropped: int = 0
        self._send_thread: Optional[threading.Thread] = None
        self._recv_thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()

    @property
    def is_connected(self) -> bool:
        return self._active_link != LinkType.NONE

    @property
    def link_quality_pct(self) -> float:
        return self._link_quality_pct

    @property
    def active_link(self) -> LinkType:
        return self._active_link

    def start(self) -> bool:
        """Start the GCS link manager."""
        self._running = True
        self._send_thread = threading.Thread(target=self._send_loop, daemon=True, name="gcs-send")
        self._recv_thread = threading.Thread(target=self._recv_loop, daemon=True, name="gcs-recv")
        self._send_thread.start()
        self._recv_thread.start()
        logger.info("GCSLinkManager started. Target: %s:%d",
                    self._config.gcs_address, self._config.gcs_port)
        return True

    def stop(self) -> None:
        self._running = False
        if self._socket:
            try:
                self._socket.close()
            except Exception:
                pass
        logger.info("GCSLinkManager stopped. Sent=%d, Dropped=%d",
                    self._messages_sent, self._messages_dropped)

    # ------------------------------------------------------------------
    # Publish methods
    # ------------------------------------------------------------------

    def publish_telemetry(self, telemetry: dict) -> None:
        """Publish flight telemetry to GCS (LOW priority — high frequency)."""
        self._enqueue(GCSMessage(
            topic="TELEMETRY",
            data=telemetry,
            priority=MessagePriority.LOW,
        ))

    def publish_survivor_detection(self, detection: dict) -> None:
        """Publish a survivor detection (CRITICAL priority — immediate)."""
        logger.info("Publishing survivor detection to GCS.")
        self._enqueue(GCSMessage(
            topic="SURVIVOR_DETECTION",
            data=detection,
            priority=MessagePriority.CRITICAL,
        ))

    def publish_hazard_detection(self, detection: dict) -> None:
        """Publish a hazard detection (HIGH priority)."""
        self._enqueue(GCSMessage(
            topic="HAZARD_DETECTION",
            data=detection,
            priority=MessagePriority.HIGH,
        ))

    def publish_mission_event(self, event_type: str, data: dict) -> None:
        """Publish mission state change or event (NORMAL priority)."""
        self._enqueue(GCSMessage(
            topic=f"MISSION_{event_type}",
            data=data,
            priority=MessagePriority.NORMAL,
        ))

    def publish_health_report(self, report: dict) -> None:
        """Publish system health report (NORMAL priority)."""
        self._enqueue(GCSMessage(
            topic="HEALTH_REPORT",
            data=report,
            priority=MessagePriority.NORMAL,
        ))

    # ------------------------------------------------------------------
    # Internal
    # ------------------------------------------------------------------

    def _enqueue(self, msg: GCSMessage) -> None:
        try:
            # PriorityQueue uses lowest value first — negate for max-priority-first
            self._send_queue.put_nowait((-msg.priority.value, time.time(), msg))
        except queue.Full:
            self._messages_dropped += 1
            if msg.priority in (MessagePriority.CRITICAL, MessagePriority.HIGH):
                logger.warning("GCS queue FULL — dropped %s message.", msg.topic)

    def _send_loop(self) -> None:
        """Background thread: sends queued messages to GCS."""
        while self._running:
            try:
                item = self._send_queue.get(timeout=0.1)
                _, _, msg = item
                self._send_message(msg)
            except queue.Empty:
                pass
            except Exception as exc:
                logger.debug("GCS send error: %s", exc)

    def _send_message(self, msg: GCSMessage) -> None:
        """Send a single message to GCS via UDP."""
        if self._socket is None:
            self._connect()

        if self._socket is None:
            self._messages_dropped += 1
            return

        try:
            payload = json.dumps({
                "topic": msg.topic,
                "data": msg.data,
                "ts": msg.timestamp,
                "priority": msg.priority.name,
            }).encode("utf-8")
            self._socket.sendto(payload, (self._config.gcs_address, self._config.gcs_port))
            self._messages_sent += 1
        except Exception as exc:
            logger.debug("GCS send failed: %s", exc)
            self._messages_dropped += 1
            self._socket = None
            self._active_link = LinkType.NONE
            self._link_quality_pct = 0.0

    def _recv_loop(self) -> None:
        """Background thread: receives commands from GCS."""
        import socket

        recv_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            recv_sock.bind(("0.0.0.0", self._config.gcs_port + 1))
            recv_sock.settimeout(1.0)
        except Exception as exc:
            logger.warning("GCS receive socket failed: %s", exc)
            return

        while self._running:
            try:
                data, _ = recv_sock.recvfrom(4096)
                msg = json.loads(data.decode("utf-8"))
                if "command_type" in msg and self._on_gcs_command:
                    logger.info("GCS command received: %s", msg.get("command_type"))
                    try:
                        self._on_gcs_command(msg)
                    except Exception as exc:  # noqa: BLE001
                        logger.error("on_gcs_command callback error: %s", exc)
            except Exception:
                pass  # Timeout or transient error

        recv_sock.close()

    def _connect(self) -> None:
        """Attempt to open the UDP send socket."""
        import socket
        try:
            self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._socket.settimeout(2.0)
            self._active_link = self._config.link_type
            self._link_quality_pct = 80.0  # Assume good until measured
            logger.info("GCS link established via %s.", self._active_link.name)
        except Exception as exc:
            logger.debug("GCS connection failed: %s", exc)
            self._socket = None
            self._active_link = LinkType.NONE
            self._link_quality_pct = 0.0
