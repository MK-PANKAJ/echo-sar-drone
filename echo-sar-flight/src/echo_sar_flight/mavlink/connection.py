"""
ECHO-SAR Flight — MAVLink Connection (ArduCopter / Prometheus-FC)
==================================================================
Target hardware: Prometheus-FC (DevEBox STM32H743VIT6, Board ID 7121)
Firmware:        ArduCopter V4.8.x
Connection:      SERIAL2 (USART2, PD5/PD6) → Pi /dev/serial0 @ 115200 baud
Protocol:        MAVLink 2
Level shifter:   Required (STM32 is 3.3 V; Pi UART is 3.3 V — direct OK if
                 both run at 3.3 V, but verify before wiring).

ArduCopter command rules (NOT PX4):
    ✅  Flight-mode changes   → SET_MODE  (send_set_mode)
    ✅  Arm / Disarm          → COMMAND_LONG MAV_CMD_COMPONENT_ARM_DISARM
    ✅  Takeoff               → COMMAND_LONG MAV_CMD_NAV_TAKEOFF
    ✅  Velocity (GUIDED)     → SET_POSITION_TARGET_LOCAL_NED
    ❌  RTH via COMMAND_LONG  → silently ignored on ArduCopter — use SET_MODE(6)
    ❌  Land via COMMAND_LONG → silently ignored on ArduCopter — use SET_MODE(9)

ArduCopter flight modes used in ECHO-SAR:
    STABILIZE=0  ALT_HOLD=2  AUTO=3  GUIDED=4
    LOITER=5     RTL=6       LAND=9  BRAKE=17   SMART_RTL=21
"""

from __future__ import annotations

import logging
import threading
import time
from dataclasses import dataclass
from enum import Enum, auto
from typing import Callable, Optional

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# ArduCopter flight mode map (Prometheus-FC)
# ---------------------------------------------------------------------------

FLIGHT_MODES: dict[int, str] = {
    0: "STABILIZE", 1: "ACRO",    2: "ALT_HOLD", 3: "AUTO",
    4: "GUIDED",    5: "LOITER",  6: "RTL",       7: "CIRCLE",
    9: "LAND",      11: "DRIFT",  13: "SPORT",    15: "AUTOTUNE",
    16: "POSHOLD",  17: "BRAKE",  21: "SMART_RTL",
}

# Named constants used throughout ECHO-SAR
MODE_STABILIZE = 0
MODE_ALT_HOLD  = 2
MODE_AUTO      = 3
MODE_GUIDED    = 4
MODE_LOITER    = 5
MODE_RTL       = 6
MODE_LAND      = 9
MODE_BRAKE     = 17
MODE_SMART_RTL = 21


# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------

@dataclass
class MAVLinkConfig:
    """
    MAVLink connection configuration for Prometheus-FC.

    connection_string examples:
        "/dev/serial0,115200"    — Pi hardware UART to FC SERIAL2
        "udp:0.0.0.0:14550"     — SITL / simulation
        "tcp:127.0.0.1:5760"    — MAVProxy TCP bridge
    """
    connection_string: str = "/dev/serial0,115200"
    source_system: int = 1
    source_component: int = 1
    heartbeat_timeout_s: float = 3.0
    telemetry_rate_hz: int = 10


# ---------------------------------------------------------------------------
# Connection state
# ---------------------------------------------------------------------------

class ConnectionState(Enum):
    DISCONNECTED   = auto()
    CONNECTING     = auto()
    CONNECTED      = auto()
    HEARTBEAT_LOST = auto()
    ERROR          = auto()


# ---------------------------------------------------------------------------
# Telemetry snapshot
# ---------------------------------------------------------------------------

@dataclass
class FlightTelemetry:
    """Latest flight state decoded from ArduCopter MAVLink messages."""
    timestamp_ns: int

    # Position (WGS-84)
    latitude: float = 0.0
    longitude: float = 0.0
    altitude_m: float = 0.0
    altitude_relative_m: float = 0.0

    # Velocity NED (m/s)
    velocity_north_ms: float = 0.0
    velocity_east_ms: float = 0.0
    velocity_down_ms: float = 0.0

    # Attitude
    roll_rad: float = 0.0
    pitch_rad: float = 0.0
    yaw_rad: float = 0.0

    # Battery
    battery_voltage_v: float = 0.0
    battery_current_a: float = 0.0
    battery_remaining_pct: float = 0.0

    # GPS
    gps_satellite_count: int = 0
    gps_hdop: float = 99.0
    gps_fix_type: int = 0     # 0=no fix, 3=3D fix

    # ArduCopter state
    flight_mode: str = "UNKNOWN"
    armed: bool = False
    failsafe_active: bool = False  # True when system_status == MAV_STATE_CRITICAL

    # EKF / estimator health (from SYS_STATUS bit 22)
    estimator_healthy: bool = False
    estimator_confidence: float = 0.0


# ---------------------------------------------------------------------------
# MAVLink connection
# ---------------------------------------------------------------------------

class MAVLinkConnection:
    """
    MAVLink 2 connection to Prometheus-FC (ArduCopter).

    Background thread decodes telemetry and monitors heartbeat.
    All mode changes use SET_MODE (not COMMAND_LONG).
    """

    def __init__(
        self,
        config: Optional[MAVLinkConfig] = None,
        on_telemetry_update: Optional[Callable[[FlightTelemetry], None]] = None,
        on_heartbeat_lost: Optional[Callable[[], None]] = None,
    ) -> None:
        self._config = config or MAVLinkConfig()
        self._on_telemetry_update = on_telemetry_update
        self._on_heartbeat_lost = on_heartbeat_lost

        self._conn = None
        self._state = ConnectionState.DISCONNECTED
        self._telem = FlightTelemetry(timestamp_ns=time.time_ns())
        self._lock = threading.Lock()
        self._last_hb: float = 0.0
        self._rx_thread: Optional[threading.Thread] = None
        self._running = False

    # ------------------------------------------------------------------
    # Public properties
    # ------------------------------------------------------------------

    @property
    def state(self) -> ConnectionState:
        return self._state

    @property
    def connected(self) -> bool:
        return self._state == ConnectionState.CONNECTED

    @property
    def telemetry(self) -> FlightTelemetry:
        with self._lock:
            return FlightTelemetry(**self._telem.__dict__)

    # ------------------------------------------------------------------
    # Connection lifecycle
    # ------------------------------------------------------------------

    def connect(self) -> bool:
        try:
            from pymavlink import mavutil
            self._state = ConnectionState.CONNECTING
            logger.info("Connecting to Prometheus-FC: %s", self._config.connection_string)

            self._conn = mavutil.mavlink_connection(
                self._config.connection_string,
                source_system=self._config.source_system,
                source_component=self._config.source_component,
            )
            msg = self._conn.wait_heartbeat(timeout=10)
            if msg is None:
                raise TimeoutError("No heartbeat in 10 s")

            self._last_hb = time.monotonic()
            self._state = ConnectionState.CONNECTED
            mode = FLIGHT_MODES.get(msg.custom_mode, str(msg.custom_mode))
            logger.info(
                "Connected. System=%d  Mode=%s  Armed=%s",
                self._conn.target_system, mode,
                bool(msg.base_mode & 0x80),
            )

            self._request_streams()

            self._running = True
            self._rx_thread = threading.Thread(
                target=self._rx_loop, daemon=True, name="mavlink-rx"
            )
            self._rx_thread.start()
            return True

        except ImportError:
            logger.error("pymavlink not installed.")
            self._state = ConnectionState.ERROR
            return False
        except Exception as exc:
            logger.error("Connect failed: %s", exc)
            self._state = ConnectionState.ERROR
            return False

    def disconnect(self) -> None:
        self._running = False
        if self._rx_thread and self._rx_thread.is_alive():
            self._rx_thread.join(timeout=2.0)
        if self._conn:
            self._conn.close()
            self._conn = None
        self._state = ConnectionState.DISCONNECTED
        logger.info("MAVLink disconnected.")

    # ------------------------------------------------------------------
    # ArduCopter commands — SET_MODE for all flight mode changes
    # ------------------------------------------------------------------

    def send_set_mode(self, mode: int) -> bool:
        """Set ArduCopter flight mode by number. The correct method for all modes."""
        if not self.connected or self._conn is None:
            return False
        try:
            from pymavlink import mavutil
            self._conn.mav.set_mode_send(
                self._conn.target_system,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                mode,
            )
            logger.info("SET_MODE → %s (%d)", FLIGHT_MODES.get(mode, mode), mode)
            return True
        except Exception as exc:
            logger.error("SET_MODE failed: %s", exc)
            return False

    def send_rtl(self) -> bool:
        """RTL — Return to Launch (mode 6)."""
        return self.send_set_mode(MODE_RTL)

    def send_smart_rtl(self) -> bool:
        """Smart RTL — retraces flight path home (mode 21). Prefer over RTL."""
        return self.send_set_mode(MODE_SMART_RTL)

    def send_land(self) -> bool:
        """Land in place immediately (mode 9)."""
        return self.send_set_mode(MODE_LAND)

    def send_loiter(self) -> bool:
        """Loiter — GPS position hold (mode 5)."""
        return self.send_set_mode(MODE_LOITER)

    def send_brake(self) -> bool:
        """Brake — immediate velocity stop, then position hold (mode 17)."""
        return self.send_set_mode(MODE_BRAKE)

    def send_guided(self) -> bool:
        """Switch to GUIDED mode for programmatic velocity/position commands."""
        return self.send_set_mode(MODE_GUIDED)

    # ------------------------------------------------------------------
    # ArduCopter commands — COMMAND_LONG (used only where it works)
    # ------------------------------------------------------------------

    def send_arm(self, force: bool = False) -> bool:
        """Arm motors. Set force=True to bypass pre-arm checks (testing only)."""
        return self._command_long(
            "MAV_CMD_COMPONENT_ARM_DISARM", 400, 1.0, 2989.0 if force else 0.0
        )

    def send_disarm(self) -> bool:
        """Disarm motors."""
        return self._command_long("MAV_CMD_COMPONENT_ARM_DISARM", 400, 0.0)

    def send_takeoff(self, altitude_m: float) -> bool:
        """Takeoff to target altitude (m AGL). Must be in GUIDED mode first."""
        return self._command_long("MAV_CMD_NAV_TAKEOFF", 22, 0, 0, 0, 0, 0, 0, altitude_m)

    def send_velocity_ned(
        self, vn: float, ve: float, vd: float, yaw_rate: float = 0.0
    ) -> bool:
        """
        Send NED velocity setpoint in GUIDED mode.

        Args:
            vn, ve, vd: Velocity in m/s (NED frame).
            yaw_rate: Yaw rate in rad/s (0 = maintain heading).
        """
        if not self.connected or self._conn is None:
            return False
        try:
            from pymavlink import mavutil
            # type_mask: ignore position + acceleration, use velocity only
            TYPE_MASK_VEL_ONLY = 0b0000111111000111
            self._conn.mav.set_position_target_local_ned_send(
                0,                          # time_boot_ms (ignored)
                self._conn.target_system,
                self._conn.target_component,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                TYPE_MASK_VEL_ONLY,
                0, 0, 0,                    # position (ignored)
                vn, ve, vd,                 # velocity
                0, 0, 0,                    # acceleration (ignored)
                0, yaw_rate,               # yaw, yaw_rate
            )
            return True
        except Exception as exc:
            logger.error("send_velocity_ned failed: %s", exc)
            return False

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    def _command_long(self, name: str, cmd_id: int, *params) -> bool:
        if not self.connected or self._conn is None:
            return False
        p = list(params) + [0.0] * (7 - len(params))
        try:
            self._conn.mav.command_long_send(
                self._conn.target_system, self._conn.target_component,
                cmd_id, 0, *p[:7],
            )
            logger.info("COMMAND_LONG %s (%d)", name, cmd_id)
            return True
        except Exception as exc:
            logger.error("COMMAND_LONG %s failed: %s", name, exc)
            return False

    def _rx_loop(self) -> None:
        while self._running:
            self._check_heartbeat()
            if self._conn is None:
                time.sleep(0.1)
                continue
            try:
                msg = self._conn.recv_match(blocking=True, timeout=0.1)
                if msg:
                    self._handle(msg)
            except Exception as exc:
                logger.warning("RX error: %s", exc)

    def _handle(self, msg: object) -> None:
        t = msg.get_type()  # type: ignore[union-attr]

        if t == "HEARTBEAT":
            self._last_hb = time.monotonic()
            if self._state == ConnectionState.HEARTBEAT_LOST:
                logger.info("Heartbeat restored.")
                self._state = ConnectionState.CONNECTED
            mode = FLIGHT_MODES.get(int(msg.custom_mode), f"MODE_{msg.custom_mode}")  # type: ignore[union-attr]
            with self._lock:
                self._telem.flight_mode = mode
                self._telem.armed = bool(msg.base_mode & 0x80)  # type: ignore[union-attr]
                self._telem.failsafe_active = (msg.system_status == 5)  # MAV_STATE_CRITICAL  # type: ignore[union-attr]

        elif t == "GLOBAL_POSITION_INT":
            with self._lock:
                self._telem.timestamp_ns = time.time_ns()
                self._telem.latitude = msg.lat / 1e7  # type: ignore[union-attr]
                self._telem.longitude = msg.lon / 1e7  # type: ignore[union-attr]
                self._telem.altitude_m = msg.alt / 1000.0  # type: ignore[union-attr]
                self._telem.altitude_relative_m = msg.relative_alt / 1000.0  # type: ignore[union-attr]
                self._telem.velocity_north_ms = msg.vx / 100.0  # type: ignore[union-attr]
                self._telem.velocity_east_ms = msg.vy / 100.0  # type: ignore[union-attr]
                self._telem.velocity_down_ms = msg.vz / 100.0  # type: ignore[union-attr]
            if self._on_telemetry_update:
                try:
                    self._on_telemetry_update(self.telemetry)
                except Exception as exc:
                    logger.warning("telemetry callback error: %s", exc)

        elif t == "ATTITUDE":
            with self._lock:
                self._telem.roll_rad = msg.roll  # type: ignore[union-attr]
                self._telem.pitch_rad = msg.pitch  # type: ignore[union-attr]
                self._telem.yaw_rad = msg.yaw  # type: ignore[union-attr]

        elif t == "BATTERY_STATUS":
            with self._lock:
                v = msg.voltages[0] if msg.voltages else 65535  # type: ignore[union-attr]
                if v != 65535:
                    self._telem.battery_voltage_v = v / 1000.0
                self._telem.battery_current_a = msg.current_battery / 100.0  # type: ignore[union-attr]
                self._telem.battery_remaining_pct = float(msg.battery_remaining)  # type: ignore[union-attr]

        elif t == "GPS_RAW_INT":
            with self._lock:
                self._telem.gps_satellite_count = msg.satellites_visible  # type: ignore[union-attr]
                self._telem.gps_hdop = msg.eph / 100.0  # type: ignore[union-attr]
                self._telem.gps_fix_type = msg.fix_type  # type: ignore[union-attr]

        elif t == "SYS_STATUS":
            # Bit 22 = MAV_SYS_STATUS_AHRS — EKF attitude health
            with self._lock:
                ekf_ok = bool(msg.onboard_control_sensors_health & (1 << 22))  # type: ignore[union-attr]
                self._telem.estimator_healthy = ekf_ok
                self._telem.estimator_confidence = 1.0 if ekf_ok else 0.0

    def _check_heartbeat(self) -> None:
        if not self._last_hb or self._state != ConnectionState.CONNECTED:
            return
        elapsed = time.monotonic() - self._last_hb
        if elapsed > self._config.heartbeat_timeout_s:
            logger.critical("FC heartbeat LOST (%.1fs ago)", elapsed)
            self._state = ConnectionState.HEARTBEAT_LOST
            if self._on_heartbeat_lost:
                try:
                    self._on_heartbeat_lost()
                except Exception as exc:
                    logger.error("heartbeat_lost callback error: %s", exc)

    def _request_streams(self) -> None:
        if self._conn is None:
            return
        try:
            from pymavlink import mavutil
            self._conn.mav.request_data_stream_send(
                self._conn.target_system, self._conn.target_component,
                mavutil.mavlink.MAV_DATA_STREAM_ALL,
                self._config.telemetry_rate_hz, 1,
            )
            logger.info("Requested ArduCopter streams @ %d Hz", self._config.telemetry_rate_hz)
        except Exception as exc:
            logger.warning("Stream request failed: %s", exc)
