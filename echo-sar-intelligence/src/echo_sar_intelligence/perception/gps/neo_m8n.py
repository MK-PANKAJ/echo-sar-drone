"""
ECHO-SAR Intelligence — NEO-M8N GPS Driver (Slave Pi)
======================================================
Driver for the u-blox NEO-M8N GPS module providing high-precision
GNSS positioning.

Interface:
    UART @ 9600 or 115200 baud (configurable)
    Protocol: NMEA 0183 (GGA, RMC, GSA, GSV sentences)

Output:
    GPSFix objects containing:
    - latitude, longitude, altitude (WGS84)
    - fix_quality, satellites_used, hdop
    - velocity_north_ms, velocity_east_ms (from RMC)
    - timestamp_ns

Configuration for SAR use:
    - 5Hz update rate (configured via UBX protocol on startup)
    - SBAS/EGNOS corrections enabled for improved accuracy in Europe
    - Galileo + GPS constellation for best availability

IMPORTANT:
    The NEO-M8N on the Slave Pi provides position to the Autonomy
    planner. The Pixhawk also has its own GPS (primary for flight control).
    The Slave Pi GPS is used for:
    - Mission waypoint management (current drone position)
    - Geo-tagging survivor/hazard detections
    - GPS-denied estimator correction when available

Cold start: ~26s (first fix after power-on)
Hot start: ~1s (subsequent fixes with almanac cached)
"""

from __future__ import annotations

import logging
import threading
import time
from dataclasses import dataclass
from typing import Callable, Optional

logger = logging.getLogger(__name__)


@dataclass
class NEO_M8N_Config:
    """NEO-M8N driver configuration."""

    device: str = "/dev/ttyAMA1"   # Secondary UART on Pi 4
    baud: int = 115200
    update_rate_hz: int = 5
    min_fix_quality: int = 1        # 0=invalid, 1=GPS fix, 2=DGPS, 4=RTK
    min_satellites: int = 4
    max_hdop: float = 5.0


@dataclass
class GPSFix:
    """A parsed GPS position fix."""

    timestamp_ns: int
    latitude: float               # Decimal degrees (WGS84)
    longitude: float              # Decimal degrees (WGS84)
    altitude_m: float             # Above ellipsoid (meters)
    fix_quality: int              # 0=invalid, 1=GPS, 2=DGPS, 4=RTK
    satellites_used: int
    hdop: float
    velocity_north_ms: float = 0.0
    velocity_east_ms: float = 0.0
    speed_over_ground_ms: float = 0.0
    course_over_ground_deg: float = 0.0
    valid: bool = True


class NEOM8NDriver:
    """
    Driver for the u-blox NEO-M8N GPS module.

    Reads NMEA sentences from UART in a background thread.
    Parses GGA (position/fix quality) and RMC (velocity/course).
    Delivers GPSFix objects via callback.

    Args:
        config: Driver configuration.
        on_fix: Callback invoked with each new GPSFix (valid or not).
    """

    def __init__(
        self,
        config: Optional[NEO_M8N_Config] = None,
        on_fix: Optional[Callable[[GPSFix], None]] = None,
    ) -> None:
        self._config = config or NEO_M8N_Config()
        self._on_fix = on_fix
        self._serial = None
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._latest: Optional[GPSFix] = None
        self._lock = threading.Lock()

        # State from partial sentences
        self._pending_gga: Optional[dict] = None
        self._pending_rmc: Optional[dict] = None

    @property
    def latest(self) -> Optional[GPSFix]:
        """Thread-safe access to the most recent GPS fix."""
        with self._lock:
            return self._latest

    def start(self) -> bool:
        """Open UART and start read thread."""
        try:
            import serial

            self._serial = serial.Serial(
                port=self._config.device,
                baudrate=self._config.baud,
                timeout=1.0,
            )
            # Configure 5Hz update rate via UBX if requested
            if self._config.update_rate_hz == 5:
                self._send_ubx_rate_5hz()

            self._running = True
            self._thread = threading.Thread(
                target=self._read_loop,
                daemon=True,
                name="neom8n-gps",
            )
            self._thread.start()
            logger.info(
                "NEO-M8N GPS started on %s @ %d baud, %dHz.",
                self._config.device, self._config.baud, self._config.update_rate_hz,
            )
            return True
        except ImportError:
            logger.error("pyserial not installed — GPS unavailable.")
            return False
        except Exception as exc:
            logger.error("Failed to open NEO-M8N on %s: %s", self._config.device, exc)
            return False

    def stop(self) -> None:
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        if self._serial and self._serial.is_open:
            self._serial.close()
        logger.info("NEO-M8N GPS stopped.")

    def _read_loop(self) -> None:
        """Background thread: reads NMEA sentences line by line."""
        buf = b""
        while self._running:
            try:
                if not self._serial:
                    break
                chunk = self._serial.read(128)
                if chunk:
                    buf += chunk
                    while b"\r\n" in buf:
                        line, buf = buf.split(b"\r\n", 1)
                        self._parse_nmea(line.decode("ascii", errors="ignore").strip())
            except Exception as exc:
                logger.debug("GPS read error: %s", exc)
                time.sleep(0.05)

    def _parse_nmea(self, sentence: str) -> None:
        """Parse a single NMEA sentence."""
        if not sentence.startswith("$"):
            return
        if not self._validate_checksum(sentence):
            return

        parts = sentence.split(",")
        msg_type = parts[0][1:]  # Remove '$'

        if msg_type in ("GPGGA", "GNGGA"):
            self._parse_gga(parts)
        elif msg_type in ("GPRMC", "GNRMC"):
            self._parse_rmc(parts)

    def _parse_gga(self, parts: list[str]) -> None:
        """Parse GGA sentence (position + fix quality)."""
        try:
            if len(parts) < 10:
                return

            lat_raw = parts[2]
            lat_dir = parts[3]
            lon_raw = parts[4]
            lon_dir = parts[5]
            fix_quality = int(parts[6]) if parts[6] else 0
            sats = int(parts[7]) if parts[7] else 0
            hdop = float(parts[8]) if parts[8] else 99.0
            alt_m = float(parts[9]) if parts[9] else 0.0

            if not lat_raw or not lon_raw:
                return

            lat = self._nmea_to_decimal(lat_raw, lat_dir)
            lon = self._nmea_to_decimal(lon_raw, lon_dir)

            cfg = self._config
            valid = (
                fix_quality >= cfg.min_fix_quality
                and sats >= cfg.min_satellites
                and hdop <= cfg.max_hdop
            )

            fix = GPSFix(
                timestamp_ns=time.time_ns(),
                latitude=lat,
                longitude=lon,
                altitude_m=alt_m,
                fix_quality=fix_quality,
                satellites_used=sats,
                hdop=hdop,
                valid=valid,
            )

            with self._lock:
                self._latest = fix

            if self._on_fix:
                try:
                    self._on_fix(fix)
                except Exception as exc:  # noqa: BLE001
                    logger.warning("on_fix callback error: %s", exc)

        except (ValueError, IndexError) as exc:
            logger.debug("GGA parse error: %s", exc)

    def _parse_rmc(self, parts: list[str]) -> None:
        """Parse RMC sentence (velocity + course over ground)."""
        try:
            if len(parts) < 9:
                return
            speed_knots = float(parts[7]) if parts[7] else 0.0
            course_deg = float(parts[8]) if parts[8] else 0.0
            speed_ms = speed_knots * 0.5144  # Convert knots to m/s

            # Update latest fix with velocity
            import math
            vn = speed_ms * math.cos(math.radians(course_deg))
            ve = speed_ms * math.sin(math.radians(course_deg))

            with self._lock:
                if self._latest:
                    self._latest.velocity_north_ms = vn
                    self._latest.velocity_east_ms = ve
                    self._latest.speed_over_ground_ms = speed_ms
                    self._latest.course_over_ground_deg = course_deg

        except (ValueError, IndexError) as exc:
            logger.debug("RMC parse error: %s", exc)

    def _send_ubx_rate_5hz(self) -> None:
        """Send UBX CFG-RATE command to set 5Hz update rate."""
        if not self._serial:
            return
        # UBX CFG-RATE: 0xB5 0x62 0x06 0x08 <payload> <checksum>
        # Payload: measRate=200ms (5Hz), navRate=1, timeRef=1 (GPS time)
        payload = bytes([0xB5, 0x62, 0x06, 0x08, 0x06, 0x00,
                         0xC8, 0x00,  # measRate = 200ms
                         0x01, 0x00,  # navRate = 1
                         0x01, 0x00,  # timeRef = GPS
                         0xDE, 0x6A]) # Checksum
        try:
            self._serial.write(payload)
            logger.debug("UBX CFG-RATE 5Hz sent.")
        except Exception as exc:
            logger.warning("Failed to set GPS rate: %s", exc)

    @staticmethod
    def _nmea_to_decimal(nmea: str, direction: str) -> float:
        """Convert NMEA DDDMM.MMMM to decimal degrees."""
        if len(nmea) < 3:
            return 0.0
        dot = nmea.index(".")
        degrees = float(nmea[:dot - 2])
        minutes = float(nmea[dot - 2:])
        decimal = degrees + minutes / 60.0
        if direction in ("S", "W"):
            decimal = -decimal
        return decimal

    @staticmethod
    def _validate_checksum(sentence: str) -> bool:
        """Validate NMEA XOR checksum."""
        try:
            if "*" not in sentence:
                return True  # No checksum — accept
            data, chk = sentence[1:].split("*")
            computed = 0
            for c in data:
                computed ^= ord(c)
            return computed == int(chk, 16)
        except Exception:
            return False
