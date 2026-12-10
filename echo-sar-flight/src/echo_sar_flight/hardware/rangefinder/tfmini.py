"""
ECHO-SAR Flight — TFmini-S Rangefinder Driver
===============================================
Driver for the TFmini-S time-of-flight rangefinder.
Provides height-above-ground measurements used for:
    - Altitude hold at low altitude (supplement to barometer)
    - Optical flow velocity scaling (range × pixels/s = m/s)
    - Landing flare detection (detect ground proximity)
    - Obstacle detection below the drone

Hardware:
    - Sensor: TFmini-S (Benewake)
    - Interface: UART @ 115200 baud
    - Range: 0.1m – 12m (reliable to ~8m for SAR use)
    - Update rate: 100Hz
    - Output: distance_cm + signal_strength + temperature

IMPORTANT:
    - The rangefinder measures distance along the pointing axis.
    - If the drone is tilted, the measurement is NOT purely vertical.
    - Apply a tilt compensation when deriving height above ground:
      true_height = range_m * cos(pitch) * cos(roll)
    - Readings above max_range_m or with low signal_strength are invalid.
    - Do NOT use a single invalid reading to trigger altitude-critical actions.
"""

from __future__ import annotations

import logging
import struct
import threading
import time
from dataclasses import dataclass
from typing import Callable, Optional

logger = logging.getLogger(__name__)

# TFmini-S frame format: 9 bytes
# [0x59, 0x59, dist_L, dist_H, str_L, str_H, reserved, reserved, checksum]
_TFMINI_HEADER = b'\x59\x59'
_FRAME_LEN = 9


@dataclass
class RangefinderConfig:
    """TFmini-S configuration."""

    device: str = "/dev/ttyUSB0"
    baud: int = 115200
    max_range_m: float = 8.0
    min_range_m: float = 0.10
    min_signal_strength: int = 100
    tilt_compensation: bool = True


@dataclass
class RangefinderReading:
    """A single TFmini-S distance reading."""

    timestamp_ns: int
    range_m: float
    signal_strength: int
    valid: bool
    temperature_celsius: Optional[float] = None


class TFminiDriver:
    """
    Driver for the TFmini-S LIDAR rangefinder.

    Reads frames from the serial port in a background thread
    and calls the callback with each valid reading.

    Args:
        config: Rangefinder configuration.
        on_reading: Callback invoked with each new RangefinderReading.
    """

    def __init__(
        self,
        config: Optional[RangefinderConfig] = None,
        on_reading: Optional[Callable[[RangefinderReading], None]] = None,
    ) -> None:
        self._config = config or RangefinderConfig()
        self._on_reading = on_reading
        self._serial = None
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._latest: Optional[RangefinderReading] = None
        self._lock = threading.Lock()

    @property
    def latest(self) -> Optional[RangefinderReading]:
        """Thread-safe access to the most recent reading."""
        with self._lock:
            return self._latest

    def start(self) -> bool:
        """Open the serial port and start the read thread."""
        try:
            import serial

            self._serial = serial.Serial(
                port=self._config.device,
                baudrate=self._config.baud,
                timeout=0.1,
            )
            self._running = True
            self._thread = threading.Thread(
                target=self._read_loop,
                daemon=True,
                name="tfmini-read",
            )
            self._thread.start()
            logger.info("TFmini-S started on %s @ %d baud.", self._config.device, self._config.baud)
            return True

        except ImportError:
            logger.error("pyserial not installed. TFmini-S unavailable.")
            return False
        except Exception as exc:
            logger.error("Failed to open TFmini-S port %s: %s", self._config.device, exc)
            return False

    def stop(self) -> None:
        """Stop the read thread and close the serial port."""
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        if self._serial and self._serial.is_open:
            self._serial.close()
        logger.info("TFmini-S stopped.")

    def _read_loop(self) -> None:
        """Background thread: reads and parses TFmini-S frames."""
        buf = bytearray()

        while self._running:
            if self._serial is None:
                break
            try:
                chunk = self._serial.read(32)
                if chunk:
                    buf.extend(chunk)

                # Find frame headers
                while len(buf) >= _FRAME_LEN:
                    idx = buf.find(_TFMINI_HEADER)
                    if idx == -1:
                        buf.clear()
                        break
                    if idx > 0:
                        del buf[:idx]
                    if len(buf) < _FRAME_LEN:
                        break

                    frame = buf[:_FRAME_LEN]
                    # Validate checksum
                    checksum = sum(frame[:8]) & 0xFF
                    if checksum == frame[8]:
                        reading = self._parse_frame(frame)
                        with self._lock:
                            self._latest = reading
                        if self._on_reading:
                            try:
                                self._on_reading(reading)
                            except Exception as exc:  # noqa: BLE001
                                logger.warning("on_reading callback error: %s", exc)
                    del buf[:_FRAME_LEN]

            except Exception as exc:
                logger.warning("TFmini-S read error: %s", exc)
                time.sleep(0.01)

    def _parse_frame(self, frame: bytearray) -> RangefinderReading:
        """Parse a validated 9-byte TFmini-S frame."""
        dist_cm = frame[2] | (frame[3] << 8)
        strength = frame[4] | (frame[5] << 8)
        range_m = dist_cm / 100.0
        cfg = self._config

        valid = (
            cfg.min_range_m <= range_m <= cfg.max_range_m
            and strength >= cfg.min_signal_strength
        )

        return RangefinderReading(
            timestamp_ns=time.time_ns(),
            range_m=range_m,
            signal_strength=strength,
            valid=valid,
        )
