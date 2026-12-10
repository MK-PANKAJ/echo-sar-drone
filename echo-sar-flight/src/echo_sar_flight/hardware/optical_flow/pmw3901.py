"""
ECHO-SAR Flight — PMW3901 Optical Flow Driver
===============================================
Driver for the PMW3901 optical flow sensor.

The PMW3901 measures pixel displacement between consecutive frames,
giving a 2D velocity estimate when paired with a rangefinder for scaling.

Hardware:
    - Sensor: PMW3901 (Pixart)
    - Interface: SPI
    - Update rate: Up to 100Hz
    - Field of View: 42° × 42°
    - Minimum height: ~0.08m (too close → invalid)
    - Maximum useful height: ~5m (beyond this, noise dominates)

Pairing with rangefinder:
    The PMW3901 output is in pixels/frame (raw).
    To convert to velocity (m/s):
        vx_ms = flow_x_raw × range_m × scale_factor / dt_s
        vy_ms = flow_y_raw × range_m × scale_factor / dt_s

    Where scale_factor accounts for pixel-to-angle conversion and
    must be calibrated for the specific sensor and lens combination.

IMPORTANT:
    - Optical flow is only reliable when:
      1. The sensor has a clear, textured ground view.
      2. The rangefinder provides a valid height reading.
      3. The drone is not in fast rotation (high yaw rate = flow error).
    - Optical flow velocity in yaw is unreliable — subtract gyro contribution.
"""

from __future__ import annotations

import logging
import threading
import time
from dataclasses import dataclass
from typing import Callable, Optional

logger = logging.getLogger(__name__)


@dataclass
class OpticalFlowConfig:
    """PMW3901 driver configuration."""

    spi_bus: int = 0
    spi_device: int = 0
    spi_speed_hz: int = 2_000_000
    update_rate_hz: int = 100
    scale_factor: float = 1.0        # Pixel-to-angle scale — must be calibrated
    min_valid_range_m: float = 0.08
    max_valid_range_m: float = 5.0
    enable_yaw_compensation: bool = True


@dataclass
class OpticalFlowReading:
    """A single optical flow measurement."""

    timestamp_ns: int
    flow_x_raw: int       # Raw pixel displacement X (forward)
    flow_y_raw: int       # Raw pixel displacement Y (right)
    valid: bool
    range_m: Optional[float] = None   # Height from paired rangefinder
    vx_ms: Optional[float] = None     # Scaled X velocity (m/s)
    vy_ms: Optional[float] = None     # Scaled Y velocity (m/s)
    dt_s: float = 0.01


class PMW3901Driver:
    """
    Driver for the PMW3901 optical flow sensor via SPI.

    Reads flow data at the configured rate in a background thread.
    Scales flow to velocity when range data is available.

    Args:
        config: Optical flow configuration.
        on_reading: Callback invoked with each new OpticalFlowReading.
    """

    def __init__(
        self,
        config: Optional[OpticalFlowConfig] = None,
        on_reading: Optional[Callable[[OpticalFlowReading], None]] = None,
    ) -> None:
        self._config = config or OpticalFlowConfig()
        self._on_reading = on_reading
        self._sensor = None
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._latest_range_m: Optional[float] = None
        self._latest: Optional[OpticalFlowReading] = None
        self._lock = threading.Lock()
        self._last_read_time: float = 0.0

    @property
    def latest(self) -> Optional[OpticalFlowReading]:
        with self._lock:
            return self._latest

    def update_range(self, range_m: float) -> None:
        """
        Update the paired rangefinder reading used for velocity scaling.
        Thread-safe — call from rangefinder callback.
        """
        with self._lock:
            self._latest_range_m = range_m

    def start(self) -> bool:
        """Initialize SPI sensor and start the read thread."""
        try:
            from pmw3901 import PMW3901  # type: ignore[import]

            self._sensor = PMW3901(
                spi_port=self._config.spi_bus,
                spi_cs=self._config.spi_device,
            )
            self._running = True
            self._last_read_time = time.monotonic()
            self._thread = threading.Thread(
                target=self._read_loop,
                daemon=True,
                name="pmw3901-read",
            )
            self._thread.start()
            logger.info("PMW3901 optical flow started (SPI%d.%d).",
                       self._config.spi_bus, self._config.spi_device)
            return True

        except ImportError:
            logger.error(
                "pmw3901 library not installed. "
                "Install with: pip install pmw3901"
            )
            return False
        except Exception as exc:
            logger.error("Failed to initialize PMW3901: %s", exc)
            return False

    def stop(self) -> None:
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        logger.info("PMW3901 optical flow stopped.")

    def _read_loop(self) -> None:
        """Background thread: reads flow sensor at configured rate."""
        interval_s = 1.0 / self._config.update_rate_hz

        while self._running:
            t0 = time.monotonic()

            if self._sensor is not None:
                try:
                    fx, fy = self._sensor.get_motion()
                    now = time.monotonic()
                    dt_s = now - self._last_read_time
                    self._last_read_time = now

                    with self._lock:
                        range_m = self._latest_range_m

                    cfg = self._config
                    valid_range = (
                        range_m is not None
                        and cfg.min_valid_range_m <= range_m <= cfg.max_valid_range_m
                    )

                    vx_ms: Optional[float] = None
                    vy_ms: Optional[float] = None

                    if valid_range and range_m is not None and dt_s > 0:
                        scale = range_m * cfg.scale_factor / dt_s
                        vx_ms = fx * scale
                        vy_ms = fy * scale

                    reading = OpticalFlowReading(
                        timestamp_ns=time.time_ns(),
                        flow_x_raw=int(fx),
                        flow_y_raw=int(fy),
                        valid=valid_range,
                        range_m=range_m,
                        vx_ms=vx_ms,
                        vy_ms=vy_ms,
                        dt_s=dt_s,
                    )

                    with self._lock:
                        self._latest = reading

                    if self._on_reading:
                        try:
                            self._on_reading(reading)
                        except Exception as exc:  # noqa: BLE001
                            logger.warning("on_reading callback error: %s", exc)

                except Exception as exc:
                    logger.warning("PMW3901 read error: %s", exc)

            elapsed = time.monotonic() - t0
            sleep_time = max(0.0, interval_s - elapsed)
            if sleep_time > 0:
                time.sleep(sleep_time)
