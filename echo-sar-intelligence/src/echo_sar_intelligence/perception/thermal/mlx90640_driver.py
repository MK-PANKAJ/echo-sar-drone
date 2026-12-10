"""
ECHO-SAR Intelligence — MLX90640 Thermal Camera Driver (Slave Pi)
==================================================================
Hardware driver for the Melexis MLX90640 32×24 thermal sensor.

The MLX90640 provides a 32×24 pixel array of temperature readings
(in degrees Celsius) at up to 16Hz via I2C.

Usage on the Slave Pi:
    - Connected to I2C bus 1 (SDA=GPIO2, SCL=GPIO3)
    - Default I2C address: 0x33
    - Refresh rate configured to 4Hz or 8Hz for reliable reads

Output:
    Streams ThermalFrame objects containing:
    - timestamps_celsius: 32×24 float array of temperatures
    - timestamp_ns: monotonic timestamp
    - frame_id: incrementing frame counter

IMPORTANT:
    The MLX90640 requires factory calibration data stored in EEPROM.
    The driver reads this calibration on startup and uses it to compute
    temperature values. Without calibration, readings are invalid.
    The mlx90640 library (adafruit-circuitpython-mlx90640) handles
    calibration automatically.

Power requirement:
    3.3V, ~80mA peak during I2C communication.
    Ensure the I2C pull-up resistors are appropriate for Pi 4 (1.8kΩ).
"""

from __future__ import annotations

import logging
import threading
import time
from dataclasses import dataclass
from typing import Callable, Optional

import numpy as np

from echo_sar_intelligence.perception.sync import ThermalFrame

logger = logging.getLogger(__name__)

# MLX90640 output dimensions (fixed by hardware)
MLX_ROWS = 24
MLX_COLS = 32
MLX_PIXELS = MLX_ROWS * MLX_COLS


@dataclass
class MLX90640Config:
    """
    MLX90640 driver configuration.

    Attributes:
        i2c_bus: I2C bus number (usually 1 on Raspberry Pi).
        i2c_address: I2C address (default 0x33).
        refresh_rate_hz: Sensor refresh rate. Valid values: 0.5, 1, 2, 4, 8, 16, 32, 64.
            Higher rates increase noise; 4Hz recommended for outdoor SAR.
        min_valid_temp_celsius: Minimum plausible temperature reading.
        max_valid_temp_celsius: Maximum plausible temperature reading.
    """

    i2c_bus: int = 1
    i2c_address: int = 0x33
    refresh_rate_hz: float = 4.0
    min_valid_temp_celsius: float = -40.0
    max_valid_temp_celsius: float = 150.0


# Refresh rate enum values for adafruit library
_REFRESH_RATE_MAP = {
    0.5: 0, 1: 1, 2: 2, 4: 3, 8: 4, 16: 5, 32: 6, 64: 7,
}


class MLX90640Driver:
    """
    Driver for the MLX90640 32×24 thermal camera (I2C).

    Reads frames in a background thread at the configured refresh rate
    and delivers ThermalFrame objects via a callback.

    Args:
        config: Driver configuration. If None, uses defaults.
        on_frame: Callback invoked with each new ThermalFrame.
    """

    def __init__(
        self,
        config: Optional[MLX90640Config] = None,
        on_frame: Optional[Callable[[ThermalFrame], None]] = None,
    ) -> None:
        self._config = config or MLX90640Config()
        self._on_frame = on_frame
        self._sensor = None
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._frame_id = 0
        self._latest: Optional[ThermalFrame] = None
        self._lock = threading.Lock()

    @property
    def latest(self) -> Optional[ThermalFrame]:
        """Thread-safe access to the most recent ThermalFrame."""
        with self._lock:
            return self._latest

    def start(self) -> bool:
        """
        Initialize the MLX90640 via I2C and start the read thread.

        Returns:
            True if the sensor was found and initialized, False otherwise.
        """
        try:
            import board  # type: ignore[import]
            import busio  # type: ignore[import]
            import adafruit_mlx90640  # type: ignore[import]

            i2c = busio.I2C(board.SCL, board.SDA, frequency=400_000)
            self._sensor = adafruit_mlx90640.MLX90640(i2c)

            rate_enum = _REFRESH_RATE_MAP.get(self._config.refresh_rate_hz, 3)
            self._sensor.refresh_rate = adafruit_mlx90640.RefreshRate(rate_enum)

            self._running = True
            self._thread = threading.Thread(
                target=self._read_loop,
                daemon=True,
                name="mlx90640-read",
            )
            self._thread.start()
            logger.info(
                "MLX90640 started on I2C bus %d @ 0x%02X, %.1fHz.",
                self._config.i2c_bus,
                self._config.i2c_address,
                self._config.refresh_rate_hz,
            )
            return True

        except ImportError:
            logger.error(
                "adafruit-circuitpython-mlx90640 not installed. "
                "Install with: pip install adafruit-circuitpython-mlx90640"
            )
            return False
        except Exception as exc:
            logger.error("Failed to initialize MLX90640: %s", exc)
            return False

    def stop(self) -> None:
        """Stop the read thread."""
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=3.0)
        logger.info("MLX90640 stopped.")

    def _read_loop(self) -> None:
        """Background thread: reads frames from MLX90640."""
        frame_buffer = [0.0] * MLX_PIXELS
        interval_s = 1.0 / max(self._config.refresh_rate_hz, 0.5)

        while self._running:
            t0 = time.monotonic()

            if self._sensor is not None:
                try:
                    self._sensor.getFrame(frame_buffer)
                    temps = np.array(frame_buffer, dtype=np.float32).reshape(MLX_ROWS, MLX_COLS)

                    # Validate reading — clip extreme outliers
                    cfg = self._config
                    temps = np.clip(temps, cfg.min_valid_temp_celsius, cfg.max_valid_temp_celsius)

                    # Detect all-zero or all-same frame (sensor fault)
                    if np.all(temps == temps[0, 0]):
                        logger.warning("MLX90640: All-uniform frame — possible sensor fault.")
                    else:
                        self._frame_id += 1
                        thermal_frame = ThermalFrame(
                            timestamp_ns=time.time_ns(),
                            temperatures_celsius=temps,
                            frame_id=self._frame_id,
                        )
                        with self._lock:
                            self._latest = thermal_frame
                        if self._on_frame:
                            try:
                                self._on_frame(thermal_frame)
                            except Exception as exc:  # noqa: BLE001
                                logger.warning("on_frame callback error: %s", exc)

                except Exception as exc:
                    logger.warning("MLX90640 read error: %s", exc)

            elapsed = time.monotonic() - t0
            sleep_time = max(0.0, interval_s - elapsed)
            if sleep_time > 0:
                time.sleep(sleep_time)
