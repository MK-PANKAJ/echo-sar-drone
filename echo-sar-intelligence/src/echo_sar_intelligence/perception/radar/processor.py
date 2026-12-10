"""
ECHO-SAR Intelligence — C4001 Radar Processor (Slave Pi)
==========================================================
Processes output from the C4001 millimetre-wave radar module.

The C4001 (or equivalent 24GHz/77GHz FMCW radar) detects moving objects
and produces range-doppler data useful for:
    - Through-foliage survivor detection (radar penetrates leaves/debris)
    - Respiration detection (micro-motion at ~0.2-0.5Hz)
    - Moving hazard detection (approaching obstacles)
    - GPS-denied velocity estimation (Doppler ground speed)

Output:
    - RadarTarget objects with range, velocity, and detection confidence
    - RadarBreathingEvent when micro-motion consistent with respiration detected
    - Velocity estimate for GPS-denied navigation support

Radar penetrates:
    ✅ Foliage, light debris, fabric, wood
    ❌ Metal, concrete, thick earth

C4001 interface:
    UART (default) or SPI at configured baud rate.
    Frame format: proprietary binary — see C4001 SDK documentation.
    This driver uses a simplified ASCII output mode where available.
"""

from __future__ import annotations

import logging
import threading
import time
from dataclasses import dataclass
from enum import Enum, auto
from typing import Callable, Optional

logger = logging.getLogger(__name__)


class RadarMode(Enum):
    PRESENCE_DETECTION = auto()    # Detects static + moving targets
    MOTION_DETECTION = auto()      # Detects moving targets only
    RESPIRATION = auto()           # Fine micro-motion (breathing) detection
    VELOCITY = auto()              # Doppler velocity measurement


@dataclass
class RadarConfig:
    """C4001 radar driver configuration."""

    device: str = "/dev/ttyUSB1"
    baud: int = 256000
    mode: RadarMode = RadarMode.PRESENCE_DETECTION
    max_range_m: float = 6.0
    min_confidence: float = 0.3
    breathing_frequency_min_hz: float = 0.15   # Min human respiration rate
    breathing_frequency_max_hz: float = 0.50   # Max human respiration rate


@dataclass
class RadarTarget:
    """A detected radar target."""

    timestamp_ns: int
    range_m: float
    velocity_ms: float          # Positive = moving away, negative = approaching
    angle_deg: float            # Horizontal angle from boresight (if sensor supports)
    confidence: float           # [0.0, 1.0]
    is_stationary: bool         # True if below Doppler velocity threshold
    signal_strength_db: float


@dataclass
class RadarBreathingEvent:
    """Detected respiration signature — strong survivor indicator."""

    timestamp_ns: int
    range_m: float
    breathing_rate_hz: float    # Estimated respiration frequency
    confidence: float           # [0.0, 1.0]
    duration_s: float           # How long the signature has been observed


class C4001RadarProcessor:
    """
    Driver and processor for the C4001 millimetre-wave radar.

    Reads radar frames from UART, parses target data, and detects
    respiration signatures via micro-Doppler analysis.

    Args:
        config: Radar configuration.
        on_target: Callback invoked for each detected radar target.
        on_breathing: Callback invoked when respiration is detected.
    """

    _RESPIRATION_BUFFER_S = 10.0  # Duration to analyse for breathing signature

    def __init__(
        self,
        config: Optional[RadarConfig] = None,
        on_target: Optional[Callable[[RadarTarget], None]] = None,
        on_breathing: Optional[Callable[[RadarBreathingEvent], None]] = None,
    ) -> None:
        self._config = config or RadarConfig()
        self._on_target = on_target
        self._on_breathing = on_breathing
        self._serial = None
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._velocity_history: list[tuple[float, float]] = []  # (timestamp, velocity)
        self._latest_targets: list[RadarTarget] = []
        self._lock = threading.Lock()

    @property
    def latest_targets(self) -> list[RadarTarget]:
        with self._lock:
            return list(self._latest_targets)

    def start(self) -> bool:
        """Open UART connection and start the read thread."""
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
                name="c4001-radar",
            )
            self._thread.start()
            logger.info("C4001 radar started on %s @ %d baud.", self._config.device, self._config.baud)
            return True
        except ImportError:
            logger.error("pyserial not installed — radar unavailable.")
            return False
        except Exception as exc:
            logger.error("Failed to open radar on %s: %s", self._config.device, exc)
            return False

    def stop(self) -> None:
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        if self._serial and self._serial.is_open:
            self._serial.close()
        logger.info("C4001 radar stopped.")

    def _read_loop(self) -> None:
        """Background thread: reads and parses radar frames."""
        buf = b""
        while self._running:
            if not self._serial:
                break
            try:
                chunk = self._serial.read(64)
                if chunk:
                    buf += chunk
                    lines = buf.split(b"\n")
                    buf = lines[-1]  # Keep incomplete last line
                    for line in lines[:-1]:
                        self._parse_line(line.strip())
            except Exception as exc:
                logger.debug("Radar read error: %s", exc)
                time.sleep(0.01)

    def _parse_line(self, line: bytes) -> None:
        """
        Parse a single radar ASCII output line.

        Expected format (simplified C4001 ASCII mode):
            TARGET,<range_m>,<velocity_ms>,<angle_deg>,<strength_db>

        Example:
            TARGET,2.34,-0.12,5.0,-42.3
        """
        if not line.startswith(b"TARGET"):
            return

        parts = line.decode("ascii", errors="ignore").split(",")
        if len(parts) < 5:
            return

        try:
            range_m = float(parts[1])
            velocity_ms = float(parts[2])
            angle_deg = float(parts[3])
            strength_db = float(parts[4])
        except ValueError:
            return

        cfg = self._config
        if range_m > cfg.max_range_m or range_m <= 0:
            return

        # Normalize confidence from signal strength
        # Typical: -80dB (noise floor) to -20dB (strong target)
        conf = min(1.0, max(0.0, (strength_db + 80) / 60.0))
        if conf < cfg.min_confidence:
            return

        target = RadarTarget(
            timestamp_ns=time.time_ns(),
            range_m=range_m,
            velocity_ms=velocity_ms,
            angle_deg=angle_deg,
            confidence=conf,
            is_stationary=abs(velocity_ms) < 0.05,
            signal_strength_db=strength_db,
        )

        with self._lock:
            self._latest_targets = [target]
            # Add to velocity history for breathing analysis
            self._velocity_history.append((time.monotonic(), velocity_ms))
            # Trim old entries
            cutoff = time.monotonic() - self._RESPIRATION_BUFFER_S
            self._velocity_history = [(t, v) for t, v in self._velocity_history if t >= cutoff]

        if self._on_target:
            try:
                self._on_target(target)
            except Exception:  # noqa: BLE001
                pass

        # Analyse for respiration signature
        self._analyse_respiration(target)

    def _analyse_respiration(self, target: RadarTarget) -> None:
        """
        Perform micro-Doppler FFT to detect respiration frequency.

        If a frequency peak in the breathing band [0.15–0.5Hz] is found
        with sufficient power, fire on_breathing callback.
        """
        try:
            import numpy as np

            with self._lock:
                history = list(self._velocity_history)

            if len(history) < 20:
                return

            times = np.array([t for t, _ in history])
            velocities = np.array([v for _, v in history])

            # Compute FFT on velocity signal
            dt = float(np.mean(np.diff(times)))
            if dt <= 0:
                return
            fft_vals = np.abs(np.fft.rfft(velocities - np.mean(velocities)))
            freqs = np.fft.rfftfreq(len(velocities), d=dt)

            cfg = self._config
            band = (freqs >= cfg.breathing_frequency_min_hz) & (freqs <= cfg.breathing_frequency_max_hz)
            if not np.any(band):
                return

            band_power = fft_vals[band]
            total_power = np.sum(fft_vals) + 1e-9
            breathing_ratio = float(np.sum(band_power) / total_power)

            if breathing_ratio > 0.35:  # At least 35% of power in breathing band
                peak_freq_idx = int(np.argmax(band_power))
                breathing_freq = float(freqs[band][peak_freq_idx])
                confidence = min(1.0, breathing_ratio * 2.0)

                event = RadarBreathingEvent(
                    timestamp_ns=time.time_ns(),
                    range_m=target.range_m,
                    breathing_rate_hz=breathing_freq,
                    confidence=confidence,
                    duration_s=float(times[-1] - times[0]),
                )
                logger.info(
                    "Respiration detected at %.1fm: %.2fHz, confidence=%.2f",
                    event.range_m, event.breathing_rate_hz, event.confidence,
                )
                if self._on_breathing:
                    try:
                        self._on_breathing(event)
                    except Exception:  # noqa: BLE001
                        pass

        except Exception as exc:
            logger.debug("Respiration analysis error: %s", exc)
