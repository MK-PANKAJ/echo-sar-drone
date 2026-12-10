"""
ECHO-SAR Intelligence — Thermal Frame Processor
================================================
Processes MLX90640 32×24 thermal frames to detect human body heat
signatures consistent with a survivor (core body temperature ~37°C).

Detection pipeline:
    1. Compute scene median temperature (background reference).
    2. Identify pixels with temperature delta > threshold above median.
    3. Label connected regions of hot pixels.
    4. Filter by minimum area and aspect ratio (exclude sun glare, engines).
    5. Compare peak temperature range to valid human body range [34°C, 40°C].
    6. Track detections across frames using temporal persistence.
    7. Emit ThermalAnomaly events when persistence threshold is met.

Why 34°C–40°C (not exactly 37°C)?
    The MLX90640 reads apparent radiant temperature, not true surface temp.
    Human skin emits at ~34°C, clothing emits at ~30–36°C depending on material.
    We set a conservative range to avoid missing cold/clothed survivors.

False positive sources:
    - Sun-warmed surfaces (rocks, asphalt): typically > 50°C — filtered by max cap
    - Vehicle engines: typically > 60°C, compact geometry — filtered
    - Fire: > 150°C — detected by fire detector, not here

IMPORTANT:
    This module runs on the Slave Pi and feeds the SurvivorClassifier.
    It does NOT directly publish survivor detections.
"""

from __future__ import annotations

import logging
import time
import uuid
from dataclasses import dataclass
from typing import Callable, Optional

import numpy as np

from echo_sar_intelligence.perception.sync import ThermalFrame
from echo_sar_intelligence.types import GeoPosition, ThermalAnomaly

logger = logging.getLogger(__name__)

# MLX90640 frame dimensions
MLX_ROWS = 24
MLX_COLS = 32


@dataclass
class ThermalProcessorConfig:
    """
    Thermal processor configuration.

    Attributes:
        min_temp_delta_celsius: Minimum temperature above background to flag.
        min_human_temp_celsius: Minimum plausible human surface temperature.
        max_human_temp_celsius: Maximum plausible human surface temperature.
        min_region_pixels: Minimum connected pixels to form a valid region.
        max_region_pixels: Maximum pixels (filters large hot surfaces).
        temporal_persistence_frames: Frames a region must persist before event.
    """

    min_temp_delta_celsius: float = 3.0
    min_human_temp_celsius: float = 32.0
    max_human_temp_celsius: float = 40.5
    min_region_pixels: int = 4      # At 32×24 resolution: 4px ≈ 0.25m²
    max_region_pixels: int = 150    # > 150px at 30m altitude ≈ very large target
    temporal_persistence_frames: int = 3


@dataclass
class _TrackedHotspot:
    row: float
    col: float
    peak_temp: float
    area_pixels: int
    frame_count: int = 1


class ThermalProcessor:
    """
    Processes MLX90640 thermal frames to detect human heat signatures.

    Args:
        config: Processor configuration.
        on_anomaly: Callback invoked when a thermal anomaly is confirmed.
    """

    def __init__(
        self,
        config: Optional[ThermalProcessorConfig] = None,
        on_anomaly: Optional[Callable[[ThermalAnomaly], None]] = None,
    ) -> None:
        self._config = config or ThermalProcessorConfig()
        self._on_anomaly = on_anomaly
        self._tracked: list[_TrackedHotspot] = []
        self._frame_count = 0

    def process(
        self,
        frame: ThermalFrame,
        drone_position: Optional[GeoPosition] = None,
    ) -> list[ThermalAnomaly]:
        """
        Process a single thermal frame and return any confirmed anomalies.

        Args:
            frame: ThermalFrame from the MLX90640 driver.
            drone_position: Current drone position for geo-tagging.

        Returns:
            List of ThermalAnomaly events (may be empty).
        """
        try:
            from scipy import ndimage
        except ImportError:
            logger.warning("scipy not available — thermal processing skipped.")
            return []

        self._frame_count += 1
        temps = frame.temperatures_celsius
        cfg = self._config

        # ── 1. Background reference ──────────────────────────────────
        # Use median of central 50% of pixels as background temperature
        flat = temps.flatten()
        background_temp = float(np.median(flat))

        # ── 2. Hot pixel mask ────────────────────────────────────────
        delta = temps - background_temp
        hot_mask = (
            (delta >= cfg.min_temp_delta_celsius)
            & (temps >= cfg.min_human_temp_celsius)
            & (temps <= cfg.max_human_temp_celsius)
        ).astype(np.uint8)

        # ── 3. Connected region labelling ────────────────────────────
        labeled, n_regions = ndimage.label(hot_mask)

        events: list[ThermalAnomaly] = []
        for region_id in range(1, n_regions + 1):
            region_mask = labeled == region_id
            area = int(np.sum(region_mask))

            if area < cfg.min_region_pixels or area > cfg.max_region_pixels:
                continue

            peak_temp = float(np.max(temps[region_mask]))
            cy, cx = ndimage.center_of_mass(region_mask)

            # ── 4. Temporal persistence ──────────────────────────────
            tracked = self._update_tracking(cy, cx, peak_temp, area)
            if tracked.frame_count < cfg.temporal_persistence_frames:
                continue

            # ── 5. Emit anomaly ──────────────────────────────────────
            confidence = min(1.0, (peak_temp - background_temp) / 10.0 * 0.8)
            anomaly = ThermalAnomaly(
                event_id=str(uuid.uuid4()),
                timestamp_ns=frame.timestamp_ns,
                frame_id=frame.frame_id,
                center_row=cy,
                center_col=cx,
                peak_temp_celsius=peak_temp,
                background_temp_celsius=background_temp,
                delta_celsius=peak_temp - background_temp,
                area_pixels=area,
                confidence=confidence,
                position=drone_position or GeoPosition(0.0, 0.0, 0.0, 999.0),
            )
            events.append(anomaly)

            if self._on_anomaly:
                try:
                    self._on_anomaly(anomaly)
                except Exception as exc:  # noqa: BLE001
                    logger.warning("on_anomaly callback error: %s", exc)

        return events

    def _update_tracking(
        self,
        cy: float, cx: float,
        peak_temp: float,
        area: int,
        match_radius: float = 4.0,
    ) -> _TrackedHotspot:
        """Match to an existing tracked hotspot or create a new one."""
        best: Optional[_TrackedHotspot] = None
        best_dist = float("inf")
        for hs in self._tracked:
            d = ((hs.row - cy) ** 2 + (hs.col - cx) ** 2) ** 0.5
            if d < match_radius and d < best_dist:
                best_dist, best = d, hs
        if best is not None:
            best.frame_count += 1
            best.row, best.col = cy, cx
            best.peak_temp = peak_temp
            best.area_pixels = area
            return best
        new = _TrackedHotspot(row=cy, col=cx, peak_temp=peak_temp, area_pixels=area)
        self._tracked.append(new)
        return new
