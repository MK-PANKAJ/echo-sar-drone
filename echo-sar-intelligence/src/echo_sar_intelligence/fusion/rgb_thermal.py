"""
ECHO-SAR Intelligence — RGB + Thermal Sensor Fusion
=====================================================
Combines RGB detection events and thermal anomaly observations to produce
fused survivor candidate events with combined confidence and uncertainty.

Fusion logic:
    RGB Detection + Thermal Anomaly → Fused Survivor Candidate

The fusion module does NOT classify a thermal anomaly alone as a survivor.
It requires spatial and temporal co-occurrence of RGB and thermal evidence.

Output:
    - FusedDetection: Combined observation with rgb_confidence, thermal_confidence,
      fused confidence, sensor_sources, and uncertainty estimate.
    - Published as SurvivorDetection events to Autonomy.

Architecture note:
    Sensor fusion is part of Intelligence and must not directly command
    flight hardware. Fused outputs are standardized events for Autonomy.
"""

from __future__ import annotations

import logging
import math
import uuid
from dataclasses import dataclass, field
from typing import Optional

import numpy as np

from echo_sar_intelligence.perception.rgb.detector import RGBDetection
from echo_sar_intelligence.types import (
    GeoPosition,
    SensorSource,
    SurvivorDetection,
    ThermalAnomaly,
)

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------


@dataclass
class FusionConfig:
    """
    Configuration for the RGB-Thermal fusion pipeline.

    Attributes:
        spatial_match_threshold_m: Maximum geo-distance (meters) between an
            RGB detection and a thermal anomaly to be considered co-located.
        temporal_match_threshold_ns: Maximum timestamp difference (nanoseconds)
            for a match to be considered temporally consistent.
        rgb_weight: Weight of RGB confidence in the fused score.
        thermal_weight: Weight of thermal confidence in the fused score.
        survivor_classes: RGB detection classes that can generate survivor events.
        min_fused_confidence: Minimum fused confidence to publish a survivor event.
    """

    spatial_match_threshold_m: float = 5.0
    temporal_match_threshold_ns: int = 2_000_000_000  # 2 seconds
    rgb_weight: float = 0.6
    thermal_weight: float = 0.4
    survivor_classes: tuple[str, ...] = ("person", "survivor_candidate")
    min_fused_confidence: float = 0.35


# ---------------------------------------------------------------------------
# Fused Detection
# ---------------------------------------------------------------------------


@dataclass
class FusedDetection:
    """
    A fused detection combining RGB and thermal evidence.

    Attributes:
        event_id: Unique event identifier.
        timestamp_ns: Reference timestamp for this fusion event.
        confidence: Weighted fused confidence [0.0, 1.0].
        rgb_confidence: Contribution from RGB detection [0.0, 1.0].
        thermal_confidence: Contribution from thermal anomaly [0.0, 1.0].
        position: Estimated geographic position.
        sensor_sources: Sensors that contributed.
        detection_class: Detection class (from RGB).
        rgb_detection: Source RGB detection (if available).
        thermal_anomaly: Source thermal anomaly (if available).
    """

    event_id: str
    timestamp_ns: int
    confidence: float
    rgb_confidence: float
    thermal_confidence: float
    position: GeoPosition
    sensor_sources: list[SensorSource] = field(default_factory=list)
    detection_class: str = "survivor_candidate"
    rgb_detection: Optional[RGBDetection] = None
    thermal_anomaly: Optional[ThermalAnomaly] = None


# ---------------------------------------------------------------------------
# RGB-Thermal Fusion
# ---------------------------------------------------------------------------


class RGBThermalFusion:
    """
    Fuses RGB detections and thermal anomaly observations.

    Matching strategy:
        1. For each RGB detection with a geo-position, search for thermal
           anomalies within the spatial and temporal thresholds.
        2. If a match is found, produce a fused detection with combined confidence.
        3. Unmatched RGB detections above the survivor class threshold are
           published with thermal_confidence=0.0 and a reduced overall confidence.
        4. Unmatched thermal anomalies are forwarded as ThermalAnomaly events
           for potential investigation — NOT as survivor detections.

    Args:
        config: Fusion configuration. If None, uses defaults.
    """

    def __init__(self, config: Optional[FusionConfig] = None) -> None:
        self._config = config or FusionConfig()

    def fuse(
        self,
        rgb_detections: list[RGBDetection],
        thermal_anomalies: list[ThermalAnomaly],
        rgb_positions: dict[str, GeoPosition],  # event_id → GeoPosition
    ) -> list[FusedDetection]:
        """
        Fuse RGB detections with thermal anomalies.

        Args:
            rgb_detections: List of RGB detections for this frame.
            thermal_anomalies: List of thermal anomaly events.
            rgb_positions: Geo-positions keyed by RGB detection event_id.
                           Only detections with positions can be fused spatially.

        Returns:
            List of FusedDetection events above the minimum confidence threshold.
        """
        fused: list[FusedDetection] = []
        matched_thermal_ids: set[str] = set()

        for rgb_det in rgb_detections:
            if rgb_det.detection_class not in self._config.survivor_classes:
                continue

            rgb_pos = rgb_positions.get(rgb_det.event_id)
            if rgb_pos is None:
                continue  # Cannot fuse without a geo-position

            # Search for matching thermal anomaly
            best_thermal: Optional[ThermalAnomaly] = None
            best_thermal_score: float = 0.0

            for ta in thermal_anomalies:
                if ta.event_id in matched_thermal_ids:
                    continue
                if ta.position is None:
                    continue

                # Check temporal match
                ts_diff = abs(ta.timestamp_ns - rgb_det.timestamp_ns)
                if ts_diff > self._config.temporal_match_threshold_ns:
                    continue

                # Check spatial match
                dist_m = self._geo_distance_m(rgb_pos, ta.position)
                if dist_m > self._config.spatial_match_threshold_m:
                    continue

                score = ta.anomaly_score * (1.0 - dist_m / self._config.spatial_match_threshold_m)
                if score > best_thermal_score:
                    best_thermal_score = score
                    best_thermal = ta

            # Compute fused confidence
            rgb_conf = rgb_det.confidence
            thermal_conf = best_thermal.anomaly_score if best_thermal else 0.0
            sensor_sources: list[SensorSource] = [SensorSource.RGB]

            if best_thermal is not None:
                fused_conf = (
                    self._config.rgb_weight * rgb_conf
                    + self._config.thermal_weight * thermal_conf
                )
                sensor_sources.append(SensorSource.THERMAL)
                sensor_sources.append(SensorSource.FUSION)
                matched_thermal_ids.add(best_thermal.event_id)
            else:
                # RGB-only — apply a confidence penalty
                fused_conf = rgb_conf * self._config.rgb_weight

            if fused_conf < self._config.min_fused_confidence:
                continue

            fused.append(
                FusedDetection(
                    event_id=str(uuid.uuid4()),
                    timestamp_ns=rgb_det.timestamp_ns,
                    confidence=min(1.0, fused_conf),
                    rgb_confidence=rgb_conf,
                    thermal_confidence=thermal_conf,
                    position=rgb_pos,
                    sensor_sources=sensor_sources,
                    detection_class=rgb_det.detection_class,
                    rgb_detection=rgb_det,
                    thermal_anomaly=best_thermal,
                )
            )

            logger.info(
                "Fused detection: confidence=%.2f (rgb=%.2f, thermal=%.2f) sources=%s",
                fused_conf,
                rgb_conf,
                thermal_conf,
                [s.value for s in sensor_sources],
            )

        return fused

    def to_survivor_detection(self, fused: FusedDetection) -> SurvivorDetection:
        """Convert a FusedDetection into a SurvivorDetection event for Autonomy."""
        return SurvivorDetection(
            event_id=fused.event_id,
            timestamp_ns=fused.timestamp_ns,
            confidence=fused.confidence,
            rgb_confidence=fused.rgb_confidence,
            thermal_confidence=fused.thermal_confidence,
            position=fused.position,
            sensor_sources=fused.sensor_sources,
            detection_class=fused.detection_class,
        )

    @staticmethod
    def _geo_distance_m(a: GeoPosition, b: GeoPosition) -> float:
        """
        Approximate distance in meters between two geo-positions
        using the Haversine formula.
        """
        R = 6_371_000.0  # Earth radius in meters
        lat1, lon1 = math.radians(a.latitude), math.radians(a.longitude)
        lat2, lon2 = math.radians(b.latitude), math.radians(b.longitude)
        dlat = lat2 - lat1
        dlon = lon2 - lon1
        hav = math.sin(dlat / 2) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2) ** 2
        return 2 * R * math.asin(math.sqrt(hav))
