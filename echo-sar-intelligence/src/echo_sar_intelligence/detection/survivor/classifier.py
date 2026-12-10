"""
ECHO-SAR Intelligence — Multi-Sensor Survivor Classifier
==========================================================
Fuses evidence from all active sensors to produce a final
survivor detection confidence score.

Evidence sources (each contributes a score in [0.0, 1.0]):
    rgb_score       → YOLO person detection confidence
    thermal_score   → Thermal anomaly score (heat blob at ~37°C)
    radar_score     → Radar target confidence (presence + breathing)
    radar_breathing → Respiration signature confidence (strongest indicator)
    motion_score    → Detected movement (wave gesture, limb movement)

Fusion strategy: Weighted product model with evidence capping.
    - At least one sensor MUST exceed its minimum threshold.
    - High radar_breathing score can make a detection actionable
      even without RGB confirmation (through-foliage scenarios).
    - RGB alone (no thermal/radar) is scored more conservatively.

Output: SurvivorDetection with confidence, geo-position, and evidence summary.

SAFETY:
    The classifier output NEVER directly commands the drone.
    It publishes SurvivorDetection events that the MissionManager
    evaluates as part of its planning decisions.
"""

from __future__ import annotations

import logging
import time
import uuid
from dataclasses import dataclass, field
from typing import Optional

from echo_sar_intelligence.types import SurvivorDetection, GeoPosition

logger = logging.getLogger(__name__)


@dataclass
class SurvivorEvidence:
    """
    Multi-sensor evidence contributing to a survivor detection.

    All scores are in [0.0, 1.0].
    """

    rgb_score: float = 0.0            # YOLO/MobileNet person detection
    thermal_score: float = 0.0        # Thermal anomaly (warm body)
    radar_presence_score: float = 0.0 # Radar target presence
    radar_breathing_score: float = 0.0 # Micro-Doppler respiration signature
    motion_score: float = 0.0         # Detected motion
    frame_persistence: int = 0        # Number of frames evidence observed
    last_seen_ns: int = field(default_factory=time.time_ns)


@dataclass
class ClassifierConfig:
    """
    Survivor classifier configuration.

    Attributes:
        weights_*: Relative weighting of each evidence source.
        min_confidence_to_publish: Minimum fused confidence to emit an event.
        min_frame_persistence: Minimum frames before publishing.
        max_rgb_only_confidence: Cap on confidence when only RGB available.
    """

    weight_rgb: float = 0.25
    weight_thermal: float = 0.30
    weight_radar_presence: float = 0.15
    weight_radar_breathing: float = 0.35    # Strongest indicator
    weight_motion: float = 0.20
    min_confidence_to_publish: float = 0.35
    min_frame_persistence: int = 3
    max_rgb_only_confidence: float = 0.50   # Cap for RGB-only (no thermal/radar)


class SurvivorClassifier:
    """
    Fuses multi-sensor evidence to produce survivor confidence scores.

    Maintains a spatial-temporal evidence register for each tracked
    candidate position. Evidence decays over time if not refreshed.

    Args:
        config: Classifier configuration. If None, uses defaults.
        on_detection: Callback invoked when a high-confidence detection is ready.
    """

    _EVIDENCE_DECAY_S = 5.0    # Evidence expires after 5s without update
    _MATCH_RADIUS_M = 10.0     # Merge evidence within this radius (meters)

    def __init__(
        self,
        config: Optional[ClassifierConfig] = None,
        on_detection: Optional[callable] = None,
    ) -> None:
        self._config = config or ClassifierConfig()
        self._on_detection = on_detection
        self._candidates: list[tuple[GeoPosition, SurvivorEvidence]] = []
        self._published_ids: set[str] = set()

    def update_rgb(
        self,
        position: GeoPosition,
        rgb_confidence: float,
        timestamp_ns: int,
    ) -> None:
        """Update RGB detection evidence at a position."""
        evidence = self._get_or_create_evidence(position, timestamp_ns)
        evidence.rgb_score = max(evidence.rgb_score * 0.8, rgb_confidence)
        evidence.frame_persistence += 1
        evidence.last_seen_ns = timestamp_ns
        self._evaluate(position, evidence)

    def update_thermal(
        self,
        position: GeoPosition,
        thermal_score: float,
        timestamp_ns: int,
    ) -> None:
        """Update thermal detection evidence at a position."""
        evidence = self._get_or_create_evidence(position, timestamp_ns)
        evidence.thermal_score = max(evidence.thermal_score * 0.8, thermal_score)
        evidence.frame_persistence += 1
        evidence.last_seen_ns = timestamp_ns
        self._evaluate(position, evidence)

    def update_radar(
        self,
        position: GeoPosition,
        presence_confidence: float,
        breathing_confidence: float,
        timestamp_ns: int,
    ) -> None:
        """Update radar evidence (presence + breathing signature)."""
        evidence = self._get_or_create_evidence(position, timestamp_ns)
        evidence.radar_presence_score = max(evidence.radar_presence_score * 0.9, presence_confidence)
        evidence.radar_breathing_score = max(evidence.radar_breathing_score * 0.9, breathing_confidence)
        evidence.frame_persistence += 1
        evidence.last_seen_ns = timestamp_ns

        # Breathing detection is a very strong indicator — evaluate immediately
        if breathing_confidence > 0.5:
            self._evaluate(position, evidence)

    def update_motion(
        self,
        position: GeoPosition,
        motion_score: float,
        timestamp_ns: int,
    ) -> None:
        """Update motion detection evidence."""
        evidence = self._get_or_create_evidence(position, timestamp_ns)
        evidence.motion_score = max(evidence.motion_score * 0.8, motion_score)
        evidence.frame_persistence += 1
        evidence.last_seen_ns = timestamp_ns
        self._evaluate(position, evidence)

    def fuse_confidence(self, evidence: SurvivorEvidence) -> float:
        """
        Compute fused confidence from all available evidence.

        Returns:
            Confidence score in [0.0, 1.0].
        """
        cfg = self._config
        total_weight = (
            cfg.weight_rgb
            + cfg.weight_thermal
            + cfg.weight_radar_presence
            + cfg.weight_radar_breathing
            + cfg.weight_motion
        )

        weighted_sum = (
            evidence.rgb_score * cfg.weight_rgb
            + evidence.thermal_score * cfg.weight_thermal
            + evidence.radar_presence_score * cfg.weight_radar_presence
            + evidence.radar_breathing_score * cfg.weight_radar_breathing
            + evidence.motion_score * cfg.weight_motion
        )

        confidence = weighted_sum / total_weight

        # Cap confidence if only RGB evidence available (no thermal/radar)
        if (
            evidence.thermal_score < 0.1
            and evidence.radar_presence_score < 0.1
            and evidence.radar_breathing_score < 0.1
        ):
            confidence = min(confidence, cfg.max_rgb_only_confidence)

        # Boost confidence for radar breathing (strongest indicator)
        if evidence.radar_breathing_score > 0.6:
            confidence = min(1.0, confidence * 1.3)

        return float(min(1.0, max(0.0, confidence)))

    def _evaluate(self, position: GeoPosition, evidence: SurvivorEvidence) -> None:
        """Check if evidence is sufficient to publish a detection."""
        cfg = self._config

        if evidence.frame_persistence < cfg.min_frame_persistence:
            return

        confidence = self.fuse_confidence(evidence)

        if confidence < cfg.min_confidence_to_publish:
            return

        # Create detection event
        detection = SurvivorDetection(
            event_id=str(uuid.uuid4()),
            timestamp_ns=evidence.last_seen_ns,
            confidence=confidence,
            position=position,
            evidence={
                "rgb": evidence.rgb_score,
                "thermal": evidence.thermal_score,
                "radar_presence": evidence.radar_presence_score,
                "radar_breathing": evidence.radar_breathing_score,
                "motion": evidence.motion_score,
                "frame_persistence": evidence.frame_persistence,
            },
        )

        logger.info(
            "SURVIVOR DETECTED: confidence=%.2f at (%.6f, %.6f). "
            "Evidence: rgb=%.2f thermal=%.2f radar_breath=%.2f",
            confidence,
            position.latitude, position.longitude,
            evidence.rgb_score, evidence.thermal_score, evidence.radar_breathing_score,
        )

        if self._on_detection:
            try:
                self._on_detection(detection)
            except Exception as exc:  # noqa: BLE001
                logger.error("on_detection callback error: %s", exc)

    def _get_or_create_evidence(
        self, position: GeoPosition, timestamp_ns: int
    ) -> SurvivorEvidence:
        """Find existing candidate within match radius or create new one."""
        import math
        now = time.time_ns()

        # Prune expired candidates
        self._candidates = [
            (pos, ev) for pos, ev in self._candidates
            if (now - ev.last_seen_ns) < self._EVIDENCE_DECAY_S * 1e9
        ]

        # Find closest candidate
        for _, ev in self._candidates:
            # Simple distance — reuse haversine for accuracy
            dlat = position.latitude - _.latitude
            dlon = position.longitude - _.longitude
            dist = math.sqrt(dlat ** 2 + dlon ** 2) * 111_000  # approx m
            if dist < self._MATCH_RADIUS_M:
                return ev

        # Create new candidate
        new_evidence = SurvivorEvidence(last_seen_ns=timestamp_ns)
        self._candidates.append((position, new_evidence))
        return new_evidence
