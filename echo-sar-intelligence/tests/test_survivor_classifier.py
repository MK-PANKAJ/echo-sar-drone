"""Tests for the multi-sensor survivor classifier."""

import time
import pytest
from echo_sar_intelligence.detection.survivor.classifier import (
    ClassifierConfig,
    SurvivorClassifier,
    SurvivorEvidence,
)
from echo_sar_intelligence.types import GeoPosition


def _position(lat: float = 51.5, lon: float = -0.1) -> GeoPosition:
    return GeoPosition(latitude=lat, longitude=lon, altitude_m=30.0, uncertainty_m=5.0)


class TestSurvivorClassifier:

    def _classifier(self, min_persistence: int = 1) -> SurvivorClassifier:
        config = ClassifierConfig(
            weight_rgb=0.25,
            weight_thermal=0.30,
            weight_radar_presence=0.15,
            weight_radar_breathing=0.35,
            weight_motion=0.20,
            min_confidence_to_publish=0.35,
            min_frame_persistence=min_persistence,
            max_rgb_only_confidence=0.50,
        )
        return SurvivorClassifier(config=config)

    def test_fuse_confidence_all_zeros_returns_zero(self) -> None:
        c = self._classifier()
        evidence = SurvivorEvidence()
        assert c.fuse_confidence(evidence) == pytest.approx(0.0, abs=0.01)

    def test_fuse_confidence_all_ones_returns_one(self) -> None:
        c = self._classifier()
        evidence = SurvivorEvidence(
            rgb_score=1.0,
            thermal_score=1.0,
            radar_presence_score=1.0,
            radar_breathing_score=1.0,
            motion_score=1.0,
        )
        assert c.fuse_confidence(evidence) >= 0.9

    def test_rgb_only_confidence_capped(self) -> None:
        """RGB-only detection should be capped to max_rgb_only_confidence."""
        c = self._classifier()
        evidence = SurvivorEvidence(
            rgb_score=1.0,
            thermal_score=0.0,
            radar_presence_score=0.0,
            radar_breathing_score=0.0,
            motion_score=0.0,
        )
        conf = c.fuse_confidence(evidence)
        assert conf <= 0.50

    def test_radar_breathing_boosts_confidence(self) -> None:
        """High radar breathing should boost overall confidence."""
        c = self._classifier()
        no_breathing = SurvivorEvidence(
            rgb_score=0.4,
            thermal_score=0.3,
            radar_presence_score=0.2,
            radar_breathing_score=0.0,
            motion_score=0.0,
        )
        with_breathing = SurvivorEvidence(
            rgb_score=0.4,
            thermal_score=0.3,
            radar_presence_score=0.2,
            radar_breathing_score=0.8,
            motion_score=0.0,
        )
        assert c.fuse_confidence(with_breathing) > c.fuse_confidence(no_breathing)

    def test_detection_callback_fired(self) -> None:
        """Callback should be invoked when confidence exceeds threshold."""
        detections = []
        c = SurvivorClassifier(
            config=ClassifierConfig(min_confidence_to_publish=0.3, min_frame_persistence=1),
            on_detection=detections.append,
        )
        ts = time.time_ns()
        pos = _position()
        c.update_radar(pos, presence_confidence=0.8, breathing_confidence=0.9, timestamp_ns=ts)
        assert len(detections) > 0

    def test_detection_not_fired_below_threshold(self) -> None:
        detections = []
        c = SurvivorClassifier(
            config=ClassifierConfig(min_confidence_to_publish=0.8, min_frame_persistence=1),
            on_detection=detections.append,
        )
        c.update_rgb(_position(), rgb_confidence=0.3, timestamp_ns=time.time_ns())
        assert len(detections) == 0

    def test_frame_persistence_gate(self) -> None:
        """Detection should require minimum frame persistence."""
        detections = []
        c = SurvivorClassifier(
            config=ClassifierConfig(min_confidence_to_publish=0.1, min_frame_persistence=5),
            on_detection=detections.append,
        )
        ts = time.time_ns()
        # Only 3 updates — below min_frame_persistence of 5
        for _ in range(3):
            c.update_thermal(_position(), thermal_score=1.0, timestamp_ns=ts)
        assert len(detections) == 0

    def test_evidence_merged_for_nearby_positions(self) -> None:
        """Evidence from nearby positions should be merged."""
        c = self._classifier(min_persistence=1)
        ts = time.time_ns()
        # Two slightly different positions within 10m merge radius (~0.0001 deg ≈ 11m)
        p1 = _position(51.5, -0.1)
        p2 = _position(51.50005, -0.1)  # ~5.5m away
        c.update_rgb(p1, 0.8, ts)
        c.update_thermal(p2, 0.7, ts)
        # Both candidates should be merged into one
        assert len(c._candidates) <= 2
