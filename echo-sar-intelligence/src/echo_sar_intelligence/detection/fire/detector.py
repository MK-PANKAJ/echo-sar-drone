"""
ECHO-SAR Intelligence — Fire & Smoke Detector
==============================================
Detects fire and smoke regions from RGB frames using color-space
heuristics and temporal persistence tracking.

Detection strategy:
    Stage 1 — Fire: HSV color range filter for flame signatures
        (orange-red hues with high saturation and brightness).
    Stage 2 — Smoke: Grayscale + edge analysis for diffuse gray regions
        with low contrast texture (smoke has soft edges, flat tone).

Both fire and smoke must persist across temporal_persistence_frames
frames before a HazardDetection event is published. This prevents
false positives from momentary reflections or sun glare.

IMPORTANT:
    Fire and smoke detections update the rescue cost map hazard layer.
    They do NOT cause immediate RTH unless the flight controller's
    battery/altitude limits are already exceeded.
    A fire hazard increases the cost of nearby waypoints to route around it.
"""

from __future__ import annotations

import logging
import uuid
from dataclasses import dataclass
from typing import Optional

import numpy as np

from echo_sar_intelligence.types import HazardDetection, GeoPosition, HazardType

logger = logging.getLogger(__name__)


@dataclass
class FireDetectorConfig:
    """
    Configuration for fire and smoke detection.

    Attributes:
        min_fire_pixels: Minimum connected pixels to form a fire region.
        min_smoke_pixels: Minimum connected pixels to form a smoke region.
        temporal_persistence_frames: Frames a region must persist before publishing.
        fire_severity_scale: Multiplier for fire area → severity [0,1].
        smoke_severity_scale: Multiplier for smoke area → severity [0,1].
    """

    min_fire_pixels: int = 300
    min_smoke_pixels: int = 1000
    temporal_persistence_frames: int = 4
    fire_severity_scale: float = 2.0
    smoke_severity_scale: float = 1.0


@dataclass
class _TrackedRegion:
    center_u: float
    center_v: float
    area_pixels: int
    frame_count: int = 1
    last_seen_frame: int = 0


class FireSmokeDetector:
    """
    Detects fire and smoke regions from RGB frames.

    Uses HSV color segmentation for fire and grayscale texture
    analysis for smoke, with temporal filtering for both.

    Args:
        config: Detection configuration. If None, uses defaults.
    """

    # Fire: orange-red hues, high saturation, high brightness
    _FIRE_HSV_RANGES = [
        ((0, 150, 150), (20, 255, 255)),    # Red-orange flame
        ((160, 150, 150), (180, 255, 255)), # Red (wraps around in HSV)
    ]

    def __init__(self, config: Optional[FireDetectorConfig] = None) -> None:
        self._config = config or FireDetectorConfig()
        self._frame_count = 0
        self._fire_regions: list[_TrackedRegion] = []
        self._smoke_regions: list[_TrackedRegion] = []

    def detect(
        self,
        frame: np.ndarray,
        timestamp_ns: int,
        drone_position: Optional[GeoPosition] = None,
    ) -> list[HazardDetection]:
        """
        Detect fire and smoke in a single RGB frame.

        Args:
            frame: BGR frame (H, W, 3), uint8.
            timestamp_ns: Frame timestamp nanoseconds.
            drone_position: Drone position for geo-tagging.

        Returns:
            List of HazardDetection events that have persisted long enough.
        """
        import cv2
        from scipy import ndimage

        self._frame_count += 1
        events: list[HazardDetection] = []

        # --- Fire detection ---
        fire_mask = self._compute_fire_mask(frame)
        fire_labeled, fire_n = ndimage.label(fire_mask)

        for i in range(1, fire_n + 1):
            comp = fire_labeled == i
            area = int(np.sum(comp))
            if area < self._config.min_fire_pixels:
                continue
            cy, cx = ndimage.center_of_mass(comp)
            tracked = self._update_tracking(float(cx), float(cy), area, self._fire_regions)
            if tracked.frame_count >= self._config.temporal_persistence_frames:
                severity = min(1.0, area / (frame.shape[0] * frame.shape[1]) * self._config.fire_severity_scale * 100)
                events.append(HazardDetection(
                    event_id=str(uuid.uuid4()),
                    timestamp_ns=timestamp_ns,
                    hazard_type=HazardType.FIRE,
                    severity=severity,
                    center=drone_position or GeoPosition(0.0, 0.0, 0.0, 999.0),
                    radius_m=max(2.0, area ** 0.5 * 0.1),
                    confidence=min(1.0, severity * 1.3),
                    sensor_sources=[],
                    description=f"Fire region: {area}px, severity={severity:.2f}",
                    temporally_persistent=True,
                ))

        # --- Smoke detection ---
        smoke_mask = self._compute_smoke_mask(frame)
        smoke_labeled, smoke_n = ndimage.label(smoke_mask)

        for i in range(1, smoke_n + 1):
            comp = smoke_labeled == i
            area = int(np.sum(comp))
            if area < self._config.min_smoke_pixels:
                continue
            cy, cx = ndimage.center_of_mass(comp)
            tracked = self._update_tracking(float(cx), float(cy), area, self._smoke_regions)
            if tracked.frame_count >= self._config.temporal_persistence_frames:
                severity = min(1.0, area / (frame.shape[0] * frame.shape[1]) * self._config.smoke_severity_scale * 50)
                events.append(HazardDetection(
                    event_id=str(uuid.uuid4()),
                    timestamp_ns=timestamp_ns,
                    hazard_type=HazardType.SMOKE,
                    severity=severity,
                    center=drone_position or GeoPosition(0.0, 0.0, 0.0, 999.0),
                    radius_m=max(5.0, area ** 0.5 * 0.2),
                    confidence=min(1.0, severity * 1.5),
                    sensor_sources=[],
                    description=f"Smoke region: {area}px, severity={severity:.2f}",
                    temporally_persistent=True,
                ))

        return events

    def _compute_fire_mask(self, frame: np.ndarray) -> np.ndarray:
        """HSV color-range fire mask."""
        import cv2
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = np.zeros(frame.shape[:2], dtype=np.uint8)
        for (lo, hi) in self._FIRE_HSV_RANGES:
            m = cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
            mask = cv2.bitwise_or(mask, m)
        kernel = np.ones((3, 3), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        return mask.astype(np.float32) / 255.0

    def _compute_smoke_mask(self, frame: np.ndarray) -> np.ndarray:
        """
        Detect smoke using grayscale flatness + low saturation.
        Smoke: gray, diffuse, low texture, low saturation.
        """
        import cv2
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        saturation = hsv[:, :, 1]
        value = hsv[:, :, 2]

        # Low saturation + medium brightness = potential smoke
        low_sat = (saturation < 60).astype(np.uint8)
        med_val = ((value > 80) & (value < 220)).astype(np.uint8)

        # Texture flatness (smoke has very low local std)
        kernel_size = 9
        blurred = cv2.blur(gray.astype(np.float32), (kernel_size, kernel_size))
        local_std = np.abs(gray.astype(np.float32) - blurred)
        flat = (local_std < 15).astype(np.uint8)

        smoke = (low_sat & med_val & flat).astype(np.uint8)
        kernel = np.ones((7, 7), np.uint8)
        smoke = cv2.morphologyEx(smoke, cv2.MORPH_OPEN, kernel)
        smoke = cv2.morphologyEx(smoke, cv2.MORPH_CLOSE, kernel)
        return smoke.astype(np.float32)

    @staticmethod
    def _update_tracking(
        cx: float, cy: float, area: int, tracked_list: list[_TrackedRegion],
        match_radius: float = 80.0,
    ) -> _TrackedRegion:
        best: Optional[_TrackedRegion] = None
        best_dist = float("inf")
        for r in tracked_list:
            d = ((r.center_u - cx) ** 2 + (r.center_v - cy) ** 2) ** 0.5
            if d < match_radius and d < best_dist:
                best_dist, best = d, r
        if best is not None:
            best.frame_count += 1
            best.center_u, best.center_v, best.area_pixels = cx, cy, area
            return best
        new = _TrackedRegion(center_u=cx, center_v=cy, area_pixels=area)
        tracked_list.append(new)
        return new
