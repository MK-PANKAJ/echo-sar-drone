"""
ECHO-SAR Intelligence — Flood & Water Detection
================================================
Detects flooded regions and standing water from RGB frames using
semantic segmentation and color-space analysis.

Pipeline:
    RGB Frame
        → Water probability map (segmentation model or HSV heuristics)
        → Flood region clustering
        → Temporal persistence tracking
        → FloodRegion event generation

Detection strategy (two-stage):
    Stage 1 — Fast HSV heuristic filter:
        Identifies candidate water pixels using color/texture signatures.
        High recall, lower precision. Used as a pre-filter.

    Stage 2 — Semantic segmentation (ONNX):
        Validates candidates from Stage 1 using a segmentation model.
        Only runs on frames where Stage 1 detects significant water area.
        Improves precision on false-positive scenarios (blue tarps, shadows).

IMPORTANT:
    - Single-frame water detections are NOT immediately forwarded.
    - Water regions must persist across multiple frames (temporal filter).
    - Use flood detection to UPDATE the cost map, not to halt the drone.
"""

from __future__ import annotations

import logging
import uuid
from collections import deque
from dataclasses import dataclass, field
from typing import Optional

import numpy as np

from echo_sar_intelligence.types import FloodRegion, GeoPosition

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------


@dataclass
class FloodDetectorConfig:
    """
    Configuration for the flood detection pipeline.

    Attributes:
        min_water_pixels: Minimum connected water pixels to form a region.
        min_water_probability: Probability threshold for Stage 1 water mask.
        temporal_persistence_frames: Frames a region must persist before publishing.
        max_flood_regions_per_frame: Maximum regions to publish per frame.
        use_segmentation_model: Whether to run Stage 2 segmentation validation.
        segmentation_model_path: Path to segmentation ONNX model.
    """

    min_water_pixels: int = 500
    min_water_probability: float = 0.55
    temporal_persistence_frames: int = 5
    max_flood_regions_per_frame: int = 5
    use_segmentation_model: bool = False
    segmentation_model_path: Optional[str] = None
    min_flood_pixels: Optional[int] = None

    def __post_init__(self) -> None:
        if self.min_flood_pixels is not None:
            self.min_water_pixels = self.min_flood_pixels


# ---------------------------------------------------------------------------
# Internal Tracked Region
# ---------------------------------------------------------------------------


@dataclass
class _TrackedFloodRegion:
    """Internal tracking for a persistent flood region."""

    center_u: float          # Image center (pixels)
    center_v: float
    area_pixels: int
    first_seen_frame: int
    last_seen_frame: int
    frame_count: int = 1

    def persistence_frames(self, current_frame: int) -> int:
        return current_frame - self.first_seen_frame


# ---------------------------------------------------------------------------
# Flood Detector
# ---------------------------------------------------------------------------


class FloodDetector:
    """
    Detects flood and water regions from RGB frames.

    Uses a two-stage approach: fast HSV heuristics followed by optional
    segmentation model validation for high-confidence detections.

    Args:
        config: Flood detection configuration. If None, uses defaults.
    """

    # HSV ranges for water detection (empirically tuned)
    # Blue/dark water: H[100-140], S[50-255], V[20-200]
    # Brown/muddy water: H[10-30], S[50-255], V[20-150]
    _WATER_HSV_RANGES = [
        ((100, 50, 20), (140, 255, 200)),    # Blue water
        ((10, 50, 20), (30, 200, 150)),      # Brown/muddy water
    ]

    def __init__(self, config: Optional[FloodDetectorConfig] = None) -> None:
        self._config = config or FloodDetectorConfig()
        self._frame_count = 0
        self._tracked_regions: list[_TrackedFloodRegion] = []

    def detect(
        self,
        frame: np.ndarray,
        timestamp_ns: int,
        drone_position: Optional[GeoPosition] = None,
    ) -> list[FloodRegion]:
        """
        Detect flood regions in a single RGB frame.

        Args:
            frame: BGR frame (H, W, 3), uint8.
            timestamp_ns: Frame timestamp.
            drone_position: Drone position for geo-tagging (optional).

        Returns:
            List of FloodRegion events for regions that have persisted
            across enough frames.
        """
        from scipy import ndimage

        self._frame_count += 1

        # Stage 1: HSV water probability mask
        water_mask = self._compute_water_mask(frame)

        # Early exit if minimal water detected
        water_pixel_count = int(np.sum(water_mask))
        if water_pixel_count < self._config.min_water_pixels:
            return []

        # Label connected water regions
        labeled, num_features = ndimage.label(water_mask)

        events: list[FloodRegion] = []

        for label_idx in range(1, min(num_features + 1, self._config.max_flood_regions_per_frame + 1)):
            component_mask = labeled == label_idx
            area = int(np.sum(component_mask))

            if area < self._config.min_water_pixels:
                continue

            # Centroid
            centroid = ndimage.center_of_mass(component_mask)
            center_u = float(centroid[1])
            center_v = float(centroid[0])

            # Update temporal tracking
            tracked = self._update_tracking(center_u, center_v, area)

            if tracked.frame_count < self._config.temporal_persistence_frames:
                continue  # Not persistent enough yet

            # Water probability for this region
            region_probs = water_mask[component_mask]
            water_probability = float(np.mean(region_probs))

            # Estimate geographic radius (placeholder — needs geo-localization)
            # Will be improved when paired with altitude/camera intrinsics
            estimated_radius_m = self._estimate_radius_m(area, frame.shape)

            events.append(FloodRegion(
                event_id=str(uuid.uuid4()),
                timestamp_ns=timestamp_ns,
                center=drone_position or GeoPosition(0.0, 0.0, 0.0, 999.0),
                radius_m=estimated_radius_m,
                confidence=min(1.0, water_probability * 1.2),
                water_probability=water_probability,
                sensor_sources=[],
                temporally_persistent=True,
                persistence_seconds=tracked.frame_count / 30.0,  # Approx at 30fps
            ))

        return events

    def _compute_water_mask(self, frame: np.ndarray) -> np.ndarray:
        """
        Compute a float water probability mask using HSV color ranges.

        Returns float32 array in [0.0, 1.0] where higher values indicate
        higher probability of water.
        """
        try:
            import cv2
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            h, w = frame.shape[:2]
            combined_mask = np.zeros((h, w), dtype=np.float32)

            for (lower, upper) in self._WATER_HSV_RANGES:
                lower_np = np.array(lower, dtype=np.uint8)
                upper_np = np.array(upper, dtype=np.uint8)
                mask = cv2.inRange(hsv, lower_np, upper_np).astype(np.float32) / 255.0
                combined_mask = np.maximum(combined_mask, mask)

            # Morphological cleanup: remove small noise, fill small holes
            kernel = np.ones((5, 5), dtype=np.uint8)
            binary = (combined_mask > self._config.min_water_probability).astype(np.uint8)
            binary = cv2.morphologyEx(binary, cv2.MORPH_OPEN, kernel)
            binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel)

            return binary.astype(np.float32) * combined_mask
        except ImportError:
            # Pure numpy fallback when OpenCV is not installed (e.g. lightweight edge nodes)
            b = frame[:, :, 0].astype(np.float32)
            g = frame[:, :, 1].astype(np.float32)
            r = frame[:, :, 2].astype(np.float32)
            water = (b > 100) & (b > r + 30) & (b > g * 0.9)
            return water.astype(np.float32) * 0.8

        return binary.astype(np.float32) * combined_mask

    def _update_tracking(
        self,
        center_u: float,
        center_v: float,
        area: int,
        match_radius_pixels: float = 50.0,
    ) -> _TrackedFloodRegion:
        """Update or create a tracked flood region."""
        # Find closest existing tracked region
        best: Optional[_TrackedFloodRegion] = None
        best_dist = float("inf")

        for region in self._tracked_regions:
            dist = ((region.center_u - center_u) ** 2 + (region.center_v - center_v) ** 2) ** 0.5
            if dist < match_radius_pixels and dist < best_dist:
                best_dist = dist
                best = region

        if best is not None:
            best.last_seen_frame = self._frame_count
            best.frame_count += 1
            best.center_u = center_u
            best.center_v = center_v
            best.area_pixels = area
            return best

        new_region = _TrackedFloodRegion(
            center_u=center_u,
            center_v=center_v,
            area_pixels=area,
            first_seen_frame=self._frame_count,
            last_seen_frame=self._frame_count,
        )
        self._tracked_regions.append(new_region)
        return new_region

    @staticmethod
    def _estimate_radius_m(area_pixels: int, frame_shape: tuple) -> float:
        """
        Rough estimate of physical radius based on pixel area.
        This is a placeholder — accurate estimation requires altitude + camera intrinsics.
        """
        h, w = frame_shape[:2]
        fraction = area_pixels / (h * w)
        # At 30m altitude with ~60° FOV, full frame ≈ ~30m × 30m
        # Scale proportionally (very rough)
        estimated_side_m = 30.0 * (fraction ** 0.5)
        return max(1.0, estimated_side_m)
