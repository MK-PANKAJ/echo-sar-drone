"""
ECHO-SAR Intelligence — Shared Data Types
==========================================
Defines the canonical data structures used across the Intelligence layer.

These types represent outputs from the Intelligence layer that are published
to Autonomy. They mirror the ROS 2 message definitions in interfaces/msg/
but are usable in pure-Python contexts (testing, replay, simulation).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum, auto
from typing import Optional


# ---------------------------------------------------------------------------
# Enums
# ---------------------------------------------------------------------------


class SensorSource(str, Enum):
    """Identifies which sensor(s) contributed to a detection."""

    RGB = "rgb"
    THERMAL = "thermal"
    LIDAR = "lidar"
    RADAR = "radar"
    FUSION = "fusion"


class HazardType(str, Enum):
    """Categories of environmental hazards detected by Intelligence."""

    FIRE = "fire"
    THERMAL_HOTSPOT = "thermal_hotspot"
    FLOOD = "flood"
    OBSTACLE = "obstacle"
    UNSAFE_TERRAIN = "unsafe_terrain"
    COMMS_DEAD_ZONE = "comms_dead_zone"


# ---------------------------------------------------------------------------
# Geo Position
# ---------------------------------------------------------------------------


@dataclass
class GeoPosition:
    """
    Geographic position with uncertainty.

    Attributes:
        latitude: Decimal degrees (WGS84).
        longitude: Decimal degrees (WGS84).
        altitude_m: Altitude in meters above sea level.
        uncertainty_m: 1-sigma position uncertainty radius in meters.
    """

    latitude: float
    longitude: float
    altitude_m: float
    uncertainty_m: float


# ---------------------------------------------------------------------------
# Survivor Detection
# ---------------------------------------------------------------------------


@dataclass
class SurvivorDetection:
    """
    A potential survivor detection event from the perception system.

    Confidence and uncertainty MUST always accompany geo-tagged coordinates.
    A high-confidence detection should trigger an investigation waypoint,
    NOT an immediate mission commitment.

    Attributes:
        event_id: Unique identifier for this detection event.
        timestamp_ns: UNIX timestamp in nanoseconds.
        confidence: Fused confidence [0.0, 1.0].
        position: Estimated geographic position with uncertainty.
        rgb_confidence: RGB-only contribution [0.0, 1.0].
        thermal_confidence: Thermal-only contribution [0.0, 1.0].
        sensor_sources: Sensors that contributed to this detection.
        detection_class: Model class label (e.g. "person", "survivor_candidate").
        evidence: Evidence dictionary detailing sensor contributions.
    """

    event_id: str
    timestamp_ns: int
    confidence: float
    position: GeoPosition
    rgb_confidence: float = 0.0
    thermal_confidence: float = 0.0
    sensor_sources: list[SensorSource] = field(default_factory=list)
    detection_class: str = "survivor_candidate"
    evidence: dict = field(default_factory=dict)

    def __post_init__(self) -> None:
        if self.evidence:
            if "rgb" in self.evidence and self.rgb_confidence == 0.0:
                self.rgb_confidence = float(self.evidence["rgb"])
            if "thermal" in self.evidence and self.thermal_confidence == 0.0:
                self.thermal_confidence = float(self.evidence["thermal"])
        assert 0.0 <= self.confidence <= 1.0, "confidence must be in [0.0, 1.0]"
        assert 0.0 <= self.rgb_confidence <= 1.0, "rgb_confidence must be in [0.0, 1.0]"
        assert 0.0 <= self.thermal_confidence <= 1.0, "thermal_confidence must be in [0.0, 1.0]"


# ---------------------------------------------------------------------------
# Thermal Anomaly
# ---------------------------------------------------------------------------


@dataclass
class ThermalAnomaly:
    """
    A thermal anomaly observation from the MLX90640 sensor.

    IMPORTANT: A thermal anomaly alone is NOT a confirmed survivor.
    A single hot pixel must NEVER generate a survivor event.
    This observation should be forwarded to Autonomy to potentially trigger
    an investigation pass, combined with RGB evidence where available.

    Attributes:
        event_id: Unique identifier.
        timestamp_ns: UNIX timestamp in nanoseconds.
        peak_temperature_celsius: Hottest pixel in the anomaly.
        background_temperature_celsius: Local scene background temperature.
        delta_temperature_celsius: Excess above background.
        anomaly_score: Composite anomaly score [0.0, 1.0].
        cluster_size_pixels: Number of pixels in the thermal cluster.
        spatial_persistence_frames: How many consecutive frames this was detected.
        temporal_persistence_seconds: Duration the anomaly has been tracked.
        position: Geo-position if geo-localizable (None otherwise).
    """

    event_id: str
    timestamp_ns: int
    peak_temperature_celsius: float = 0.0
    background_temperature_celsius: float = 0.0
    delta_temperature_celsius: float = 0.0
    anomaly_score: float = 0.0
    cluster_size_pixels: int = 0
    spatial_persistence_frames: int = 0
    temporal_persistence_seconds: float = 0.0
    position: Optional[GeoPosition] = None
    center_row: float = 0.0
    center_col: float = 0.0
    frame_id: int = 0
    area_pixels: int = 0
    confidence: float = 0.0
    peak_temp_celsius: float = 0.0
    background_temp_celsius: float = 0.0
    delta_celsius: float = 0.0

    def __post_init__(self) -> None:
        if self.peak_temp_celsius and not self.peak_temperature_celsius:
            self.peak_temperature_celsius = self.peak_temp_celsius
        if self.background_temp_celsius and not self.background_temperature_celsius:
            self.background_temperature_celsius = self.background_temp_celsius
        if self.delta_celsius and not self.delta_temperature_celsius:
            self.delta_temperature_celsius = self.delta_celsius
        if self.area_pixels and not self.cluster_size_pixels:
            self.cluster_size_pixels = self.area_pixels
        if self.confidence and not self.anomaly_score:
            self.anomaly_score = self.confidence
        elif self.anomaly_score and not self.confidence:
            self.confidence = self.anomaly_score
        assert 0.0 <= self.anomaly_score <= 1.0, "anomaly_score must be in [0.0, 1.0]"


# ---------------------------------------------------------------------------
# Hazard Detection
# ---------------------------------------------------------------------------


@dataclass
class HazardDetection:
    """
    A detected environmental hazard.

    Attributes:
        event_id: Unique identifier.
        timestamp_ns: UNIX timestamp in nanoseconds.
        hazard_type: Category of hazard (see HazardType enum).
        severity: Severity score [0.0, 1.0].
        confidence: Detection confidence [0.0, 1.0].
        position: Estimated geographic position.
        sensor_sources: Contributing sensors.
        temperature_celsius: Peak temperature for thermal hazards.
        affected_radius_m: Approximate affected area radius in meters.
    """

    event_id: str
    timestamp_ns: int
    hazard_type: HazardType
    severity: float
    confidence: float
    position: GeoPosition
    sensor_sources: list[SensorSource] = field(default_factory=list)
    temperature_celsius: Optional[float] = None
    affected_radius_m: float = 0.0

    def __post_init__(self) -> None:
        assert 0.0 <= self.severity <= 1.0, "severity must be in [0.0, 1.0]"
        assert 0.0 <= self.confidence <= 1.0, "confidence must be in [0.0, 1.0]"


# ---------------------------------------------------------------------------
# Flood Region
# ---------------------------------------------------------------------------


@dataclass
class FloodRegion:
    """
    A detected flood or water region.

    Flood detection uses semantic segmentation, not simple color thresholds.

    Attributes:
        event_id: Unique identifier.
        timestamp_ns: UNIX timestamp in nanoseconds.
        center: Approximate geographic center of the flood region.
        radius_m: Approximate affected radius in meters.
        confidence: Detection confidence [0.0, 1.0].
        water_probability: Average water probability over the region [0.0, 1.0].
        sensor_sources: Contributing sensors.
        temporally_persistent: Whether this has been observed across multiple frames.
        persistence_seconds: Duration of continuous observation.
    """

    event_id: str
    timestamp_ns: int
    center: GeoPosition
    radius_m: float
    confidence: float
    water_probability: float
    sensor_sources: list[SensorSource] = field(default_factory=list)
    temporally_persistent: bool = False
    persistence_seconds: float = 0.0

    def __post_init__(self) -> None:
        assert 0.0 <= self.confidence <= 1.0, "confidence must be in [0.0, 1.0]"
        assert 0.0 <= self.water_probability <= 1.0, "water_probability must be in [0.0, 1.0]"
