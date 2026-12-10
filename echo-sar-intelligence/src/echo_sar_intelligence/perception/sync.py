"""
ECHO-SAR Intelligence — Sensor Synchronization
===============================================
Synchronizes timestamped observations from multiple sensors into bundles
that can be consumed consistently by the detection and fusion pipeline.

Every sensor measurement MUST carry a reliable timestamp.
Sensor synchronization and timestamp consistency are required for
reliable fusion of RGB, thermal, LiDAR, GPS, and IMU data.

Responsibilities:
    - Define and enforce the sensor timestamp policy.
    - Bundle synchronized sensor observations.
    - Detect and log timestamp drift between sensor streams.
    - Expose the synchronized bundle to downstream detection modules.

This module must NOT issue flight commands or control hardware.
"""

from __future__ import annotations

import logging
import time
from dataclasses import dataclass, field
from typing import Optional

import numpy as np

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Sensor Observation Types
# ---------------------------------------------------------------------------


@dataclass
class RGBFrame:
    """A single RGB camera frame."""

    timestamp_ns: int
    frame: np.ndarray          # shape: (H, W, 3), dtype: uint8
    frame_id: int
    width: int
    height: int


@dataclass
class ThermalFrame:
    """
    A single thermal frame from the MLX90640.

    The MLX90640 is a 32×24 pixel thermal array.
    Treat this as supplementary thermal evidence, NOT a high-resolution camera.
    """

    timestamp_ns: int
    temperatures_celsius: np.ndarray   # shape: (24, 32), dtype: float32
    frame_id: int


@dataclass
class LiDARScan:
    """
    A 2D LiDAR scan from the YDLIDAR X2.

    NOTE: This is a 2D horizontal scan, NOT a 3D scanner.
    A horizontal 2D LiDAR must NOT be treated as a complete 3D terrain scanner.
    """

    timestamp_ns: int
    ranges_m: np.ndarray        # shape: (N,), distance per point in meters
    angles_rad: np.ndarray      # shape: (N,), angle per point in radians
    intensities: np.ndarray     # shape: (N,), signal intensity


@dataclass
class GPSObservation:
    """GPS fix from the NEO-M8N."""

    timestamp_ns: int
    latitude: float
    longitude: float
    altitude_m: float
    satellite_count: int
    hdop: float
    vdop: float


@dataclass
class IMUObservation:
    """IMU measurement."""

    timestamp_ns: int
    accel_x: float          # m/s^2
    accel_y: float
    accel_z: float
    gyro_x: float           # rad/s
    gyro_y: float
    gyro_z: float
    roll_rad: float
    pitch_rad: float
    yaw_rad: float


@dataclass
class RangefinderObservation:
    """Distance measurement from the TFmini-S rangefinder."""

    timestamp_ns: int
    range_m: float
    signal_strength: int
    valid: bool


@dataclass
class OpticalFlowObservation:
    """Optical flow measurement from the PMW3901."""

    timestamp_ns: int
    flow_x_pixels: float
    flow_y_pixels: float
    range_m: Optional[float]     # from paired rangefinder
    valid: bool


@dataclass
class RadarObservation:
    """Radar observation from the C4001."""

    timestamp_ns: int
    detections: list[dict]       # list of {range_m, azimuth_deg, velocity_ms, power_db}


# ---------------------------------------------------------------------------
# Synchronized Sensor Bundle
# ---------------------------------------------------------------------------


@dataclass
class SensorBundle:
    """
    A synchronized collection of sensor observations.

    Not all sensors will have data at every synchronization step.
    Consumers must check which fields are populated before using them.

    Attributes:
        bundle_timestamp_ns: Reference timestamp for this bundle (typically RGB frame time).
        rgb: Synchronized RGB frame (may be None if unavailable).
        thermal: Synchronized thermal frame (may be None if unavailable).
        lidar: Most recent LiDAR scan within the sync window (may be None).
        gps: Most recent GPS fix within the sync window (may be None).
        imu: Most recent IMU observation within the sync window (may be None).
        rangefinder: Most recent rangefinder reading (may be None).
        optical_flow: Most recent optical flow reading (may be None).
        radar: Most recent radar observation (may be None).
    """

    bundle_timestamp_ns: int
    rgb: Optional[RGBFrame] = None
    thermal: Optional[ThermalFrame] = None
    lidar: Optional[LiDARScan] = None
    gps: Optional[GPSObservation] = None
    imu: Optional[IMUObservation] = None
    rangefinder: Optional[RangefinderObservation] = None
    optical_flow: Optional[OpticalFlowObservation] = None
    radar: Optional[RadarObservation] = None

    def has_rgb(self) -> bool:
        return self.rgb is not None

    def has_thermal(self) -> bool:
        return self.thermal is not None

    def has_valid_gps(self) -> bool:
        return self.gps is not None and self.gps.satellite_count >= 6 and self.gps.hdop < 2.0

    def has_valid_rangefinder(self) -> bool:
        return self.rangefinder is not None and self.rangefinder.valid

    def has_valid_optical_flow(self) -> bool:
        """Optical flow is only reliable when paired with a valid range measurement."""
        return (
            self.optical_flow is not None
            and self.optical_flow.valid
            and self.optical_flow.range_m is not None
        )


# ---------------------------------------------------------------------------
# Sensor Synchronizer
# ---------------------------------------------------------------------------


class SensorSynchronizer:
    """
    Accepts asynchronous sensor observations and produces synchronized bundles.

    Uses the RGB frame timestamp as the reference time. For each RGB frame,
    the synchronizer looks for the closest observation within the configured
    tolerance window for each other sensor.

    Args:
        sync_tolerance_ns: Maximum timestamp difference (nanoseconds) for
            a sensor observation to be included in the bundle. Default 50ms.
        drift_warn_threshold_ns: Log a warning if sensor drift exceeds this
            value. Default 20ms.
    """

    FIFTY_MS_NS = 50_000_000
    TWENTY_MS_NS = 20_000_000

    def __init__(
        self,
        sync_tolerance_ns: int = FIFTY_MS_NS,
        drift_warn_threshold_ns: int = TWENTY_MS_NS,
    ) -> None:
        self._sync_tolerance_ns = sync_tolerance_ns
        self._drift_warn_threshold_ns = drift_warn_threshold_ns

        # Internal buffers (most recent observation per sensor)
        self._latest_thermal: Optional[ThermalFrame] = None
        self._latest_lidar: Optional[LiDARScan] = None
        self._latest_gps: Optional[GPSObservation] = None
        self._latest_imu: Optional[IMUObservation] = None
        self._latest_rangefinder: Optional[RangefinderObservation] = None
        self._latest_optical_flow: Optional[OpticalFlowObservation] = None
        self._latest_radar: Optional[RadarObservation] = None

    # ------------------------------------------------------------------
    # Feed methods — call when a new observation arrives
    # ------------------------------------------------------------------

    def feed_thermal(self, frame: ThermalFrame) -> None:
        self._latest_thermal = frame

    def feed_lidar(self, scan: LiDARScan) -> None:
        self._latest_lidar = scan

    def feed_gps(self, obs: GPSObservation) -> None:
        self._latest_gps = obs

    def feed_imu(self, obs: IMUObservation) -> None:
        self._latest_imu = obs

    def feed_rangefinder(self, obs: RangefinderObservation) -> None:
        self._latest_rangefinder = obs

    def feed_optical_flow(self, obs: OpticalFlowObservation) -> None:
        self._latest_optical_flow = obs

    def feed_radar(self, obs: RadarObservation) -> None:
        self._latest_radar = obs

    # ------------------------------------------------------------------
    # Synchronize against a reference RGB frame
    # ------------------------------------------------------------------

    def synchronize(self, rgb_frame: RGBFrame) -> SensorBundle:
        """
        Produce a SensorBundle aligned to the given RGB frame timestamp.

        For each sensor, includes the buffered observation if its timestamp
        is within the configured synchronization tolerance of the RGB frame.
        Logs a warning if any included observation exceeds the drift threshold.

        Args:
            rgb_frame: The reference RGB frame to synchronize against.

        Returns:
            SensorBundle containing all available synchronized observations.
        """
        ref_ts = rgb_frame.timestamp_ns

        bundle = SensorBundle(bundle_timestamp_ns=ref_ts, rgb=rgb_frame)

        bundle.thermal = self._check_sync(self._latest_thermal, ref_ts, "thermal")
        bundle.lidar = self._check_sync(self._latest_lidar, ref_ts, "lidar")
        bundle.gps = self._check_sync(self._latest_gps, ref_ts, "gps")
        bundle.imu = self._check_sync(self._latest_imu, ref_ts, "imu")
        bundle.rangefinder = self._check_sync(self._latest_rangefinder, ref_ts, "rangefinder")
        bundle.optical_flow = self._check_sync(self._latest_optical_flow, ref_ts, "optical_flow")
        bundle.radar = self._check_sync(self._latest_radar, ref_ts, "radar")

        return bundle

    def _check_sync(self, obs: object, ref_ts: int, name: str) -> Optional[object]:
        """
        Return the observation if it is within tolerance, otherwise None.
        """
        if obs is None:
            return None

        drift = abs(obs.timestamp_ns - ref_ts)  # type: ignore[union-attr]

        if drift > self._sync_tolerance_ns:
            logger.debug("Sensor '%s' observation too stale: drift=%dms", name, drift // 1_000_000)
            return None

        if drift > self._drift_warn_threshold_ns:
            logger.warning(
                "Sensor '%s' timestamp drift exceeds warning threshold: %dms",
                name,
                drift // 1_000_000,
            )

        return obs
