"""
ECHO-SAR Autonomy — GPS-Denied State Estimator
================================================
Provides position and velocity estimates when GPS is unavailable or degraded.

Sources used (priority order):
    1. GPS (primary — most accurate, highest latency)
    2. Optical flow + rangefinder (velocity, relative position)
    3. IMU integration (acceleration → velocity → position, drifts over time)
    4. Barometer (altitude only)
    5. Visual odometry (if camera-based odometry is running)

Fusion strategy: Complementary filter + EKF-like weighting.
    - Optical flow gives reliable velocity when rangefinder is valid.
    - IMU provides high-rate updates between slower sensor observations.
    - GPS fixes correct accumulated drift when available.

GPS-denied mode activates when:
    - GPS satellite count < 6 OR HDOP > 2.5
    - GPS status reported as DEGRADED or LOST

In GPS-denied mode:
    - Position estimate accumulates drift (grows over time).
    - Velocity estimate is more reliable (optical flow based).
    - Altitude remains reliable (barometer + rangefinder).
    - Planning uses relative waypoints instead of absolute lat/lon.

IMPORTANT:
    - Position uncertainty MUST be tracked and propagated.
    - Navigation commands must use larger acceptance radii in GPS-denied mode.
    - RTH in GPS-denied mode follows the recorded outbound track in reverse.
"""

from __future__ import annotations

import logging
import math
import time
from dataclasses import dataclass, field
from enum import Enum, auto
from typing import Optional

import numpy as np

logger = logging.getLogger(__name__)


class LocalizationMode(Enum):
    """Current localization mode."""

    GPS_GOOD = auto()           # Full GPS — normal operation
    GPS_DEGRADED = auto()       # GPS available but low quality — use with caution
    GPS_DENIED = auto()         # GPS unavailable — optical flow / IMU only
    DEAD_RECKONING = auto()     # No flow, no GPS — pure IMU integration (drifts fast)


@dataclass
class LocalizationConfig:
    """
    GPS-denied localization configuration.

    Attributes:
        gps_good_min_sats: Minimum satellites for GPS_GOOD.
        gps_good_max_hdop: Maximum HDOP for GPS_GOOD.
        gps_degraded_min_sats: Minimum satellites for GPS_DEGRADED.
        gps_degraded_max_hdop: Maximum HDOP for GPS_DEGRADED.
        flow_scale_factor: Pixels-to-meters scale factor for optical flow.
        imu_integration_dt_s: IMU integration time step in seconds.
        max_dead_reckoning_s: Maximum dead reckoning time before uncertainty too large.
    """

    gps_good_min_sats: int = 6
    gps_good_max_hdop: float = 2.0
    gps_degraded_min_sats: int = 4
    gps_degraded_max_hdop: float = 4.0
    flow_scale_factor: float = 1.0
    imu_integration_dt_s: float = 0.01
    max_dead_reckoning_s: float = 60.0


@dataclass
class PositionEstimate:
    """
    Current position/velocity estimate from the state estimator.

    All values in NED (North-East-Down) frame relative to origin.
    """

    timestamp_ns: int

    # Absolute position (best estimate)
    latitude: float = 0.0
    longitude: float = 0.0
    altitude_m: float = 0.0

    # Relative position (valid even without GPS)
    north_m: float = 0.0         # North offset from origin (meters)
    east_m: float = 0.0          # East offset from origin (meters)
    down_m: float = 0.0          # Down offset (negative = above origin)

    # Velocity (NED, m/s)
    velocity_north_ms: float = 0.0
    velocity_east_ms: float = 0.0
    velocity_down_ms: float = 0.0

    # Uncertainty (1-sigma, meters)
    position_uncertainty_m: float = 0.0
    velocity_uncertainty_ms: float = 0.0

    # Mode
    mode: LocalizationMode = LocalizationMode.GPS_GOOD
    confidence: float = 1.0       # [0, 1] — decreases as GPS-denied duration increases


class GPSDeniedEstimator:
    """
    Fuses available sensors to provide position estimates in GPS-denied conditions.

    Maintains a position estimate using optical flow velocity integration,
    with IMU integration as fallback and GPS corrections when available.

    Args:
        config: Localization configuration.
        origin_lat: Reference origin latitude (home position).
        origin_lon: Reference origin longitude.
        origin_alt_m: Reference altitude.
    """

    def __init__(
        self,
        config: Optional[LocalizationConfig] = None,
        origin_lat: float = 0.0,
        origin_lon: float = 0.0,
        origin_alt_m: float = 0.0,
    ) -> None:
        self._config = config or LocalizationConfig()
        self._origin_lat = origin_lat
        self._origin_lon = origin_lon
        self._origin_alt_m = origin_alt_m

        # Current best estimate
        self._estimate = PositionEstimate(
            timestamp_ns=time.time_ns(),
            latitude=origin_lat,
            longitude=origin_lon,
            altitude_m=origin_alt_m,
        )

        # Track outbound path for GPS-denied RTH
        self._outbound_path: list[tuple[float, float]] = []
        self._path_record_interval_m = 5.0
        self._last_path_record: tuple[float, float] = (0.0, 0.0)

        # GPS-denied duration tracker
        self._gps_denied_start: Optional[float] = None
        self._mode = LocalizationMode.GPS_GOOD

    @property
    def mode(self) -> LocalizationMode:
        return self._mode

    @property
    def estimate(self) -> PositionEstimate:
        return self._estimate

    def update_gps(
        self,
        lat: float,
        lon: float,
        alt_m: float,
        sats: int,
        hdop: float,
    ) -> LocalizationMode:
        """
        Update with a GPS fix. Corrects accumulated drift.

        Returns:
            Current localization mode after update.
        """
        cfg = self._config

        if sats >= cfg.gps_good_min_sats and hdop <= cfg.gps_good_max_hdop:
            new_mode = LocalizationMode.GPS_GOOD
            self._gps_denied_start = None
        elif sats >= cfg.gps_degraded_min_sats and hdop <= cfg.gps_degraded_max_hdop:
            new_mode = LocalizationMode.GPS_DEGRADED
        else:
            new_mode = LocalizationMode.GPS_DENIED
            if self._gps_denied_start is None:
                self._gps_denied_start = time.monotonic()
                logger.warning("GPS-denied mode activated: %d sats, HDOP=%.1f", sats, hdop)

        if new_mode in (LocalizationMode.GPS_GOOD, LocalizationMode.GPS_DEGRADED):
            # Correct position estimate with GPS fix
            north, east = self._latlon_to_ne(lat, lon)
            alpha = 0.8 if new_mode == LocalizationMode.GPS_GOOD else 0.4
            self._estimate.north_m = alpha * north + (1 - alpha) * self._estimate.north_m
            self._estimate.east_m = alpha * east + (1 - alpha) * self._estimate.east_m
            self._estimate.latitude = lat
            self._estimate.longitude = lon
            self._estimate.altitude_m = alt_m
            self._estimate.position_uncertainty_m = hdop * 2.5

        self._mode = new_mode
        self._update_confidence()
        self._record_path()
        return new_mode

    def update_optical_flow(
        self,
        flow_x: float,
        flow_y: float,
        range_m: float,
        dt_s: float,
    ) -> None:
        """
        Update velocity estimate from optical flow sensor (PMW3901).

        Optical flow gives velocity in pixels/s. Multiply by (range_m / focal_px)
        to get m/s. The rangefinder height is essential for scaling.

        Args:
            flow_x: Optical flow in X axis (pixels/s, forward).
            flow_y: Optical flow in Y axis (pixels/s, right).
            range_m: Height above ground from rangefinder (meters).
            dt_s: Time step in seconds.
        """
        if range_m <= 0 or range_m > 20.0:
            return  # Invalid range — cannot scale flow to velocity

        # Scale flow to velocity using range and scale factor
        scale = range_m * self._config.flow_scale_factor
        vn = flow_x * scale   # North velocity (m/s)
        ve = flow_y * scale   # East velocity (m/s)

        # Low-pass filter velocity
        alpha = 0.6
        self._estimate.velocity_north_ms = alpha * vn + (1 - alpha) * self._estimate.velocity_north_ms
        self._estimate.velocity_east_ms = alpha * ve + (1 - alpha) * self._estimate.velocity_east_ms
        self._estimate.velocity_uncertainty_ms = 0.1 + 0.02 * range_m

        # Integrate position if in GPS-denied mode
        if self._mode in (LocalizationMode.GPS_DENIED, LocalizationMode.DEAD_RECKONING):
            self._estimate.north_m += vn * dt_s
            self._estimate.east_m += ve * dt_s
            # Position uncertainty grows with integration time
            self._estimate.position_uncertainty_m += (
                abs(vn * dt_s) * 0.05 + abs(ve * dt_s) * 0.05
            )
            # Update absolute estimate
            lat, lon = self._ne_to_latlon(self._estimate.north_m, self._estimate.east_m)
            self._estimate.latitude = lat
            self._estimate.longitude = lon

        self._estimate.timestamp_ns = time.time_ns()
        self._record_path()

    def update_altitude(self, altitude_m: float, rangefinder_m: Optional[float] = None) -> None:
        """Update altitude estimate from barometer and/or rangefinder."""
        if rangefinder_m is not None and 0.1 < rangefinder_m < 20.0:
            # Rangefinder is more accurate at low altitude
            self._estimate.altitude_m = self._origin_alt_m + (rangefinder_m * 0.9 + altitude_m * 0.1)
        else:
            self._estimate.altitude_m = altitude_m

    def get_return_path(self) -> list[tuple[float, float]]:
        """
        Return the reversed outbound track for GPS-denied RTH.

        The drone can return home by following the reverse of its outbound path,
        even without GPS.
        """
        return list(reversed(self._outbound_path))

    def _record_path(self) -> None:
        """Record current position to outbound path if moved far enough."""
        north, east = self._estimate.north_m, self._estimate.east_m
        dn = north - self._last_path_record[0]
        de = east - self._last_path_record[1]
        if math.sqrt(dn ** 2 + de ** 2) >= self._path_record_interval_m:
            self._outbound_path.append((north, east))
            self._last_path_record = (north, east)

    def _update_confidence(self) -> None:
        """Update confidence based on mode and GPS-denied duration."""
        if self._mode == LocalizationMode.GPS_GOOD:
            self._estimate.confidence = 1.0
        elif self._mode == LocalizationMode.GPS_DEGRADED:
            self._estimate.confidence = 0.7
        elif self._mode == LocalizationMode.GPS_DENIED:
            if self._gps_denied_start is not None:
                elapsed = time.monotonic() - self._gps_denied_start
                max_s = self._config.max_dead_reckoning_s
                self._estimate.confidence = max(0.1, 1.0 - elapsed / max_s)
            else:
                self._estimate.confidence = 0.5
        else:
            self._estimate.confidence = 0.2

        self._estimate.mode = self._mode

    def _latlon_to_ne(self, lat: float, lon: float) -> tuple[float, float]:
        R = 6_371_000.0
        north = math.radians(lat - self._origin_lat) * R
        east = math.radians(lon - self._origin_lon) * R * math.cos(math.radians(self._origin_lat))
        return north, east

    def _ne_to_latlon(self, north_m: float, east_m: float) -> tuple[float, float]:
        R = 6_371_000.0
        lat = self._origin_lat + math.degrees(north_m / R)
        lon = self._origin_lon + math.degrees(
            east_m / (R * math.cos(math.radians(self._origin_lat)))
        )
        return lat, lon
