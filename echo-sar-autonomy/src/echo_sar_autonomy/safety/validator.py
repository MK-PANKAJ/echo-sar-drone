"""
ECHO-SAR Autonomy — Safety Validator
======================================
Deterministic safety layer between Autonomy and the Flight layer.

CRITICAL: This is the last line of defense before commands reach Pixhawk.
Every AutonomyCommand must pass through this validator before being
forwarded to the Flight layer.

The safety layer must be able to reject:
    - Unsafe trajectories (too close to obstacles)
    - Excessive velocity
    - Excessive acceleration
    - Unsafe altitude (too low or exceeding ceiling)
    - Geofence violations
    - Low-battery operations that violate the energy budget
    - Poor estimator confidence
    - Invalid navigation states
    - Communication-dependent actions when communication is unavailable

IMPORTANT:
    - Machine-learning output must NEVER bypass this safety layer.
    - A rejected command must be replaced with a safe fallback action.
    - All rejections must be logged with a reason.
    - This module is DETERMINISTIC — no ML inference inside this module.
"""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass
from enum import Enum, auto
from typing import Optional

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Safety Configuration
# ---------------------------------------------------------------------------


@dataclass
class SafetyConfig:
    """
    Safety constraint parameters.

    All values must come from configuration files, not hard-coded defaults.
    These defaults are provided for testing/simulation only.
    """

    # Velocity limits (m/s)
    max_horizontal_speed_ms: float = 5.0
    max_vertical_speed_ms: float = 2.0
    max_descent_speed_ms: float = 1.5

    # Altitude limits (meters above takeoff point)
    min_altitude_m: float = 2.0
    max_altitude_m: float = 120.0    # Regulatory limit in most regions

    # Geofence (radius from home position, meters)
    geofence_radius_m: float = 500.0

    # Battery thresholds (percentage)
    battery_return_threshold_pct: float = 30.0
    battery_critical_threshold_pct: float = 15.0
    battery_emergency_threshold_pct: float = 8.0

    # Estimator confidence minimum (below this, restrict navigation)
    min_estimator_confidence: float = 0.4

    # Communication: if True, mission continues during comms loss
    continue_on_comms_loss: bool = True

    # Collision avoidance: minimum distance to nearest obstacle (meters)
    min_obstacle_clearance_m: float = 2.0


# ---------------------------------------------------------------------------
# Validation Result
# ---------------------------------------------------------------------------


class ValidationStatus(Enum):
    ACCEPTED = auto()
    REJECTED = auto()
    ACCEPTED_WITH_MODIFICATION = auto()


@dataclass
class ValidationResult:
    """
    The result of a safety validation check.

    Attributes:
        status: Whether the command was accepted, rejected, or modified.
        reason: Human-readable explanation.
        modified_command: A safe alternative if the original was rejected/modified.
    """

    status: ValidationStatus
    reason: str
    modified_command: Optional[dict] = None  # Simplified for now


# ---------------------------------------------------------------------------
# Safety Validator
# ---------------------------------------------------------------------------


class SafetyValidator:
    """
    Validates AutonomyCommand messages against safety constraints.

    All validation is deterministic. No ML inference is performed here.

    Args:
        config: Safety configuration. If None, uses defaults.
    """

    def __init__(self, config: Optional[SafetyConfig] = None) -> None:
        self._config = config or SafetyConfig()
        self._rejection_count = 0

    def validate_velocity_command(
        self,
        velocity_north_ms: float,
        velocity_east_ms: float,
        velocity_down_ms: float,
    ) -> ValidationResult:
        """
        Validate a velocity command against speed limits.

        Args:
            velocity_north_ms: Northward velocity in m/s.
            velocity_east_ms: Eastward velocity in m/s.
            velocity_down_ms: Downward velocity in m/s (positive = descending).

        Returns:
            ValidationResult — ACCEPTED or REJECTED with reason.
        """
        horizontal_speed = math.sqrt(velocity_north_ms**2 + velocity_east_ms**2)

        if horizontal_speed > self._config.max_horizontal_speed_ms:
            self._rejection_count += 1
            reason = (
                f"Horizontal speed {horizontal_speed:.1f}m/s exceeds "
                f"limit {self._config.max_horizontal_speed_ms:.1f}m/s"
            )
            logger.warning("Safety REJECTED velocity command: %s", reason)
            return ValidationResult(status=ValidationStatus.REJECTED, reason=reason)

        if velocity_down_ms > self._config.max_descent_speed_ms:
            self._rejection_count += 1
            reason = (
                f"Descent speed {velocity_down_ms:.1f}m/s exceeds "
                f"limit {self._config.max_descent_speed_ms:.1f}m/s"
            )
            logger.warning("Safety REJECTED velocity command: %s", reason)
            return ValidationResult(status=ValidationStatus.REJECTED, reason=reason)

        abs_vertical = abs(velocity_down_ms)
        if abs_vertical > self._config.max_vertical_speed_ms:
            self._rejection_count += 1
            reason = (
                f"Vertical speed {abs_vertical:.1f}m/s exceeds "
                f"limit {self._config.max_vertical_speed_ms:.1f}m/s"
            )
            logger.warning("Safety REJECTED velocity command: %s", reason)
            return ValidationResult(status=ValidationStatus.REJECTED, reason=reason)

        return ValidationResult(
            status=ValidationStatus.ACCEPTED,
            reason="Velocity within limits.",
        )

    def validate_altitude(self, target_altitude_m: float) -> ValidationResult:
        """Validate that a target altitude is within safe bounds."""
        if target_altitude_m < self._config.min_altitude_m:
            reason = (
                f"Target altitude {target_altitude_m:.1f}m is below "
                f"minimum {self._config.min_altitude_m:.1f}m"
            )
            logger.warning("Safety REJECTED altitude command: %s", reason)
            self._rejection_count += 1
            return ValidationResult(status=ValidationStatus.REJECTED, reason=reason)

        if target_altitude_m > self._config.max_altitude_m:
            reason = (
                f"Target altitude {target_altitude_m:.1f}m exceeds "
                f"ceiling {self._config.max_altitude_m:.1f}m"
            )
            logger.warning("Safety REJECTED altitude command: %s", reason)
            self._rejection_count += 1
            return ValidationResult(status=ValidationStatus.REJECTED, reason=reason)

        return ValidationResult(status=ValidationStatus.ACCEPTED, reason="Altitude within limits.")

    def validate_geofence(
        self,
        target_lat: float,
        target_lon: float,
        home_lat: float,
        home_lon: float,
    ) -> ValidationResult:
        """Validate that a target position is within the geofence."""
        dist_m = self._haversine_distance_m(home_lat, home_lon, target_lat, target_lon)

        if dist_m > self._config.geofence_radius_m:
            reason = (
                f"Target position is {dist_m:.0f}m from home, "
                f"exceeds geofence radius {self._config.geofence_radius_m:.0f}m"
            )
            logger.warning("Safety REJECTED geofence violation: %s", reason)
            self._rejection_count += 1
            return ValidationResult(status=ValidationStatus.REJECTED, reason=reason)

        return ValidationResult(
            status=ValidationStatus.ACCEPTED, reason="Position within geofence."
        )

    def validate_battery(self, battery_pct: float) -> ValidationResult:
        """
        Validate that battery level permits the requested operation.

        Returns REJECTED if battery is below the critical threshold.
        At this level, only landing/RTH commands should be executed.
        """
        if battery_pct <= self._config.battery_emergency_threshold_pct:
            reason = (
                f"Battery at EMERGENCY level: {battery_pct:.0f}%. "
                "Only emergency landing is permitted."
            )
            logger.critical("Safety BATTERY EMERGENCY: %s", reason)
            self._rejection_count += 1
            return ValidationResult(status=ValidationStatus.REJECTED, reason=reason)

        if battery_pct <= self._config.battery_critical_threshold_pct:
            reason = (
                f"Battery CRITICAL: {battery_pct:.0f}%. "
                "Return-to-Home should be initiated immediately."
            )
            logger.warning("Safety BATTERY CRITICAL: %s", reason)
            return ValidationResult(status=ValidationStatus.REJECTED, reason=reason)

        return ValidationResult(
            status=ValidationStatus.ACCEPTED,
            reason=f"Battery at {battery_pct:.0f}%.",
        )

    def validate_estimator_confidence(self, confidence: float) -> ValidationResult:
        """Validate that the state estimator has sufficient confidence."""
        if confidence < self._config.min_estimator_confidence:
            reason = (
                f"Estimator confidence {confidence:.2f} is below "
                f"minimum {self._config.min_estimator_confidence:.2f}. "
                "Navigation commands restricted."
            )
            logger.warning("Safety REJECTED low estimator confidence: %s", reason)
            self._rejection_count += 1
            return ValidationResult(status=ValidationStatus.REJECTED, reason=reason)

        return ValidationResult(
            status=ValidationStatus.ACCEPTED,
            reason=f"Estimator confidence {confidence:.2f} acceptable.",
        )

    @property
    def total_rejections(self) -> int:
        """Total number of safety rejections since initialization."""
        return self._rejection_count

    @staticmethod
    def _haversine_distance_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
        """Compute distance in meters between two geographic coordinates."""
        R = 6_371_000.0
        phi1, phi2 = math.radians(lat1), math.radians(lat2)
        dphi = math.radians(lat2 - lat1)
        dlambda = math.radians(lon2 - lon1)
        a = math.sin(dphi / 2) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(dlambda / 2) ** 2
        return 2 * R * math.asin(math.sqrt(a))
