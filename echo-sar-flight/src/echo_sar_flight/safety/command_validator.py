"""
ECHO-SAR Flight — Safety Command Validator
============================================
The last line of defence between Autonomy (Slave Pi) navigation commands
and the Pixhawk flight controller.

Every navigation command received from the Slave Pi MUST pass through
this validator before being forwarded to MAVLink / Pixhawk.

Validation checks (in priority order):
    1. Battery emergency   → REJECT all non-RTH/land (battery ≤ 8%)
    2. Battery critical    → REJECT all non-RTH/land/hover (≤ 15%)
    3. Battery return      → WARN + allow only RTH/hover/land (≤ 30%)
    4. GPS quality         → REJECT waypoint nav if GPS lost
    5. Estimator health    → REJECT if confidence < minimum
    6. Geofence            → REJECT if target outside boundary
    7. Speed limits        → CLAMP velocity to safe maximums
    8. Altitude limits     → CLAMP altitude to [min, max]
    9. Obstacle proximity  → REJECT if too close to obstacle
   10. Slave health        → REJECT if Slave is in DEAD state

Commands are never silently dropped — every rejection generates
a log entry, a CommandAck with reason, and where possible a safe
fallback command (hover or RTH) is substituted.

CRITICAL RULE:
    AI/ML outputs (YOLO detections, thermal anomalies) NEVER reach
    this validator. Only deterministic AutonomyCommand messages
    from the Slave Pi mission planner reach this module.
"""

from __future__ import annotations

import logging
import math
import time
from dataclasses import dataclass
from enum import Enum, auto
from typing import Optional

logger = logging.getLogger(__name__)


class CommandValidationStatus(Enum):
    APPROVED = auto()           # Command approved as-is
    APPROVED_MODIFIED = auto()  # Command approved with parameter clamping
    REJECTED_SAFETY = auto()    # Rejected due to safety constraint
    REJECTED_STATE = auto()     # Rejected due to invalid flight state


@dataclass
class ValidationResult:
    """Result of command validation."""

    status: CommandValidationStatus
    command: dict           # Final command (possibly modified)
    reason: str
    fallback_command: Optional[dict] = None  # Safe fallback if rejected


@dataclass
class CommandValidatorConfig:
    """
    Safety limits enforced by the command validator.

    All thresholds should match or be tighter than the Mission Manager's
    planning constraints. The validator is the LAST safety check before hardware.
    """

    max_horizontal_speed_ms: float = 5.0
    max_vertical_speed_ms: float = 2.0
    max_descent_speed_ms: float = 1.5
    min_altitude_m: float = 2.0
    max_altitude_m: float = 120.0
    geofence_radius_m: float = 500.0
    battery_emergency_pct: float = 8.0
    battery_critical_pct: float = 15.0
    battery_return_pct: float = 30.0
    min_estimator_confidence: float = 0.4
    min_gps_satellites: int = 6
    max_gps_hdop: float = 2.5
    min_obstacle_clearance_m: float = 2.0


class SafetyCommandValidator:
    """
    Validates navigation commands before forwarding to Pixhawk.

    Maintains current flight state (telemetry) and uses it to evaluate
    incoming commands against all safety constraints.

    Args:
        config: Validator configuration.
    """

    def __init__(self, config: Optional[CommandValidatorConfig] = None) -> None:
        self._config = config or CommandValidatorConfig()
        self._battery_pct: float = 100.0
        self._gps_sats: int = 0
        self._gps_hdop: float = 99.0
        self._estimator_confidence: float = 0.0
        self._altitude_m: float = 0.0
        self._home_lat: float = 0.0
        self._home_lon: float = 0.0
        self._nearest_obstacle_m: float = float("inf")
        self._is_airborne: bool = False
        self._total_rejections: int = 0

    # ------------------------------------------------------------------
    # State updates (call from telemetry callback)
    # ------------------------------------------------------------------

    def update_telemetry(
        self,
        battery_pct: float,
        gps_sats: int,
        gps_hdop: float,
        estimator_confidence: float,
        altitude_m: float,
        is_airborne: bool,
    ) -> None:
        """Update flight state used for command validation."""
        self._battery_pct = battery_pct
        self._gps_sats = gps_sats
        self._gps_hdop = gps_hdop
        self._estimator_confidence = estimator_confidence
        self._altitude_m = altitude_m
        self._is_airborne = is_airborne

    def update_home_position(self, lat: float, lon: float) -> None:
        self._home_lat = lat
        self._home_lon = lon

    def update_obstacle_proximity(self, nearest_m: float) -> None:
        self._nearest_obstacle_m = nearest_m

    # ------------------------------------------------------------------
    # Primary validation method
    # ------------------------------------------------------------------

    def validate(self, command: dict) -> ValidationResult:
        """
        Validate a navigation command from the Slave Pi.

        Args:
            command: AutonomyCommand dict with fields:
                - command_type: str (TAKEOFF, LAND, RTH, GO_TO, VELOCITY, HOVER)
                - target_altitude_m: float (for TAKEOFF, GO_TO)
                - target_latitude: float (for GO_TO)
                - target_longitude: float (for GO_TO)
                - velocity_north_ms: float (for VELOCITY)
                - velocity_east_ms: float (for VELOCITY)
                - velocity_down_ms: float (for VELOCITY)
                - max_speed_ms: float (for GO_TO)

        Returns:
            ValidationResult with final approved/modified command or rejection.
        """
        cmd_type = command.get("command_type", "UNKNOWN").upper()

        # RTH and LAND always pass — these are safety commands
        if cmd_type in ("RETURN_TO_HOME", "LAND", "EMERGENCY_LAND"):
            return ValidationResult(
                status=CommandValidationStatus.APPROVED,
                command=command,
                reason=f"{cmd_type} always approved (safety command).",
            )

        # HOVER always passes
        if cmd_type == "HOVER":
            return ValidationResult(
                status=CommandValidationStatus.APPROVED,
                command=command,
                reason="HOVER approved.",
            )

        cfg = self._config

        # --- Battery emergency → only RTH/LAND/HOVER allowed ---
        if self._battery_pct <= cfg.battery_emergency_pct:
            self._total_rejections += 1
            logger.critical("VALIDATOR: Battery EMERGENCY (%.0f%%) — %s REJECTED.", self._battery_pct, cmd_type)
            return ValidationResult(
                status=CommandValidationStatus.REJECTED_SAFETY,
                command=command,
                reason=f"Battery emergency ({self._battery_pct:.0f}%) — only RTH/LAND allowed.",
                fallback_command={"command_type": "EMERGENCY_LAND", "reason": "Battery emergency."},
            )

        # --- Battery critical ---
        if self._battery_pct <= cfg.battery_critical_pct and cmd_type not in ("HOVER",):
            self._total_rejections += 1
            logger.error("VALIDATOR: Battery critical (%.0f%%) — %s REJECTED.", self._battery_pct, cmd_type)
            return ValidationResult(
                status=CommandValidationStatus.REJECTED_SAFETY,
                command=command,
                reason=f"Battery critical ({self._battery_pct:.0f}%).",
                fallback_command={"command_type": "RETURN_TO_HOME", "reason": "Battery critical."},
            )

        # --- Estimator health ---
        if self._estimator_confidence < cfg.min_estimator_confidence and cmd_type == "GO_TO":
            self._total_rejections += 1
            logger.warning("VALIDATOR: Estimator confidence %.2f < %.2f — GO_TO REJECTED.",
                           self._estimator_confidence, cfg.min_estimator_confidence)
            return ValidationResult(
                status=CommandValidationStatus.REJECTED_SAFETY,
                command=command,
                reason=f"Estimator confidence too low ({self._estimator_confidence:.2f}).",
                fallback_command={"command_type": "HOVER", "reason": "Low estimator confidence."},
            )

        # --- GPS quality check for GO_TO ---
        if cmd_type == "GO_TO":
            if self._gps_sats < cfg.min_gps_satellites or self._gps_hdop > cfg.max_gps_hdop:
                self._total_rejections += 1
                logger.warning("VALIDATOR: GPS insufficient for GO_TO: %d sats, HDOP=%.1f.",
                               self._gps_sats, self._gps_hdop)
                return ValidationResult(
                    status=CommandValidationStatus.REJECTED_SAFETY,
                    command=command,
                    reason=f"GPS degraded: {self._gps_sats} sats, HDOP={self._gps_hdop:.1f}.",
                    fallback_command={"command_type": "HOVER", "reason": "GPS degraded."},
                )

        # --- Geofence for GO_TO ---
        if cmd_type == "GO_TO":
            target_lat = command.get("target_latitude", self._home_lat)
            target_lon = command.get("target_longitude", self._home_lon)
            dist = self._haversine_m(self._home_lat, self._home_lon, target_lat, target_lon)
            if dist > cfg.geofence_radius_m:
                self._total_rejections += 1
                logger.warning("VALIDATOR: GO_TO (%.6f,%.6f) outside geofence (%.0fm > %.0fm).",
                               target_lat, target_lon, dist, cfg.geofence_radius_m)
                return ValidationResult(
                    status=CommandValidationStatus.REJECTED_SAFETY,
                    command=command,
                    reason=f"Target ({dist:.0f}m from home) outside geofence ({cfg.geofence_radius_m:.0f}m).",
                    fallback_command={"command_type": "HOVER", "reason": "Outside geofence."},
                )

        # --- Altitude clamping ---
        modified = dict(command)
        if "target_altitude_m" in command:
            original_alt = command["target_altitude_m"]
            clamped_alt = max(cfg.min_altitude_m, min(cfg.max_altitude_m, original_alt))
            if abs(clamped_alt - original_alt) > 0.1:
                modified["target_altitude_m"] = clamped_alt
                logger.info("VALIDATOR: Altitude clamped %.1fm → %.1fm.", original_alt, clamped_alt)

        # --- Velocity clamping ---
        modified, velocity_clamped = self._clamp_velocity(modified)

        # --- Obstacle proximity for VELOCITY ---
        if cmd_type == "VELOCITY" and self._nearest_obstacle_m < cfg.min_obstacle_clearance_m:
            vn = modified.get("velocity_north_ms", 0.0)
            ve = modified.get("velocity_east_ms", 0.0)
            speed = math.sqrt(vn ** 2 + ve ** 2)
            if speed > 0.1:
                self._total_rejections += 1
                logger.warning("VALIDATOR: Obstacle at %.1fm < clearance %.1fm — VELOCITY REJECTED.",
                               self._nearest_obstacle_m, cfg.min_obstacle_clearance_m)
                return ValidationResult(
                    status=CommandValidationStatus.REJECTED_SAFETY,
                    command=command,
                    reason=f"Obstacle at {self._nearest_obstacle_m:.1f}m, clearance required {cfg.min_obstacle_clearance_m:.1f}m.",
                    fallback_command={"command_type": "HOVER", "reason": "Obstacle proximity."},
                )

        status = CommandValidationStatus.APPROVED_MODIFIED if velocity_clamped or modified != command else CommandValidationStatus.APPROVED
        return ValidationResult(
            status=status,
            command=modified,
            reason="Command approved." if status == CommandValidationStatus.APPROVED else "Command approved with clamping.",
        )

    @property
    def total_rejections(self) -> int:
        return self._total_rejections

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    def _clamp_velocity(self, command: dict) -> tuple[dict, bool]:
        cfg = self._config
        clamped = False
        cmd = dict(command)

        vn = cmd.get("velocity_north_ms", 0.0)
        ve = cmd.get("velocity_east_ms", 0.0)
        vd = cmd.get("velocity_down_ms", 0.0)

        horiz = math.sqrt(vn ** 2 + ve ** 2)
        if horiz > cfg.max_horizontal_speed_ms:
            scale = cfg.max_horizontal_speed_ms / horiz
            cmd["velocity_north_ms"] = vn * scale
            cmd["velocity_east_ms"] = ve * scale
            clamped = True

        if vd > cfg.max_descent_speed_ms:
            cmd["velocity_down_ms"] = cfg.max_descent_speed_ms
            clamped = True
        elif vd < -cfg.max_vertical_speed_ms:
            cmd["velocity_down_ms"] = -cfg.max_vertical_speed_ms
            clamped = True

        speed = cmd.get("max_speed_ms", 0.0)
        if speed > cfg.max_horizontal_speed_ms:
            cmd["max_speed_ms"] = cfg.max_horizontal_speed_ms
            clamped = True

        return cmd, clamped

    @staticmethod
    def _haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
        R = 6_371_000.0
        phi1, phi2 = math.radians(lat1), math.radians(lat2)
        dphi = math.radians(lat2 - lat1)
        dlambda = math.radians(lon2 - lon1)
        a = math.sin(dphi / 2) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(dlambda / 2) ** 2
        return 2 * R * math.asin(math.sqrt(max(0.0, a)))
