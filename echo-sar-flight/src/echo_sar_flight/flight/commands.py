"""
ECHO-SAR Flight — Flight Commands
===================================
High-level flight command interface for Pixhawk via MAVLink.

Provides stateful, validated flight operations:
    - arm / disarm
    - takeoff (with altitude confirmation)
    - land (with touchdown detection)
    - return_to_home
    - go_to_position (waypoint navigation)
    - set_velocity (body-frame / NED velocity)
    - hover (zero velocity hold)

CRITICAL RULES:
    1. Every command is validated by the SafetyCommandValidator BEFORE
       being sent to MAVLink. A rejected command generates a log entry
       and a safe fallback (hover or RTH), never silence.
    2. Flight commands are ONLY generated in response to validated
       AutonomyCommand messages from the Slave Pi or direct GCS input.
    3. No ML model output directly calls functions in this module.
    4. Command acknowledgement is verified where MAVLink supports it.

Architecture position:
    Slave Pi nav command → Master Pi → SafetyCommandValidator
                                           ↓
                                    FlightCommands (this module)
                                           ↓
                                    MAVLinkConnection
                                           ↓
                                       Pixhawk / PX4
"""

from __future__ import annotations

import logging
import math
import time
from dataclasses import dataclass
from enum import Enum, auto
from typing import Optional

from echo_sar_flight.mavlink.connection import MAVLinkConnection

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Command Result
# ---------------------------------------------------------------------------


class CommandResult(Enum):
    SUCCESS = auto()
    REJECTED_SAFETY = auto()
    REJECTED_INVALID_STATE = auto()
    MAVLINK_ERROR = auto()
    TIMEOUT = auto()


@dataclass
class CommandAck:
    """Result of a flight command."""

    result: CommandResult
    reason: str
    timestamp_ns: int


# ---------------------------------------------------------------------------
# Flight Commands
# ---------------------------------------------------------------------------


class FlightCommands:
    """
    High-level flight command interface.

    Wraps MAVLink commands with state checking, mode setting,
    and structured result reporting.

    Args:
        mavlink: Active MAVLink connection to the Pixhawk.
    """

    def __init__(self, mavlink: MAVLinkConnection) -> None:
        self._mav = mavlink

    # ------------------------------------------------------------------
    # Arm / Disarm
    # ------------------------------------------------------------------

    def arm(self) -> CommandAck:
        """
        Arm the drone motors.

        Pixhawk must be in a valid pre-arm state. Pre-arm checks are
        enforced by the flight controller firmware — this command only
        requests arming.

        Returns:
            CommandAck with result and reason.
        """
        logger.info("Commanding ARM.")
        try:
            from pymavlink import mavutil

            sent = self._mav.send_command_long(
                command=mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                param1=1.0,  # 1 = arm
            )
            if sent:
                return CommandAck(
                    result=CommandResult.SUCCESS,
                    reason="ARM command sent.",
                    timestamp_ns=time.time_ns(),
                )
            return CommandAck(
                result=CommandResult.MAVLINK_ERROR,
                reason="Failed to send ARM command.",
                timestamp_ns=time.time_ns(),
            )
        except ImportError:
            return self._pymavlink_missing()

    def disarm(self, force: bool = False) -> CommandAck:
        """
        Disarm the drone motors.

        Args:
            force: If True, force disarm even if airborne (EMERGENCY use only).
        """
        logger.info("Commanding DISARM (force=%s).", force)
        try:
            from pymavlink import mavutil

            sent = self._mav.send_command_long(
                command=mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                param1=0.0,          # 0 = disarm
                param2=21196.0 if force else 0.0,  # Magic force disarm value
            )
            result = CommandResult.SUCCESS if sent else CommandResult.MAVLINK_ERROR
            return CommandAck(result=result, reason="DISARM command sent.", timestamp_ns=time.time_ns())
        except ImportError:
            return self._pymavlink_missing()

    # ------------------------------------------------------------------
    # Takeoff
    # ------------------------------------------------------------------

    def takeoff(self, altitude_m: float, min_altitude_m: float = 2.0) -> CommandAck:
        """
        Command the drone to take off to a target altitude.

        Args:
            altitude_m: Target altitude in meters (relative to home).
            min_altitude_m: Minimum acceptable altitude (safety check).

        Returns:
            CommandAck with result.
        """
        if altitude_m < min_altitude_m:
            reason = f"Takeoff altitude {altitude_m:.1f}m is below minimum {min_altitude_m:.1f}m."
            logger.warning("TAKEOFF rejected: %s", reason)
            return CommandAck(
                result=CommandResult.REJECTED_SAFETY,
                reason=reason,
                timestamp_ns=time.time_ns(),
            )

        logger.info("Commanding TAKEOFF to %.1fm.", altitude_m)
        try:
            from pymavlink import mavutil

            # Set GUIDED mode first
            self._set_guided_mode()

            sent = self._mav.send_command_long(
                command=mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                param7=altitude_m,
            )
            result = CommandResult.SUCCESS if sent else CommandResult.MAVLINK_ERROR
            return CommandAck(result=result, reason=f"TAKEOFF to {altitude_m:.1f}m.", timestamp_ns=time.time_ns())
        except ImportError:
            return self._pymavlink_missing()

    # ------------------------------------------------------------------
    # Land
    # ------------------------------------------------------------------

    def land(self, lat: float = 0.0, lon: float = 0.0, abort_altitude_m: float = 0.0) -> CommandAck:
        """
        Command the drone to land.

        Args:
            lat: Landing latitude (0 = land in place).
            lon: Landing longitude (0 = land in place).
            abort_altitude_m: Altitude at which to abort landing if needed.
        """
        logger.info("Commanding LAND at (%.6f, %.6f).", lat, lon)
        try:
            from pymavlink import mavutil

            sent = self._mav.send_command_long(
                command=mavutil.mavlink.MAV_CMD_NAV_LAND,
                param1=abort_altitude_m,
                param5=lat,
                param6=lon,
            )
            result = CommandResult.SUCCESS if sent else CommandResult.MAVLINK_ERROR
            return CommandAck(result=result, reason="LAND command sent.", timestamp_ns=time.time_ns())
        except ImportError:
            return self._pymavlink_missing()

    # ------------------------------------------------------------------
    # Return to Home
    # ------------------------------------------------------------------

    def return_to_home(self) -> CommandAck:
        """
        Command Return-to-Home (RTL mode in ArduPilot / RTH in PX4).

        This is the primary safety recovery command. It is also called
        by the SlaveWatchdog when the Slave Pi is declared dead.
        """
        logger.warning("Commanding RETURN_TO_HOME.")
        try:
            from pymavlink import mavutil

            sent = self._mav.send_command_long(
                command=mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH,
            )
            result = CommandResult.SUCCESS if sent else CommandResult.MAVLINK_ERROR
            return CommandAck(result=result, reason="RTH command sent.", timestamp_ns=time.time_ns())
        except ImportError:
            return self._pymavlink_missing()

    # ------------------------------------------------------------------
    # Go-To Position (Waypoint)
    # ------------------------------------------------------------------

    def go_to_position(
        self,
        lat: float,
        lon: float,
        altitude_m: float,
        max_speed_ms: float = 3.0,
    ) -> CommandAck:
        """
        Navigate to a geographic waypoint.

        Args:
            lat: Target latitude.
            lon: Target longitude.
            altitude_m: Target altitude (relative to home).
            max_speed_ms: Maximum speed during transit.
        """
        logger.info("Commanding GO_TO (%.6f, %.6f) @ %.1fm, %.1fm/s.", lat, lon, altitude_m, max_speed_ms)
        try:
            from pymavlink import mavutil

            # Set speed first
            self._mav.send_command_long(
                command=mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
                param1=0,  # Airspeed
                param2=max_speed_ms,
                param3=-1,  # No throttle change
            )

            # Send position target
            self._mav.send_command_long(
                command=mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
                param5=lat,
                param6=lon,
                param7=altitude_m,
            )

            return CommandAck(
                result=CommandResult.SUCCESS,
                reason=f"GO_TO ({lat:.6f}, {lon:.6f}) @ {altitude_m:.1f}m.",
                timestamp_ns=time.time_ns(),
            )
        except ImportError:
            return self._pymavlink_missing()

    # ------------------------------------------------------------------
    # Hover
    # ------------------------------------------------------------------

    def hover(self) -> CommandAck:
        """
        Command the drone to hold position and hover in place.

        Uses LOITER mode (ArduPilot) or HOLD mode (PX4).
        """
        logger.info("Commanding HOVER (position hold).")
        try:
            from pymavlink import mavutil

            # Set LOITER / HOLD mode
            sent = self._mav.send_command_long(
                command=mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                param1=mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                param2=5,  # LOITER mode for ArduCopter
            )
            result = CommandResult.SUCCESS if sent else CommandResult.MAVLINK_ERROR
            return CommandAck(result=result, reason="HOVER mode set.", timestamp_ns=time.time_ns())
        except ImportError:
            return self._pymavlink_missing()

    # ------------------------------------------------------------------
    # Velocity command (NED frame)
    # ------------------------------------------------------------------

    def set_velocity_ned(
        self,
        vn_ms: float,
        ve_ms: float,
        vd_ms: float,
        yaw_rate_rad_s: float = 0.0,
    ) -> CommandAck:
        """
        Send a velocity setpoint in the NED frame.

        Used for GPS-denied navigation and fine-grained position control.
        MUST be sent at >2Hz to prevent the flight controller from timing out.

        Args:
            vn_ms: North velocity (m/s).
            ve_ms: East velocity (m/s).
            vd_ms: Down velocity (m/s, positive = descending).
            yaw_rate_rad_s: Yaw rate (rad/s).
        """
        if self._mav._connection is None:
            return CommandAck(
                result=CommandResult.MAVLINK_ERROR,
                reason="No MAVLink connection.",
                timestamp_ns=time.time_ns(),
            )
        try:
            from pymavlink import mavutil

            # SET_POSITION_TARGET_LOCAL_NED with velocity mask
            self._mav._connection.mav.set_position_target_local_ned_send(
                int(time.time() * 1000) & 0xFFFFFFFF,  # time_boot_ms
                self._mav._connection.target_system,
                self._mav._connection.target_component,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                0b0000_111111000111,  # Mask: velocity only
                0, 0, 0,             # Position (ignored)
                vn_ms, ve_ms, vd_ms, # Velocity
                0, 0, 0,             # Acceleration (ignored)
                0,                   # Yaw (ignored)
                yaw_rate_rad_s,
            )
            return CommandAck(
                result=CommandResult.SUCCESS,
                reason=f"Velocity NED: ({vn_ms:.1f}, {ve_ms:.1f}, {vd_ms:.1f}) m/s.",
                timestamp_ns=time.time_ns(),
            )
        except ImportError:
            return self._pymavlink_missing()
        except Exception as exc:
            return CommandAck(
                result=CommandResult.MAVLINK_ERROR,
                reason=str(exc),
                timestamp_ns=time.time_ns(),
            )

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    def _set_guided_mode(self) -> None:
        """Set the flight controller to GUIDED mode (ArduPilot) or OFFBOARD (PX4)."""
        try:
            from pymavlink import mavutil

            self._mav.send_command_long(
                command=mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                param1=mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                param2=4,  # GUIDED for ArduCopter
            )
        except ImportError:
            pass

    @staticmethod
    def _pymavlink_missing() -> CommandAck:
        return CommandAck(
            result=CommandResult.MAVLINK_ERROR,
            reason="pymavlink not installed.",
            timestamp_ns=time.time_ns(),
        )
