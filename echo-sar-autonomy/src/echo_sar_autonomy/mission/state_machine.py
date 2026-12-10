"""
ECHO-SAR Autonomy — Mission State Machine
==========================================
Manages the mission lifecycle through explicit, logged state transitions.

States:
    INITIALIZATION → TAKEOFF → SEARCH → SURVIVOR_INVESTIGATION
    → HAZARD_INVESTIGATION → GPS_DENIED_NAVIGATION
    → COMMUNICATION_DEGRADED → RETURN_TO_HOME → EMERGENCY → LANDING

Design Principles:
    - All state transitions must be explicit and logged.
    - The state machine does NOT directly control hardware.
    - Safety-critical transitions (EMERGENCY, RETURN_TO_HOME) can be
      triggered from any state.
    - The Mission Manager generates AutonomyCommand messages consumed
      by the Flight layer (via its safety validator).
    - ML model outputs must NEVER trigger state transitions directly.
      Only structured Intelligence events (SurvivorDetection, etc.) do.

Architecture position:
    Intelligence Events / Flight Telemetry
        ↓
    Mission State Machine (this module)
        ↓
    Search Planner / Navigation / Investigation
        ↓
    Safety Validator
        ↓
    AutonomyCommand → Flight Layer
"""

from __future__ import annotations

import logging
import time
from enum import Enum, auto
from typing import Callable, Optional

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Mission States
# ---------------------------------------------------------------------------


class MissionState(Enum):
    """
    Explicit mission states for the ECHO-SAR autonomous system.

    Transitions must be based on mission conditions, sensor status,
    safety conditions, and system state — never arbitrary.
    """

    INITIALIZATION = auto()
    TAKEOFF = auto()
    SEARCH = auto()
    SURVIVOR_INVESTIGATION = auto()
    HAZARD_INVESTIGATION = auto()
    GPS_DENIED_NAVIGATION = auto()
    COMMUNICATION_DEGRADED = auto()
    RETURN_TO_HOME = auto()
    EMERGENCY = auto()
    LANDING = auto()
    COMPLETED = auto()
    ABORTED = auto()


# ---------------------------------------------------------------------------
# Transition Event
# ---------------------------------------------------------------------------


class TransitionEvent(Enum):
    """Events that trigger state transitions."""

    MISSION_STARTED = auto()
    TAKEOFF_COMPLETE = auto()
    SEARCH_STARTED = auto()
    SURVIVOR_DETECTED = auto()
    INVESTIGATION_COMPLETE = auto()
    HAZARD_DETECTED = auto()
    HAZARD_INVESTIGATION_COMPLETE = auto()
    GPS_DEGRADED = auto()
    GPS_RECOVERED = auto()
    COMMUNICATION_DEGRADED = auto()
    COMMUNICATION_RESTORED = auto()
    BATTERY_LOW = auto()
    BATTERY_CRITICAL = auto()
    RETURN_TO_HOME_COMMANDED = auto()
    SEARCH_COMPLETE = auto()
    LANDING_COMPLETE = auto()
    EMERGENCY_TRIGGERED = auto()
    MISSION_ABORTED = auto()


# ---------------------------------------------------------------------------
# State Transition Record
# ---------------------------------------------------------------------------


from dataclasses import dataclass


@dataclass
class StateTransitionRecord:
    """
    An immutable record of a state transition for logging and analysis.

    Attributes:
        from_state: The state before transition.
        to_state: The state after transition.
        event: The event that triggered the transition.
        reason: Human-readable explanation for the transition.
        timestamp_ns: UNIX timestamp in nanoseconds.
    """

    from_state: MissionState
    to_state: MissionState
    event: TransitionEvent
    reason: str
    timestamp_ns: int


# ---------------------------------------------------------------------------
# Mission State Machine
# ---------------------------------------------------------------------------


class MissionStateMachine:
    """
    Manages the ECHO-SAR mission lifecycle.

    The state machine enforces valid transitions, logs all transitions,
    and invokes registered callbacks when states change.

    Only one mission state is active at any time. Emergency and
    Return-to-Home transitions can be triggered from any state.

    Args:
        on_state_change: Optional callback invoked after each transition
            with the StateTransitionRecord.
    """

    # Valid transitions: from_state → set of reachable states
    VALID_TRANSITIONS: dict[MissionState, set[MissionState]] = {
        MissionState.INITIALIZATION: {
            MissionState.TAKEOFF,
            MissionState.ABORTED,
            MissionState.EMERGENCY,
        },
        MissionState.TAKEOFF: {
            MissionState.SEARCH,
            MissionState.RETURN_TO_HOME,
            MissionState.EMERGENCY,
            MissionState.LANDING,
        },
        MissionState.SEARCH: {
            MissionState.SURVIVOR_INVESTIGATION,
            MissionState.HAZARD_INVESTIGATION,
            MissionState.GPS_DENIED_NAVIGATION,
            MissionState.COMMUNICATION_DEGRADED,
            MissionState.RETURN_TO_HOME,
            MissionState.EMERGENCY,
            MissionState.COMPLETED,
        },
        MissionState.SURVIVOR_INVESTIGATION: {
            MissionState.SEARCH,
            MissionState.GPS_DENIED_NAVIGATION,
            MissionState.COMMUNICATION_DEGRADED,
            MissionState.RETURN_TO_HOME,
            MissionState.EMERGENCY,
        },
        MissionState.HAZARD_INVESTIGATION: {
            MissionState.SEARCH,
            MissionState.RETURN_TO_HOME,
            MissionState.EMERGENCY,
        },
        MissionState.GPS_DENIED_NAVIGATION: {
            MissionState.SEARCH,
            MissionState.SURVIVOR_INVESTIGATION,
            MissionState.RETURN_TO_HOME,
            MissionState.EMERGENCY,
        },
        MissionState.COMMUNICATION_DEGRADED: {
            MissionState.SEARCH,
            MissionState.SURVIVOR_INVESTIGATION,
            MissionState.RETURN_TO_HOME,
            MissionState.EMERGENCY,
        },
        MissionState.RETURN_TO_HOME: {
            MissionState.LANDING,
            MissionState.EMERGENCY,
        },
        MissionState.EMERGENCY: {
            MissionState.LANDING,
        },
        MissionState.LANDING: {
            MissionState.COMPLETED,
        },
        MissionState.COMPLETED: set(),
        MissionState.ABORTED: set(),
    }

    def __init__(
        self,
        on_state_change: Optional[Callable[[StateTransitionRecord], None]] = None,
    ) -> None:
        self._state = MissionState.INITIALIZATION
        self._history: list[StateTransitionRecord] = []
        self._on_state_change = on_state_change
        self._mission_id: str = ""

        logger.info("MissionStateMachine initialized in state: %s", self._state.name)

    @property
    def state(self) -> MissionState:
        """Current mission state."""
        return self._state

    @property
    def history(self) -> list[StateTransitionRecord]:
        """Immutable view of all recorded state transitions."""
        return list(self._history)

    def transition(
        self,
        event: TransitionEvent,
        target_state: MissionState,
        reason: str = "",
    ) -> bool:
        """
        Attempt a state transition.

        Args:
            event: The event triggering this transition.
            target_state: The desired next state.
            reason: Human-readable explanation (logged and published).

        Returns:
            True if the transition was accepted, False if rejected.
        """
        current = self._state

        # Emergency and Return-to-Home are always permitted from any state
        always_permitted = {
            MissionState.EMERGENCY,
            MissionState.RETURN_TO_HOME,
        }

        if target_state not in always_permitted:
            if target_state not in self.VALID_TRANSITIONS.get(current, set()):
                logger.warning(
                    "Rejected state transition: %s → %s (event=%s). Not a valid transition.",
                    current.name,
                    target_state.name,
                    event.name,
                )
                return False

        record = StateTransitionRecord(
            from_state=current,
            to_state=target_state,
            event=event,
            reason=reason,
            timestamp_ns=time.time_ns(),
        )
        self._history.append(record)
        self._state = target_state

        logger.info(
            "State transition: %s → %s (event=%s, reason=%s)",
            current.name,
            target_state.name,
            event.name,
            reason or "(no reason given)",
        )

        if self._on_state_change is not None:
            try:
                self._on_state_change(record)
            except Exception as exc:  # noqa: BLE001
                logger.error("on_state_change callback raised an exception: %s", exc)

        return True

    def trigger_emergency(self, reason: str) -> None:
        """
        Immediately transition to EMERGENCY state.
        This can be called from any state and will always succeed.

        Args:
            reason: Human-readable explanation of the emergency.
        """
        logger.critical("EMERGENCY TRIGGERED: %s", reason)
        self.transition(
            event=TransitionEvent.EMERGENCY_TRIGGERED,
            target_state=MissionState.EMERGENCY,
            reason=reason,
        )

    def trigger_return_to_home(self, reason: str) -> None:
        """
        Initiate Return-to-Home from any state.

        Args:
            reason: Human-readable explanation.
        """
        logger.warning("Return-to-Home triggered: %s", reason)
        self.transition(
            event=TransitionEvent.RETURN_TO_HOME_COMMANDED,
            target_state=MissionState.RETURN_TO_HOME,
            reason=reason,
        )

    def is_terminal(self) -> bool:
        """Return True if the mission has reached a terminal state."""
        return self._state in {MissionState.COMPLETED, MissionState.ABORTED}
