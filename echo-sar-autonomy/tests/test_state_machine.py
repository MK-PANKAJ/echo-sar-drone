"""
Tests for the Mission State Machine.
"""

import pytest
from echo_sar_autonomy.mission.state_machine import (
    MissionState,
    MissionStateMachine,
    StateTransitionRecord,
    TransitionEvent,
)


class TestMissionStateMachine:
    """Unit tests for MissionStateMachine."""

    def test_initial_state_is_initialization(self) -> None:
        sm = MissionStateMachine()
        assert sm.state == MissionState.INITIALIZATION

    def test_valid_transition_succeeds(self) -> None:
        sm = MissionStateMachine()
        result = sm.transition(
            event=TransitionEvent.MISSION_STARTED,
            target_state=MissionState.TAKEOFF,
            reason="Mission start commanded.",
        )
        assert result is True
        assert sm.state == MissionState.TAKEOFF

    def test_invalid_transition_rejected(self) -> None:
        sm = MissionStateMachine()
        # Cannot jump from INITIALIZATION directly to SEARCH
        result = sm.transition(
            event=TransitionEvent.SEARCH_STARTED,
            target_state=MissionState.SEARCH,
            reason="Invalid jump.",
        )
        assert result is False
        assert sm.state == MissionState.INITIALIZATION

    def test_emergency_transition_always_permitted(self) -> None:
        """Emergency can be triggered from any state."""
        sm = MissionStateMachine()
        sm.transition(TransitionEvent.MISSION_STARTED, MissionState.TAKEOFF)
        sm.transition(TransitionEvent.TAKEOFF_COMPLETE, MissionState.SEARCH)

        sm.trigger_emergency("Battery critical.")
        assert sm.state == MissionState.EMERGENCY

    def test_return_to_home_always_permitted(self) -> None:
        """Return-to-Home can be triggered from any state."""
        sm = MissionStateMachine()
        sm.transition(TransitionEvent.MISSION_STARTED, MissionState.TAKEOFF)
        sm.transition(TransitionEvent.TAKEOFF_COMPLETE, MissionState.SEARCH)
        sm.transition(TransitionEvent.SURVIVOR_DETECTED, MissionState.SURVIVOR_INVESTIGATION)

        sm.trigger_return_to_home("Battery low.")
        assert sm.state == MissionState.RETURN_TO_HOME

    def test_all_transitions_are_logged(self) -> None:
        sm = MissionStateMachine()
        sm.transition(TransitionEvent.MISSION_STARTED, MissionState.TAKEOFF, "Test transition.")
        sm.trigger_emergency("Test emergency.")

        history = sm.history
        assert len(history) == 2
        assert history[0].from_state == MissionState.INITIALIZATION
        assert history[0].to_state == MissionState.TAKEOFF
        assert history[0].reason == "Test transition."
        assert history[1].to_state == MissionState.EMERGENCY

    def test_callback_invoked_on_transition(self) -> None:
        records: list[StateTransitionRecord] = []

        sm = MissionStateMachine(on_state_change=records.append)
        sm.transition(TransitionEvent.MISSION_STARTED, MissionState.TAKEOFF)

        assert len(records) == 1
        assert records[0].to_state == MissionState.TAKEOFF

    def test_terminal_states(self) -> None:
        sm = MissionStateMachine()
        assert not sm.is_terminal()

        sm.transition(TransitionEvent.MISSION_ABORTED, MissionState.ABORTED)
        assert sm.is_terminal()

    def test_full_mission_sequence(self) -> None:
        """Walk through a complete successful SAR mission sequence."""
        sm = MissionStateMachine()

        transitions = [
            (TransitionEvent.MISSION_STARTED, MissionState.TAKEOFF),
            (TransitionEvent.TAKEOFF_COMPLETE, MissionState.SEARCH),
            (TransitionEvent.SURVIVOR_DETECTED, MissionState.SURVIVOR_INVESTIGATION),
            (TransitionEvent.INVESTIGATION_COMPLETE, MissionState.SEARCH),
            (TransitionEvent.SEARCH_COMPLETE, MissionState.COMPLETED),
        ]

        for event, target in transitions:
            result = sm.transition(event, target)
            assert result is True, f"Transition to {target.name} failed unexpectedly"

        assert sm.state == MissionState.COMPLETED
        assert sm.is_terminal()
