"""
Tests for the Slave Watchdog.

Validates that the watchdog correctly detects Slave Pi failures
and triggers the RTH callback.
"""

import threading
import time
import pytest

from echo_sar_flight.companion.master_bridge import (
    InterPiConfig,
    SlaveHealthState,
    SlaveWatchdog,
)


def _fast_config(warn_s: float = 0.3, timeout_s: float = 0.6) -> InterPiConfig:
    """Return a fast-timeout config suitable for unit tests."""
    return InterPiConfig(
        slave_heartbeat_warn_s=warn_s,
        slave_heartbeat_timeout_s=timeout_s,
    )


class TestSlaveWatchdog:
    """Unit tests for the SlaveWatchdog."""

    def test_initial_state_is_unknown(self) -> None:
        wdog = SlaveWatchdog(config=_fast_config(), on_slave_dead=lambda: None)
        assert wdog.health_state == SlaveHealthState.UNKNOWN

    def test_heartbeat_sets_healthy(self) -> None:
        wdog = SlaveWatchdog(config=_fast_config(), on_slave_dead=lambda: None)
        wdog.start()
        wdog.record_heartbeat()
        assert wdog.health_state == SlaveHealthState.HEALTHY
        wdog.stop()

    def test_slave_dead_callback_triggered_on_timeout(self) -> None:
        """RTH callback must fire when no heartbeat arrives within timeout."""
        dead_event = threading.Event()

        config = _fast_config(warn_s=0.1, timeout_s=0.3)
        wdog = SlaveWatchdog(
            config=config,
            on_slave_dead=dead_event.set,
        )
        wdog.start()

        # Simulate initial heartbeat to start timer
        wdog.record_heartbeat()

        # Wait longer than timeout — no further heartbeats
        fired = dead_event.wait(timeout=1.5)

        wdog.stop()
        assert fired, "on_slave_dead callback was not triggered within expected time"
        assert wdog.health_state == SlaveHealthState.DEAD

    def test_slave_degraded_callback_triggered_before_dead(self) -> None:
        """Degraded callback fires between warn and timeout thresholds."""
        degraded_event = threading.Event()
        dead_event = threading.Event()

        config = _fast_config(warn_s=0.2, timeout_s=0.6)
        wdog = SlaveWatchdog(
            config=config,
            on_slave_dead=dead_event.set,
            on_slave_degraded=degraded_event.set,
        )
        wdog.start()
        wdog.record_heartbeat()

        # Wait past warn threshold but before dead threshold
        time.sleep(0.35)
        wdog.stop()

        assert degraded_event.is_set(), "Degraded callback not fired at warn threshold"

    def test_reconnect_after_dead_resets_state(self) -> None:
        """Watchdog recovers when heartbeats resume after being declared dead."""
        reconnected_event = threading.Event()

        config = _fast_config(warn_s=0.1, timeout_s=0.3)
        wdog = SlaveWatchdog(
            config=config,
            on_slave_dead=lambda: None,
            on_slave_reconnected=reconnected_event.set,
        )
        wdog.start()
        wdog.record_heartbeat()

        # Wait until dead
        time.sleep(0.6)
        assert wdog.health_state == SlaveHealthState.DEAD

        # Simulate reconnection
        wdog.record_heartbeat()
        time.sleep(0.04)

        wdog.stop()
        assert reconnected_event.is_set(), "on_slave_reconnected was not called"
        assert wdog.health_state == SlaveHealthState.HEALTHY

    def test_continuous_heartbeats_stay_healthy(self) -> None:
        """Continuous heartbeats keep the watchdog in HEALTHY state."""
        config = _fast_config(warn_s=0.2, timeout_s=0.5)
        wdog = SlaveWatchdog(config=config, on_slave_dead=lambda: None)
        wdog.start()

        # Send heartbeats every 100ms for 1 second (well within warning threshold)
        for _ in range(10):
            wdog.record_heartbeat()
            time.sleep(0.1)

        health = wdog.health_state
        wdog.stop()

        assert health == SlaveHealthState.HEALTHY, f"Expected HEALTHY, got {health.name}"
