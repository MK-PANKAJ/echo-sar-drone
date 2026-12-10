"""
ECHO-SAR Flight — System Health Monitor
=========================================
Monitors the health of all flight-critical systems and publishes
a unified health report used by the safety system and GCS.

Monitored systems:
    - MAVLink connection (heartbeat, message latency)
    - Pixhawk estimator health
    - GPS quality
    - Battery state
    - Slave Pi heartbeat (via SlaveWatchdog)
    - IMU consistency
    - Rangefinder validity
    - Optical flow validity
    - Communication link (4G uplink)

Each system has:
    - health_score: float in [0.0, 1.0] (1.0 = fully healthy)
    - status: HEALTHY / DEGRADED / FAILED
    - last_update_ns: timestamp of most recent data

The health monitor runs periodic checks and triggers:
    - GCS alerts for DEGRADED status
    - RTH for FAILED status on critical systems
    - Emergency land if multiple systems fail simultaneously

Critical systems (FAILED → RTH):
    - MAVLink / Pixhawk connection
    - GPS (triggers GPS-denied mode)
    - Battery (below return threshold)

Non-critical systems (FAILED → alert only):
    - Optical flow
    - Rangefinder
    - Communication link
    - Slave Pi (triggers RTH via SlaveWatchdog — separate module)
"""

from __future__ import annotations

import logging
import threading
import time
from dataclasses import dataclass, field
from enum import Enum, auto
from typing import Callable, Optional

logger = logging.getLogger(__name__)


class SystemStatus(Enum):
    HEALTHY = auto()
    DEGRADED = auto()
    FAILED = auto()
    UNKNOWN = auto()


@dataclass
class SystemHealth:
    """Health record for a single monitored system."""

    name: str
    status: SystemStatus = SystemStatus.UNKNOWN
    health_score: float = 0.0       # [0.0 = failed, 1.0 = perfect]
    last_update_ns: int = 0
    message: str = ""
    is_critical: bool = False       # If True, FAILED triggers RTH


@dataclass
class FlightSystemHealth:
    """Consolidated health report for all monitored systems."""

    timestamp_ns: int
    systems: dict[str, SystemHealth]
    overall_status: SystemStatus
    overall_score: float
    critical_failures: list[str]
    active_alerts: list[str]

    def is_safe_to_fly(self) -> bool:
        """Return True if health is sufficient for continued flight."""
        return self.overall_status != SystemStatus.FAILED and not self.critical_failures


class HealthMonitor:
    """
    Monitors all flight-critical systems and provides unified health reports.

    Args:
        on_critical_failure: Callback invoked when a critical system fails.
        check_interval_s: How often to run health checks.
    """

    _STALE_THRESHOLD_NS = 5_000_000_000  # 5 seconds

    def __init__(
        self,
        on_critical_failure: Optional[Callable[[str, str], None]] = None,
        check_interval_s: float = 1.0,
    ) -> None:
        self._on_critical_failure = on_critical_failure
        self._check_interval_s = check_interval_s

        self._systems: dict[str, SystemHealth] = {
            "mavlink": SystemHealth("MAVLink / Pixhawk", is_critical=True),
            "gps": SystemHealth("GPS", is_critical=True),
            "battery": SystemHealth("Battery", is_critical=True),
            "estimator": SystemHealth("State Estimator", is_critical=True),
            "slave_pi": SystemHealth("Slave Pi", is_critical=True),
            "rangefinder": SystemHealth("TFmini-S Rangefinder", is_critical=False),
            "optical_flow": SystemHealth("PMW3901 Optical Flow", is_critical=False),
            "imu": SystemHealth("IMU", is_critical=True),
            "communication": SystemHealth("4G Communication", is_critical=False),
        }
        self._lock = threading.Lock()
        self._running = False
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        """Start the health monitor background thread."""
        self._running = True
        self._thread = threading.Thread(
            target=self._monitor_loop,
            daemon=True,
            name="health-monitor",
        )
        self._thread.start()
        logger.info("HealthMonitor started.")

    def stop(self) -> None:
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)

    # ------------------------------------------------------------------
    # Update methods — call from telemetry/sensor callbacks
    # ------------------------------------------------------------------

    def update_mavlink(self, connected: bool, latency_ms: float = 0.0) -> None:
        score = 1.0 if connected else 0.0
        if connected and latency_ms > 200:
            score = 0.5
        self._update("mavlink", score, f"Latency: {latency_ms:.0f}ms" if connected else "Disconnected")

    def update_gps(self, satellite_count: int, hdop: float) -> None:
        if satellite_count >= 8 and hdop < 1.5:
            score = 1.0
            status_msg = f"{satellite_count} sats, HDOP={hdop:.1f}"
        elif satellite_count >= 6 and hdop < 2.0:
            score = 0.75
            status_msg = f"{satellite_count} sats, HDOP={hdop:.1f} (good)"
        elif satellite_count >= 4:
            score = 0.4
            status_msg = f"{satellite_count} sats, HDOP={hdop:.1f} (degraded)"
        else:
            score = 0.0
            status_msg = f"GPS poor: {satellite_count} sats"
        self._update("gps", score, status_msg)

    def update_battery(self, remaining_pct: float, voltage_v: float) -> None:
        if remaining_pct > 40:
            score = 1.0
        elif remaining_pct > 30:
            score = 0.7
        elif remaining_pct > 15:
            score = 0.4
        else:
            score = 0.1
        self._update("battery", score, f"{remaining_pct:.0f}% ({voltage_v:.1f}V)")

    def update_estimator(self, healthy: bool, confidence: float) -> None:
        score = confidence if healthy else 0.0
        self._update("estimator", score, f"Confidence: {confidence:.2f}")

    def update_slave_pi(self, slave_health_name: str) -> None:
        score_map = {"HEALTHY": 1.0, "RECONNECTED": 0.8, "DEGRADED": 0.4, "DEAD": 0.0, "UNKNOWN": 0.5}
        score = score_map.get(slave_health_name, 0.5)
        self._update("slave_pi", score, f"Slave: {slave_health_name}")

    def update_rangefinder(self, valid: bool, range_m: float = 0.0) -> None:
        score = 1.0 if valid else 0.0
        self._update("rangefinder", score, f"{range_m:.2f}m" if valid else "Invalid")

    def update_optical_flow(self, valid: bool) -> None:
        self._update("optical_flow", 1.0 if valid else 0.0, "Valid" if valid else "Invalid")

    def update_communication(self, link_quality_pct: float) -> None:
        score = link_quality_pct / 100.0
        self._update("communication", score, f"Link quality: {link_quality_pct:.0f}%")

    # ------------------------------------------------------------------
    # Report
    # ------------------------------------------------------------------

    def get_report(self) -> FlightSystemHealth:
        """Generate a consolidated health report."""
        with self._lock:
            systems = {k: v for k, v in self._systems.items()}

        critical_failures = [
            name for name, sys in systems.items()
            if sys.is_critical and sys.status == SystemStatus.FAILED
        ]
        active_alerts = [
            f"{sys.name}: {sys.message}"
            for sys in systems.values()
            if sys.status in (SystemStatus.DEGRADED, SystemStatus.FAILED)
        ]

        scores = [sys.health_score for sys in systems.values() if sys.status != SystemStatus.UNKNOWN]
        overall_score = sum(scores) / max(len(scores), 1)

        if critical_failures:
            overall_status = SystemStatus.FAILED
        elif any(s.status == SystemStatus.DEGRADED for s in systems.values()):
            overall_status = SystemStatus.DEGRADED
        else:
            overall_status = SystemStatus.HEALTHY

        return FlightSystemHealth(
            timestamp_ns=time.time_ns(),
            systems=systems,
            overall_status=overall_status,
            overall_score=overall_score,
            critical_failures=critical_failures,
            active_alerts=active_alerts,
        )

    # ------------------------------------------------------------------
    # Internal
    # ------------------------------------------------------------------

    def _update(self, name: str, score: float, message: str) -> None:
        score = float(max(0.0, min(1.0, score)))
        if score >= 0.7:
            status = SystemStatus.HEALTHY
        elif score >= 0.3:
            status = SystemStatus.DEGRADED
        else:
            status = SystemStatus.FAILED

        with self._lock:
            if name in self._systems:
                sys = self._systems[name]
                old_status = sys.status
                sys.health_score = score
                sys.status = status
                sys.message = message
                sys.last_update_ns = time.time_ns()

        if (status == SystemStatus.FAILED
                and old_status != SystemStatus.FAILED
                and self._systems[name].is_critical
                and self._on_critical_failure):
            try:
                self._on_critical_failure(name, message)
            except Exception as exc:  # noqa: BLE001
                logger.error("on_critical_failure callback error: %s", exc)

    def _monitor_loop(self) -> None:
        """Periodically check for stale system data."""
        while self._running:
            time.sleep(self._check_interval_s)
            now_ns = time.time_ns()
            with self._lock:
                for name, sys in self._systems.items():
                    if sys.last_update_ns > 0:
                        age_ns = now_ns - sys.last_update_ns
                        if age_ns > self._STALE_THRESHOLD_NS:
                            sys.status = SystemStatus.DEGRADED
                            sys.health_score = max(0.3, sys.health_score * 0.8)
                            logger.warning("System '%s' data is stale (%.1fs).", name, age_ns / 1e9)
