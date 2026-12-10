"""
ECHO-SAR Mission Data Logger
==============================
Records all mission data to structured JSON log files for
post-mission analysis, search area reporting, and after-action review.

Recorded data:
    - Flight telemetry (position, battery, mode) @ 1 Hz
    - All survivor detections (timestamp, position, confidence, evidence)
    - All hazard detections
    - All flood region mappings
    - Mission state transitions
    - System health reports
    - Semantic map snapshots (compressed NumPy arrays)

Output:
    /var/log/echo-sar/missions/<mission_id>/
        telemetry.jsonl          — Line-delimited JSON telemetry log
        detections.json          — All survivor/hazard detections
        state_transitions.json   — Mission state history
        health_log.jsonl         — System health over time
        semantic_map.npz         — Final semantic map (compressed)
        mission_summary.json     — Post-mission summary report

Usage:
    logger = MissionDataLogger(mission_id="mission_20241010_001")
    logger.start()
    logger.log_telemetry({...})
    logger.log_survivor_detection({...})
    logger.stop()  # Writes summary on stop
"""

from __future__ import annotations

import gzip
import json
import logging
import os
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Any, Optional

import numpy as np

logger = logging.getLogger(__name__)

_MISSION_LOG_BASE = Path("/var/log/echo-sar/missions")


class MissionDataLogger:
    """
    Records all mission data to structured files for post-mission analysis.

    Args:
        mission_id: Unique identifier for this mission sortie.
        base_path: Root directory for mission logs. Defaults to /var/log/echo-sar/missions.
    """

    def __init__(
        self,
        mission_id: str,
        base_path: Optional[Path] = None,
    ) -> None:
        self._mission_id = mission_id
        self._base_path = (base_path or _MISSION_LOG_BASE) / mission_id
        self._base_path.mkdir(parents=True, exist_ok=True)

        self._lock = threading.Lock()
        self._running = False
        self._start_time: Optional[float] = None

        # Counters
        self._telemetry_count = 0
        self._survivor_count = 0
        self._hazard_count = 0
        self._state_transitions: list[dict] = []
        self._survivor_detections: list[dict] = []
        self._hazard_detections: list[dict] = []
        self._semantic_map_snapshot: Optional[Any] = None

        # File handles (opened on start)
        self._telemetry_file = None
        self._health_file = None

        logger.info("MissionDataLogger initialized. Mission: %s, Path: %s",
                    mission_id, self._base_path)

    def start(self) -> None:
        """Open log files and begin recording."""
        self._start_time = time.time()
        self._running = True
        self._telemetry_file = open(self._base_path / "telemetry.jsonl", "w")
        self._health_file = open(self._base_path / "health_log.jsonl", "w")

        # Write mission header
        with open(self._base_path / "mission_header.json", "w") as f:
            json.dump({
                "mission_id": self._mission_id,
                "start_time_utc": datetime.utcfromtimestamp(self._start_time).isoformat(),
                "start_time_unix": self._start_time,
            }, f, indent=2)

        logger.info("Mission data logging started: %s", self._base_path)

    def stop(self) -> None:
        """Close files and write final summary report."""
        self._running = False
        duration_s = time.time() - (self._start_time or time.time())

        # Close streaming files
        if self._telemetry_file:
            self._telemetry_file.close()
        if self._health_file:
            self._health_file.close()

        # Write detections JSON
        with open(self._base_path / "detections.json", "w") as f:
            json.dump({
                "survivors": self._survivor_detections,
                "hazards": self._hazard_detections,
            }, f, indent=2)

        # Write state transitions
        with open(self._base_path / "state_transitions.json", "w") as f:
            json.dump(self._state_transitions, f, indent=2)

        # Write mission summary
        with open(self._base_path / "mission_summary.json", "w") as f:
            json.dump({
                "mission_id": self._mission_id,
                "start_time_utc": datetime.utcfromtimestamp(self._start_time or 0).isoformat(),
                "duration_seconds": round(duration_s, 1),
                "duration_human": self._format_duration(duration_s),
                "telemetry_records": self._telemetry_count,
                "survivors_detected": self._survivor_count,
                "hazards_detected": self._hazard_count,
                "state_transitions": len(self._state_transitions),
                "log_path": str(self._base_path),
            }, f, indent=2)

        # Save semantic map if available
        if self._semantic_map_snapshot is not None:
            np.savez_compressed(
                self._base_path / "semantic_map.npz",
                **self._semantic_map_snapshot,
            )
            logger.info("Semantic map saved to %s/semantic_map.npz", self._base_path)

        logger.info(
            "Mission logging stopped. Duration: %s. Survivors: %d. Hazards: %d. Path: %s",
            self._format_duration(duration_s),
            self._survivor_count, self._hazard_count, self._base_path,
        )

    # ------------------------------------------------------------------
    # Public log methods
    # ------------------------------------------------------------------

    def log_telemetry(self, telemetry: dict) -> None:
        """Log a telemetry record (call at ~1Hz)."""
        if not self._running or self._telemetry_file is None:
            return
        record = {"ts": time.time(), **telemetry}
        with self._lock:
            self._telemetry_file.write(json.dumps(record) + "\n")
            self._telemetry_count += 1

    def log_survivor_detection(self, detection: dict) -> None:
        """Log a survivor detection event."""
        logger.info("MISSION LOG: Survivor detection recorded.")
        record = {"ts": time.time(), "log_index": self._survivor_count, **detection}
        with self._lock:
            self._survivor_detections.append(record)
            self._survivor_count += 1

    def log_hazard_detection(self, detection: dict) -> None:
        """Log a hazard detection event."""
        record = {"ts": time.time(), "log_index": self._hazard_count, **detection}
        with self._lock:
            self._hazard_detections.append(record)
            self._hazard_count += 1

    def log_state_transition(self, from_state: str, to_state: str, reason: str) -> None:
        """Log a mission state transition."""
        record = {
            "ts": time.time(),
            "elapsed_s": round(time.time() - (self._start_time or time.time()), 1),
            "from": from_state,
            "to": to_state,
            "reason": reason,
        }
        with self._lock:
            self._state_transitions.append(record)

    def log_health_report(self, report: dict) -> None:
        """Log a system health report."""
        if not self._running or self._health_file is None:
            return
        record = {"ts": time.time(), **report}
        with self._lock:
            self._health_file.write(json.dumps(record) + "\n")

    def save_semantic_map(self, layers: dict[str, np.ndarray]) -> None:
        """Save current semantic map layer arrays (called on mission end)."""
        with self._lock:
            self._semantic_map_snapshot = {k: v.copy() for k, v in layers.items()}

    @property
    def mission_path(self) -> Path:
        return self._base_path

    @staticmethod
    def _format_duration(seconds: float) -> str:
        m, s = divmod(int(seconds), 60)
        h, m = divmod(m, 60)
        return f"{h:02d}h{m:02d}m{s:02d}s"
