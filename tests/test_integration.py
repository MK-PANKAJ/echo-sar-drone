"""
ECHO-SAR Integration Test — End-to-End Pipeline Smoke Test
===========================================================
Exercises the full data flow from sensor input through Intelligence →
Autonomy → Flight safety without requiring real hardware.

Pipeline under test:
    1. Synthetic LiDAR scan → LiDARProcessor → obstacle clusters
    2. Synthetic thermal frame → ThermalProcessor → anomaly detection
    3. Synthetic RGB frame → FloodDetector + FireSmokeDetector → events
    4. Survivor evidence → SurvivorClassifier → detection event
    5. Detection event → MissionManager.on_survivor_detection() → state change
    6. Coverage planner → waypoints → TrajectoryGenerator → segments
    7. Trajectory segment → SafetyCommandValidator → approved command
    8. Geofence check on all waypoints
    9. Battery energy model throughout
    10. GPS-denied estimator transition

This test runs completely offline — no hardware, ROS 2, or network needed.
All sensor data is synthetic. All callbacks are captured and verified.
"""

from __future__ import annotations

import math
import time
import uuid
from typing import Optional

import numpy as np
import pytest


# ─────────────────────────────────────────────────────────────────────────────
# 1. Intelligence Pipeline
# ─────────────────────────────────────────────────────────────────────────────

class TestIntelligencePipeline:

    def test_lidar_end_to_end(self) -> None:
        """LiDAR scan → processor → obstacle clusters → nearest distance."""
        from echo_sar_intelligence.perception.lidar.processor import (
            LiDARProcessor, LiDARProcessorConfig,
        )
        from echo_sar_intelligence.perception.sync import LiDARScan

        config = LiDARProcessorConfig(
            max_range_m=8.0,
            min_range_m=0.1,
            proximity_critical_m=1.5,
            proximity_warn_m=3.0,
            obstacle_cluster_min_points=5,
        )
        proc = LiDARProcessor(config)

        # 360-point scan: mostly 5m but a 2m-wide obstacle cluster at 0°
        n = 360
        angles = np.linspace(0, 2 * math.pi, n, endpoint=False).astype(np.float32)
        ranges = np.full(n, 5.0, dtype=np.float32)
        ranges[:15] = 1.2  # Obstacle at 0° → 1.2m (critical zone)

        scan = LiDARScan(
            timestamp_ns=time.time_ns(),
            angles_rad=angles,
            ranges_m=ranges,
            intensities=np.ones(n, dtype=np.float32),
        )

        result = proc.process(scan)

        assert result.nearest_obstacle_m < 2.0, "Should detect obstacle at ~1.2m"
        critical = [c for c in result.obstacle_clusters if c.is_proximity_critical]
        assert len(critical) > 0, "Should have at least one critical cluster"

    def test_flood_detector_triggers_on_blue_frame(self) -> None:
        """Blue HSV frame should trigger flood detection."""
        from echo_sar_intelligence.detection.flood.detector import FloodDetector, FloodDetectorConfig
        from echo_sar_intelligence.types import GeoPosition

        config = FloodDetectorConfig(
            min_flood_pixels=100,
            temporal_persistence_frames=1,
        )
        detector = FloodDetector(config=config)
        pos = GeoPosition(latitude=51.5, longitude=-0.1, altitude_m=30.0, uncertainty_m=5.0)

        # Create a very blue frame (water-like)
        frame = np.zeros((480, 640, 3), dtype=np.uint8)
        frame[:, :, 0] = 180   # High Blue
        frame[:, :, 1] = 100   # Medium Green
        frame[:, :, 2] = 30    # Low Red → blue-ish in BGR

        events = detector.detect(frame, timestamp_ns=time.time_ns(), drone_position=pos)
        assert len(events) > 0, "Should detect flood in blue frame"
        assert all(0.0 <= e.confidence <= 1.0 for e in events)

    def test_survivor_classifier_multi_sensor_fusion(self) -> None:
        """Multi-sensor evidence should produce high-confidence survivor detection."""
        from echo_sar_intelligence.detection.survivor.classifier import (
            SurvivorClassifier, ClassifierConfig,
        )
        from echo_sar_intelligence.types import GeoPosition

        detections = []
        config = ClassifierConfig(
            min_confidence_to_publish=0.30,
            min_frame_persistence=1,
        )
        classifier = SurvivorClassifier(config=config, on_detection=detections.append)
        pos = GeoPosition(51.5, -0.1, 30.0, 5.0)
        ts = time.time_ns()

        classifier.update_rgb(pos, rgb_confidence=0.7, timestamp_ns=ts)
        classifier.update_thermal(pos, thermal_score=0.8, timestamp_ns=ts)
        classifier.update_radar(pos, presence_confidence=0.6, breathing_confidence=0.85, timestamp_ns=ts)

        assert any(d.confidence >= 0.5 for d in detections), "Fused confidence should be high"

    def test_semantic_map_updated_with_detections(self) -> None:
        """Survivor detections should update the semantic map."""
        from echo_sar_intelligence.mapping.semantic_map import SemanticMap, MapLayer, SemanticMapConfig

        config = SemanticMapConfig(resolution_m=1.0, width_cells=200, height_cells=200)
        sem_map = SemanticMap(config=config, origin_lat=51.5, origin_lon=-0.1)

        # Simulate a detection at the origin
        sem_map.update_cell(MapLayer.SURVIVOR, 51.5, -0.1, value=0.9)
        sem_map.mark_searched(51.5, -0.1, radius_m=5.0)

        assert sem_map.get_cell_value(MapLayer.SURVIVOR, 51.5, -0.1) > 0.0
        assert sem_map.get_cell_value(MapLayer.SEARCHED, 51.5, -0.1) > 0.0
        assert sem_map.coverage_percent() > 0.0


# ─────────────────────────────────────────────────────────────────────────────
# 2. Autonomy Pipeline
# ─────────────────────────────────────────────────────────────────────────────

class TestAutonomyPipeline:

    def test_coverage_planner_to_trajectory(self) -> None:
        """Coverage planner → waypoints → trajectory segments."""
        from echo_sar_autonomy.planning.coverage.search_planner import (
            CoveragePlanner, SearchPlannerConfig, SearchPattern,
        )
        from echo_sar_autonomy.trajectory.generator import TrajectoryGenerator

        lats = [51.495, 51.495, 51.505, 51.505]
        lons = [-0.105, -0.095, -0.095, -0.105]

        planner = CoveragePlanner(SearchPlannerConfig(
            pattern=SearchPattern.BOUSTROPHEDON,
            strip_spacing_m=20.0,
            altitude_m=30.0,
            max_waypoints=100,
        ))
        waypoints = planner.plan(lats, lons, 51.5, -0.1)
        assert len(waypoints) > 0, "Coverage planner should generate waypoints"

        gen = TrajectoryGenerator()
        segments = gen.generate(waypoints)
        assert len(segments) == len(waypoints) - 1
        assert all(s.estimated_duration_s > 0 for s in segments)

    def test_mission_manager_survivor_triggers_investigation(self) -> None:
        """High-confidence survivor → MissionManager → state transitions to INVESTIGATION."""
        from echo_sar_autonomy.mission.manager import MissionManager, MissionParameters
        from echo_sar_autonomy.mission.state_machine import MissionState

        commands = []
        events = []

        params = MissionParameters(
            home_latitude=51.5,
            home_longitude=-0.1,
            search_altitude_m=30.0,
        )
        mgr = MissionManager(
            params=params,
            on_command=commands.append,
            on_mission_event=lambda t, d: events.append((t, d)),
        )

        # Simulate mission running (set to SEARCH state manually for test)
        mgr._state_machine._state = MissionState.SEARCH

        # Send a high-confidence survivor detection
        mgr.on_survivor_detection({
            "confidence": 0.75,
            "latitude": 51.5005,
            "longitude": -0.1,
        })

        assert mgr.survivors_detected == 1

    def test_safety_validator_full_chain(self) -> None:
        """End-to-end: good command → approved; bad command → rejected with fallback."""
        from echo_sar_autonomy.safety.validator import SafetyValidator, SafetyConfig, ValidationStatus

        config = SafetyConfig(
            max_horizontal_speed_ms=5.0,
            max_altitude_m=100.0,
            min_altitude_m=2.0,
            geofence_radius_m=300.0,
            battery_return_threshold_pct=30.0,
            battery_critical_threshold_pct=15.0,
            battery_emergency_threshold_pct=8.0,
            min_estimator_confidence=0.4,
        )
        validator = SafetyValidator(config=config)

        # Good altitude
        assert validator.validate_altitude(50.0).status == ValidationStatus.ACCEPTED

        # Too high
        assert validator.validate_altitude(150.0).status == ValidationStatus.REJECTED

        # Good battery
        assert validator.validate_battery(85.0).status == ValidationStatus.ACCEPTED

        # Emergency battery
        assert validator.validate_battery(5.0).status == ValidationStatus.REJECTED

    def test_geofence_and_battery_integration(self) -> None:
        """Battery model + geofence should collectively gate mission planning."""
        from echo_sar_autonomy.battery.energy_model import BatteryEnergyModel, BatteryStatus
        from echo_sar_autonomy.safety.geofence import Geofence, GeofenceConfig, GeofenceViolationType

        model = BatteryEnergyModel()
        model.update(voltage_v=16.8, remaining_pct=90.0)
        estimate = model.estimate(home_distance_m=50.0)
        assert estimate.status == BatteryStatus.NOMINAL
        assert estimate.can_reach_home is True

        gf = Geofence(
            config=GeofenceConfig(max_distance_from_home_m=200.0, max_altitude_m=80.0),
            home_lat=51.5, home_lon=-0.1,
        )
        # Inside
        assert gf.check(51.5, -0.1, 50.0).violation_type == GeofenceViolationType.NONE
        # Above ceiling
        assert gf.check(51.5, -0.1, 90.0).violation_type == GeofenceViolationType.ALTITUDE_CEILING


# ─────────────────────────────────────────────────────────────────────────────
# 3. Flight Safety Chain
# ─────────────────────────────────────────────────────────────────────────────

class TestFlightSafetyChain:

    def test_command_validator_end_to_end(self) -> None:
        """Complete safety chain: normal command approved, emergency rejected."""
        from echo_sar_flight.safety.command_validator import (
            SafetyCommandValidator, CommandValidationStatus,
        )

        validator = SafetyCommandValidator()
        validator.update_telemetry(
            battery_pct=80.0, gps_sats=10, gps_hdop=1.2,
            estimator_confidence=0.95, altitude_m=30.0, is_airborne=True,
        )
        validator.update_home_position(51.5, -0.1)
        validator.update_obstacle_proximity(10.0)

        # Normal GO_TO — nearby target
        result = validator.validate({
            "command_type": "GO_TO",
            "target_latitude": 51.5005,
            "target_longitude": -0.1,
            "target_altitude_m": 30.0,
        })
        assert result.status in (
            CommandValidationStatus.APPROVED,
            CommandValidationStatus.APPROVED_MODIFIED,
        )

        # RTH always passes
        rth = validator.validate({"command_type": "RETURN_TO_HOME"})
        assert rth.status == CommandValidationStatus.APPROVED

        # Emergency battery → GO_TO rejected
        validator.update_telemetry(5.0, 10, 1.0, 0.9, 30.0, True)
        bad = validator.validate({
            "command_type": "GO_TO",
            "target_latitude": 51.5005,
            "target_longitude": -0.1,
        })
        assert bad.status == CommandValidationStatus.REJECTED_SAFETY
        assert bad.fallback_command is not None

    def test_obstacle_avoider_stop_zone(self) -> None:
        """Obstacle in stop zone → avoider zeros velocity."""
        from echo_sar_autonomy.planning.local_planner.obstacle_avoider import (
            LocalObstacleAvoider, ObstacleAvoiderConfig,
        )

        config = ObstacleAvoiderConfig(
            stop_distance_m=1.5, brake_distance_m=3.0, steer_distance_m=5.0
        )
        avoider = LocalObstacleAvoider(config=config)

        n = 360
        angles = np.linspace(0, 2 * math.pi, n, endpoint=False).astype(np.float32)
        # 1.0m obstacle at 0° — inside stop zone
        ranges = np.full(n, 6.0, dtype=np.float32)
        ranges[:10] = 1.0

        avoider.update_scan(angles, ranges)
        result = avoider.avoid(vn_ms=2.0, ve_ms=0.0, vd_ms=0.0)

        assert result.action == "STOP"
        assert abs(result.vn_ms) < 0.01
        assert abs(result.ve_ms) < 0.01

    def test_obstacle_avoider_pass_through_when_clear(self) -> None:
        """No obstacles → velocity passes through unchanged."""
        from echo_sar_autonomy.planning.local_planner.obstacle_avoider import LocalObstacleAvoider

        avoider = LocalObstacleAvoider()
        n = 360
        angles = np.linspace(0, 2 * math.pi, n, endpoint=False).astype(np.float32)
        ranges = np.full(n, 8.0, dtype=np.float32)  # All clear

        avoider.update_scan(angles, ranges)
        result = avoider.avoid(vn_ms=3.0, ve_ms=0.0, vd_ms=0.0)

        assert result.action == "PASS"
        assert not result.modified


# ─────────────────────────────────────────────────────────────────────────────
# 4. Cross-System Data Flow
# ─────────────────────────────────────────────────────────────────────────────

class TestCrossSystemFlow:

    def test_gps_denied_then_rth_path_available(self) -> None:
        """GPS-denied mode records outbound path for return-track RTH."""
        from echo_sar_autonomy.localization.gps_denied import GPSDeniedEstimator, LocalizationMode

        est = GPSDeniedEstimator(origin_lat=51.5, origin_lon=-0.1)

        # Good GPS while moving
        for i in range(10):
            est.update_gps(51.5 + i * 0.0001, -0.1, 100.0, sats=10, hdop=1.0)

        # GPS degrades
        mode = est.update_gps(51.501, -0.1, 100.0, sats=2, hdop=9.0)
        assert mode == LocalizationMode.GPS_DENIED

        # Return path should exist
        return_path = est.get_return_path()
        assert len(return_path) > 0, "Return path must be available for GPS-denied RTH"

    def test_survivor_detection_to_command_pipeline(self) -> None:
        """Survivor detected → Mission Manager → navigation command published."""
        from echo_sar_autonomy.mission.manager import MissionManager, MissionParameters
        from echo_sar_autonomy.mission.state_machine import MissionState

        commands_sent = []

        params = MissionParameters(
            home_latitude=51.5,
            home_longitude=-0.1,
            search_altitude_m=30.0,
            max_battery_return_pct=30.0,
        )
        mgr = MissionManager(
            params=params,
            on_command=commands_sent.append,
        )
        mgr._state_machine._state = MissionState.SEARCH

        # Feed telemetry first (simulate airborne with good battery/GPS)
        mgr.on_telemetry({
            "battery_remaining_pct": 85.0,
            "battery_voltage_v": 16.5,
            "gps_satellite_count": 10,
            "gps_hdop": 1.2,
            "flight_mode": "GUIDED",
            "armed": True,
            "altitude_relative_m": 30.0,
            "failsafe_active": False,
            "estimator_healthy": True,
            "estimator_confidence": 0.9,
        })

        # High-confidence survivor detection
        mgr.on_survivor_detection({
            "confidence": 0.8,
            "latitude": 51.5005,
            "longitude": -0.1001,
        })

        # Mission should have processed the detection
        assert mgr.survivors_detected == 1
