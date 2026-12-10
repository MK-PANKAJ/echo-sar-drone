# ECHO-SAR Task Breakdown

## 1. Task Management Principles

The project is divided into small, independently testable tasks. Each task should:

- Have one clear objective.
- Have a measurable completion condition.
- Avoid mixing unrelated modules.
- Be testable independently where possible.
- Follow the Intelligence → Autonomy → Flight architecture.
- Avoid direct coupling between perception and flight control.
- Be merged only after its acceptance criteria are satisfied.

---

## 2. Project Phases

```
Phase 0   → Project Foundation
Phase 1   → Interfaces & Communication
Phase 2   → Hardware & Sensor Integration
Phase 3   → Intelligence / Perception
Phase 4   → Mapping & Environmental Understanding
Phase 5   → Autonomy & Mission Management
Phase 6   → Navigation & GPS-Denied Flight
Phase 7   → Flight Integration & Safety
Phase 8   → Ground Control Interface
Phase 9   → Simulation & Replay
Phase 10  → System Integration
Phase 11  → Testing & Validation
Phase 12  → Field Deployment
```

---

## 3. Phase 0 — Project Foundation

### 0.1 Repository Setup
- Create ECHO-SAR project root.
- Create intelligence repository.
- Create autonomy repository.
- Create flight repository.
- Create shared interfaces repository/package.
- Create simulation workspace.
- Create tools workspace.
- Create docs directory.

**Done when:** All repositories can be cloned and initialized independently.

### 0.2 Development Environment
- Define supported Python version.
- Define supported C++ standard.
- Install ROS 2.
- Install MAVLink tooling.
- Configure PX4/Pixhawk development environment.
- Configure OpenCV.
- Configure PyTorch.
- Configure NumPy/SciPy.
- Configure ONNX Runtime.
- Configure PCL/Open3D where required.
- Configure development containers if used.

### 0.3 Code Quality
- Configure Python formatter.
- Configure Python linter.
- Configure type checking.
- Configure C++ formatter.
- Configure C++ static analysis.
- Configure pre-commit hooks.
- Define commit-message convention.
- Define pull-request template.

### 0.4 Documentation
- Add README.md.
- Add PRD.md.
- Add architecture.md.
- Add rules.md.
- Add design.md.
- Add task.md.
- Document development setup.
- Document repository responsibilities.

---

## 4. Phase 1 — Interfaces & Communication

The three repositories must communicate through explicit interfaces. Intelligence publishes environmental events, Flight publishes telemetry, and Autonomy consumes both and produces high-level commands.

### 1.1 Message Definitions
- Define SurvivorDetection message.
- Define HazardDetection message.
- Define ThermalObservation message.
- Define FloodObservation message.
- Define EnvironmentalObservation message.
- Define Telemetry message.
- Define GPSStatus message.
- Define FlightState message.
- Define NavigationCommand message.
- Define MissionState message.

### 1.2 Common Fields
- Define timestamp format.
- Define position format.
- Define altitude representation.
- Define velocity representation.
- Define confidence representation.
- Define uncertainty representation.
- Define sensor-source representation.
- Define mission ID.
- Define event ID.

### 1.3 Interface Validation
- Create schema validation.
- Add serialization tests.
- Add backward-compatibility tests.
- Add invalid-message tests.
- Version shared interfaces.

### 1.4 ROS 2 Communication
- Create ROS 2 workspace.
- Create interface package.
- Create Intelligence topics.
- Create Autonomy topics.
- Create Flight topics.
- Define QoS profiles.
- Test publisher/subscriber communication.

---

## 5. Phase 2 — Hardware & Sensor Integration

Reference hardware: Raspberry Pi 4, Pixhawk, NEO-M8N GPS, TFmini-S, PMW3901, RGB camera, MLX90640, YDLIDAR X2, C4001 radar, and 4G connectivity.

### 2.1 Raspberry Pi
- Configure Raspberry Pi OS/environment.
- Configure networking.
- Configure storage.
- Configure system startup.
- Configure power management.
- Test CPU/memory monitoring.

### 2.2 RGB Camera
- Connect Raspberry Pi Camera Module 3.
- Verify camera stream.
- Configure resolution.
- Configure frame rate.
- Capture test dataset.
- Add timestamps.
- Publish camera frames.
- Validate camera calibration.

### 2.3 MLX90640
- Connect thermal sensor.
- Read thermal matrix.
- Validate temperature readings.
- Add timestamps.
- Publish thermal frames.
- Calibrate sensor.
- Test thermal data under different environments.

> The MLX90640 must be treated as a low-resolution thermal array and supplementary evidence rather than a high-resolution thermal camera.

### 2.4 YDLIDAR X2
- Connect LiDAR.
- Read scan data.
- Validate scan frequency.
- Convert polar measurements to Cartesian coordinates.
- Add timestamps.
- Publish LiDAR scans.
- Validate sensor frame.
- Calibrate extrinsic transform.

### 2.5 C4001 Radar
- Connect radar.
- Verify radar output.
- Parse radar measurements.
- Timestamp radar observations.
- Publish radar data.
- Validate detection reliability.

### 2.6 GPS
- Connect NEO-M8N.
- Parse GPS data.
- Publish position.
- Publish satellite count.
- Calculate/forward HDOP and VDOP.
- Validate GPS quality.
- Test GPS-loss behavior.

### 2.7 TFmini-S
- Connect rangefinder.
- Read distance.
- Validate range limits.
- Add timestamp.
- Publish range data.
- Calibrate mounting orientation.

### 2.8 PMW3901
- Connect optical-flow sensor.
- Verify optical-flow output.
- Publish optical-flow measurements.
- Validate sensor orientation.
- Integrate valid range measurement.
- Test stationary hover estimation.

> Optical flow should be treated together with valid range information for reliable operation.

---

## 6. Phase 3 — Intelligence / Perception

The Intelligence layer converts raw sensor information into environmental observations and standardized events. It must not directly control flight hardware.

### 3.1 Sensor Synchronization
- Define sensor timestamp policy.
- Synchronize RGB timestamps.
- Synchronize thermal timestamps.
- Synchronize LiDAR timestamps.
- Synchronize GPS timestamps.
- Synchronize IMU timestamps.
- Synchronize rangefinder timestamps.
- Synchronize radar timestamps.
- Create synchronized sensor bundle.
- Test timestamp drift.

### 3.2 RGB Processing
- Implement camera frame reader.
- Implement preprocessing.
- Implement resizing.
- Implement normalization.
- Integrate object detector.
- Detect persons.
- Detect possible survivors.
- Detect vehicles.
- Detect fire/smoke.
- Detect debris.
- Detect structures.
- Generate bounding boxes.
- Generate confidence scores.
- Benchmark inference latency.

> Recommend lightweight YOLO-family models for RGB perception.

### 3.3 Thermal Processing
- Implement thermal-frame reader.
- Normalize thermal measurements.
- Calculate local thermal background.
- Calculate temperature difference.
- Generate thermal anomaly score.
- Detect connected components.
- Add spatial persistence.
- Add temporal persistence.
- Generate thermal observations.
- Test false-positive rejection.

### 3.4 RGB + Thermal Fusion
- Align RGB and thermal observations.
- Define spatial matching threshold.
- Define temporal matching threshold.
- Calculate combined confidence.
- Track supporting sensors.
- Estimate uncertainty.
- Generate fused survivor candidate.
- Test RGB-only case.
- Test thermal-only case.
- Test RGB + thermal case.

> Thermal-only anomalies should be passed to Autonomy for investigation rather than automatically classified as survivors.

### 3.5 Survivor Event Generation
- Define survivor event schema.
- Add timestamp.
- Add confidence.
- Add estimated position.
- Add altitude.
- Add sensor sources.
- Add RGB confidence.
- Add thermal confidence.
- Add uncertainty.
- Publish survivor event.
- Test event serialization.

### 3.6 Geo-Localization
- Calibrate camera intrinsics.
- Implement pixel-to-ray transformation.
- Implement camera-to-body transformation.
- Implement body-to-world transformation.
- Implement ground intersection.
- Add terrain handling where available.
- Calculate localization uncertainty.
- Validate against known coordinates.

### 3.7 Flood Detection
- Define flood classes.
- Prepare flood dataset.
- Train/evaluate segmentation model.
- Implement segmentation inference.
- Add temporal consistency.
- Add geometric consistency.
- Generate water_probability.
- Publish flood regions.
- Validate false positives.

> Flood detection should use semantic segmentation rather than a simple color threshold.

### 3.8 Fire / Hotspot Detection
- Implement RGB fire/smoke detection.
- Implement thermal hotspot detection.
- Add temporal persistence.
- Add spatial coherence.
- Calculate hotspot score.
- Geo-tag hotspot.
- Publish hazard event.

### 3.9 BME688
- Read temperature.
- Read humidity.
- Read pressure.
- Read VOC/IAQ-related measurements.
- Publish environmental measurements.
- Document sensor limitations.

> Do not implement the BME688 as a dedicated CO₂/LPG detector; treat it as temperature, pressure, humidity, VOC/IAQ only.

---

## 7. Phase 4 — Mapping & Environmental Representation

### 4.1 LiDAR Mapping
- Convert LiDAR scans to Cartesian coordinates.
- Transform scans into map frame.
- Implement ray tracing.
- Implement occupancy updates.
- Represent occupied cells.
- Represent free cells.
- Represent unknown cells.
- Add probabilistic/log-odds update.
- Test static obstacle mapping.

### 4.2 2.5D Representation
- Define elevation representation.
- Determine available vertical information.
- Integrate vertical observations where available.
- Generate elevation layer.
- Project environmental information into planning representation.

> Do not describe a fixed horizontal 2D LiDAR as a complete 3D scanner.

### 4.3 Semantic Map
Independent semantic layers: Occupancy, Flood, Hazards, Survivors, Thermal hotspots, Terrain, Communication.

- Define semantic map interface.
- Implement occupancy layer.
- Implement flood layer.
- Implement hazard layer.
- Implement survivor layer.
- Implement thermal layer.
- Implement terrain layer.
- Implement uncertainty layer.
- Test layer synchronization.

---

## 8. Phase 5 — Autonomy & Mission Management

Autonomy maintains the environment representation and chooses actions using mission objectives, obstacles, survivors, hazards, battery, GPS quality, communication, and uncertainty.

### 5.1 Mission State Machine
- Implement initialization state.
- Implement takeoff state.
- Implement search state.
- Implement survivor-investigation state.
- Implement hazard-investigation state.
- Implement GPS-denied state.
- Implement communication-degraded state.
- Implement return-to-home state.
- Implement emergency state.
- Implement landing state.
- Implement state-transition validation.
- Log every state transition.

### 5.2 Search Planner
- Define search-area polygon.
- Calculate camera footprint.
- Calculate lane spacing.
- Implement grid search.
- Implement lawnmower search.
- Generate search waypoints.
- Track completed coverage.
- Detect uncovered regions.
- Resume search after investigation.

> Lane spacing is based on footprint width and desired overlap.

### 5.3 Adaptive Search
- Define survivor-probability layer.
- Calculate search priority.
- Redistribute search coverage.
- Prioritize high-probability regions.
- Validate adaptive search behavior.

### 5.4 Rescue Cost Map
Implement the dynamic rescue cost map with components: Obstacle Cost, Flood Cost, Terrain Cost, Hazard Cost, Survivor Value, Uncertainty Cost, Communication Cost, Battery Cost, Search Priority.

- Define cost-map schema.
- Implement obstacle cost.
- Implement flood cost.
- Implement terrain cost.
- Implement hazard cost.
- Implement survivor value.
- Implement uncertainty cost.
- Implement communication cost.
- Implement battery cost.
- Implement search priority.
- Combine costs.
- Visualize cost map.

---

## 9. Phase 6 — Navigation

### 6.1 Global Planner
- Implement map interface.
- Implement A*.
- Generate route.
- Handle blocked route.
- Replan when map changes.
- Add route smoothing.
- Evaluate route cost.

### 6.2 Incremental Planning
- Define incremental planning interface.
- Evaluate D* Lite integration.
- Implement incremental replanning.
- Test dynamic obstacles.
- Test changing flood regions.
- Test changing hazard regions.

### 6.3 Local Planner
- Define local planning horizon.
- Generate local trajectories.
- Avoid obstacles.
- Respect velocity limits.
- Respect acceleration limits.
- Smooth trajectory.
- Evaluate trajectory safety.
- Test dynamic replanning.

### 6.4 Survivor Investigation
Implement the loop: Detect → Confidence Evaluation → Distance Evaluation → Battery Evaluation → Risk Evaluation → Investigation Waypoint → Re-observation.

- Define investigation threshold.
- Calculate investigation priority.
- Check battery feasibility.
- Check navigation risk.
- Generate investigation waypoint.
- Navigate to investigation area.
- Re-run perception.
- Update survivor confidence.
- Mark confirmed/uncertain.
- Resume search.

---

## 10. Phase 7 — GPS-Denied Navigation

### 7.1 State Estimation
- Define vehicle state.
- Configure IMU propagation.
- Configure quaternion orientation.
- Integrate GPS updates.
- Integrate rangefinder.
- Integrate optical flow.
- Integrate visual/LiDAR odometry where available.
- Evaluate estimator confidence.

> Use a proven estimator approach — PX4 EKF2 supports GPS, rangefinder, optical flow, and external vision fusion.

### 7.2 GPS Health
- Monitor satellite count.
- Monitor HDOP.
- Monitor VDOP.
- Monitor position innovation.
- Monitor estimator status.
- Define GPS degradation threshold.
- Define GPS-loss threshold.
- Trigger GPS-denied mode.

### 7.3 GPS-Denied Mode
- Switch estimator source.
- Maintain local position.
- Continue safe navigation.
- Reduce mission speed if required.
- Monitor drift.
- Restore GPS navigation when confidence recovers.
- Test transition in both directions.

---

## 11. Phase 8 — Flight Integration

Flight translates validated high-level commands into Pixhawk/MAVLink execution while maintaining safety monitoring and failsafes.

### 8.1 MAVLink
- Establish Raspberry Pi ↔ Pixhawk connection.
- Verify heartbeat.
- Read telemetry.
- Read flight mode.
- Read battery.
- Read GPS.
- Read position.
- Read velocity.
- Implement command interface.
- Implement command validation.

### 8.2 Flight Commands
- Implement arm.
- Implement disarm.
- Implement takeoff.
- Implement landing.
- Implement waypoint command.
- Implement position command.
- Implement velocity command.
- Implement return-to-home.
- Implement emergency action.

### 8.3 Flight Safety
- Add geofence validation.
- Add altitude validation.
- Add velocity validation.
- Add acceleration validation.
- Add battery validation.
- Add communication validation.
- Add estimator-confidence validation.
- Add sensor-health validation.
- Reject invalid commands.
- Implement safe fallback.

---

## 12. Phase 9 — Ground Control Interface

### 9.1 Dashboard Foundation
- Initialize frontend.
- Implement design tokens.
- Implement dark theme.
- Implement typography.
- Implement layout grid.
- Implement responsive shell.
- Implement navigation.

### 9.2 Mission Dashboard
- Build mission-status card.
- Build drone-status card.
- Build battery indicator.
- Build GPS-status card.
- Build communication-status card.
- Build sensor-status card.
- Build event timeline.

### 9.3 Map
- Integrate map engine.
- Display drone.
- Display heading.
- Display route.
- Display waypoints.
- Display search coverage.
- Display survivors.
- Display hazards.
- Display flood layer.
- Display thermal layer.
- Display obstacle layer.
- Add layer controls.

### 9.4 Intelligence Interface
- Build detection list.
- Build survivor details.
- Build confidence visualization.
- Build thermal evidence view.
- Build hazard details.
- Build perception-status panel.

### 9.5 Autonomy Interface
- Display mission state.
- Display current autonomous action.
- Display active route.
- Display planner state.
- Display investigation state.
- Display decision reasoning where available.

### 9.6 Flight Interface
- Display flight mode.
- Display altitude.
- Display velocity.
- Display battery.
- Display GPS quality.
- Display failsafe state.
- Display communication state.

---

## 13. Phase 10 — Simulation & Replay

The system should support offline sensor replay and simulation before repeated real-world flight testing.

### 10.1 Sensor Replay
- Define recording format.
- Record RGB.
- Record thermal.
- Record LiDAR.
- Record GPS.
- Record IMU.
- Record rangefinder.
- Record radar.
- Record telemetry.
- Build replay tool.

### 10.2 Perception Replay
- Replay RGB detection.
- Replay thermal detection.
- Replay sensor fusion.
- Replay geo-localization.
- Compare model versions.
- Measure inference latency.

### 10.3 Autonomy Replay
- Replay mission state.
- Replay map.
- Replay cost map.
- Replay planner.
- Replay survivor investigation.
- Evaluate alternate planning decisions.

### 10.4 Simulation
- Select simulation environment.
- Create drone model.
- Configure sensors.
- Create SAR environment.
- Create obstacle scenarios.
- Create survivor scenarios.
- Create flood scenarios.
- Create GPS-loss scenarios.
- Create communication-loss scenarios.
- Create low-battery scenarios.

---

## 14. Phase 11 — System Integration

### 11.1 Intelligence → Autonomy
- Connect survivor events.
- Connect hazard events.
- Connect flood information.
- Connect thermal observations.
- Validate timestamps.
- Validate coordinates.
- Validate confidence.
- Validate uncertainty.

### 11.2 Flight → Autonomy
- Connect telemetry.
- Connect GPS status.
- Connect battery.
- Connect flight state.
- Connect sensor health.
- Validate update frequency.

### 11.3 Autonomy → Flight
- Connect navigation commands.
- Validate waypoint commands.
- Validate velocity commands.
- Validate position commands.
- Validate mission commands.
- Test command rejection.

### 11.4 Complete Loop
Validate the full pipeline:
```
Sensors → Estimator → Mapping → Perception → Semantic Map
→ Rescue Cost Map → Global Planner → Local Planner
→ Safety Layer → MAVLink → Pixhawk → Drone → New Sensor Data
```

---

## 15. Phase 12 — Testing & Validation

### 12.1 Unit Testing
- Test sensor parsers.
- Test coordinate transformations.
- Test confidence calculations.
- Test message serialization.
- Test map updates.
- Test cost-map calculations.
- Test planner.
- Test mission-state transitions.
- Test safety checks.

### 12.2 Integration Testing
- Intelligence ↔ Interfaces.
- Autonomy ↔ Interfaces.
- Flight ↔ Interfaces.
- Intelligence ↔ Autonomy.
- Autonomy ↔ Flight.
- Full software stack.

### 12.3 Failure Testing
Test: GPS loss, GPS degradation, camera failure, thermal sensor failure, LiDAR failure, radar failure, rangefinder failure, optical-flow failure, communication loss, low battery, invalid autonomy command, planner failure, estimator failure.

---

## 16. Phase 13 — Controlled Flight Testing

### 13.1 Ground Tests
- Verify wiring.
- Verify sensor readings.
- Verify Pixhawk communication.
- Verify telemetry.
- Verify failsafes.
- Verify emergency controls.
- Verify command rejection.

### 13.2 Manual Flight
- Verify stable manual flight.
- Verify GPS.
- Verify optical flow.
- Verify rangefinder.
- Verify telemetry.
- Verify battery monitoring.

### 13.3 Assisted Flight
- Test waypoint navigation.
- Test obstacle detection.
- Test local planning.
- Test return-to-home.
- Test geofence.
- Test communication degradation.

### 13.4 Autonomous Flight
- Test autonomous takeoff.
- Test search pattern.
- Test search coverage.
- Test survivor detection.
- Test survivor investigation.
- Test hazard avoidance.
- Test dynamic replanning.
- Test GPS-denied mode.
- Test return-to-home.
- Test autonomous landing.

---

## 17. Phase 14 — Performance Evaluation

### 17.1 Perception Metrics
Detection precision, recall, false-positive rate, false-negative rate, thermal anomaly accuracy, fusion accuracy, geo-localization error.

### 17.2 Navigation Metrics
Route length, planning latency, replanning latency, obstacle-clearance margin, search coverage percentage, GPS-denied drift, survivor investigation time.

### 17.3 System Metrics
End-to-end latency, CPU utilization, memory utilization, GPU utilization where applicable, battery consumption, communication latency, message loss rate, system uptime.

---

## 18. Phase 15 — Final Validation

### Mission Scenarios
Normal search; survivor detected; survivor confirmed; thermal-only anomaly; flood detected; fire/hotspot detected; obstacle encountered; GPS degraded; GPS lost; communication degraded; communication lost; battery becomes critical; multiple simultaneous hazards; survivor detection during GPS-denied navigation; survivor detection during communication loss.

---

## 19. Definition of Done

A task is considered complete only when:
```
Code implemented + Tests added + Interfaces validated
+ Documentation updated + Failure behavior considered + Review completed
```

For flight-related tasks, additionally required before autonomous field testing:
```
Software tests + Simulation + Hardware-in-loop / controlled test + Safety review
```

---

## 20. Recommended Implementation Order

The project should not attempt to build all modules simultaneously. Recommended sequence:

```
1.  Repository + development setup
2.  Shared interfaces
3.  Sensor drivers
4.  Sensor synchronization
5.  Basic perception
6.  Mapping
7.  Mission state machine
8.  Search planner
9.  Rescue cost map
10. Global + local navigation
11. GPS-denied navigation
12. Flight command interface
13. Safety layer
14. Ground-control UI
15. Simulation + replay
16. Full integration
17. Controlled flight
18. Autonomous SAR testing
```

---

## 21. Final Project Checklist

**Foundation:** Repositories created · Development environment ready · Coding standards configured · CI configured · Documentation initialized

**Interfaces:** Messages defined · Schemas validated · ROS 2 communication working

**Intelligence:** Sensors integrated · RGB detection working · Thermal analysis working · Sensor fusion working · Survivor localization working · Flood detection working · Hazard detection working

**Mapping:** LiDAR mapping working · Occupancy map working · Semantic layers working · Rescue cost map working

**Autonomy:** Mission state machine working · Search planner working · Investigation logic working · Global planner working · Local planner working · Dynamic replanning working · GPS-denied navigation working

**Flight:** MAVLink working · Pixhawk integration working · Command validation working · Safety layer working · Failsafes working

**Ground Control:** Mission dashboard · Map · Detection panel · Autonomy panel · Flight panel · Alerts · Event timeline

**Validation:** Unit tests · Integration tests · Simulation · Sensor replay · Hardware tests · Controlled flight · Autonomous flight · SAR scenario validation

---

## 22. Project Completion Condition

ECHO-SAR is considered functionally complete when the complete autonomous loop can reliably operate as:

```
SENSORS → INTELLIGENCE (See/Detect) → MAPPING (Understand)
→ AUTONOMY (Decide) → SAFETY (Validate) → FLIGHT (Execute)
→ DRONE → New Sensor Data (feedback loop)
```

The objective is not merely to demonstrate independent AI, navigation, or drone-control modules. The final system must integrate perception, environmental representation, autonomous decision-making, safe flight execution, and continuous feedback into one operational SAR system.

This structure is deliberately granular: most checkbox items can become individual GitHub issues, while the numbered phases can become milestones.
