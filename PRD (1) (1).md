# ECHO-SAR — Product Requirements Document (PRD)

## 1. Project Overview

**ECHO-SAR** is an integrated autonomous search-and-rescue drone software system designed to help a drone autonomously search disaster-affected environments, detect survivors and hazards, understand its surroundings, plan safe routes, and continue operating under degraded GPS or communication conditions.

The system is designed as three independent but interoperable software repositories:

1. **ECHO-SAR Intelligence** — understands what the drone is seeing.
2. **ECHO-SAR Autonomy** — determines what the drone should do next.
3. **ECHO-SAR Flight** — safely executes approved commands through the flight controller.

The architecture follows a continuous autonomous loop:

> **Sense → Estimate → Map → Understand → Prioritize → Plan → Validate → Fly → Observe Again**

The system is designed to operate **edge-first**, meaning core perception, localization, mapping, mission execution, and safety functions must continue to operate without an internet connection.

---

## 2. Problem Statement

Search-and-rescue operations in disaster environments are difficult because the environment may be:

- Partially or completely inaccessible to humans.
- Dynamic and unpredictable.
- Poorly mapped or geographically uncertain.
- Affected by flooding, fire, debris, and other hazards.
- Subject to unreliable or unavailable GPS.
- Subject to unreliable communication connectivity.
- Too large to search efficiently through manual drone operation alone.

A conventional drone-control system can provide flight capabilities, but it does not provide an integrated mechanism for continuously understanding the environment, detecting survivors and hazards, constructing a semantic representation of the search area, prioritizing mission objectives, and dynamically replanning its route.

ECHO-SAR addresses this gap by combining:

- RGB computer vision
- Thermal sensing
- LiDAR and other onboard sensors
- Sensor fusion
- Survivor and hazard detection
- Geo-tagged detections
- Environmental and semantic mapping
- GPS and GPS-denied navigation
- Dynamic rescue-oriented path planning
- Battery-aware mission planning
- Communication-aware operation
- Deterministic safety validation

The system must not depend on a single AI model to control the aircraft. Machine learning is used primarily for perception, while estimation, mapping, planning, and safety remain based on appropriate probabilistic, geometric, algorithmic, and deterministic methods.

---

## 3. Product Goals

### 3.1 Primary Goals

ECHO-SAR shall:

1. Enable autonomous search of a defined disaster/search area.
2. Detect potential survivors using RGB and thermal information.
3. Detect and geo-tag hazards such as fire, hotspots, flooding, and obstacles.
4. Build a continuously updated representation of the environment.
5. Generate a semantic rescue map containing environmental and mission information.
6. Dynamically prioritize high-value areas and survivor detections.
7. Plan safe paths around obstacles and hazards.
8. Support GPS-based navigation when reliable GPS is available.
9. Continue navigation using alternative localization sources when GPS becomes unreliable or unavailable.
10. Continue core autonomous operation during degraded or disconnected communication.
11. Incorporate battery state and return requirements into mission planning.
12. Maintain deterministic safety constraints around autonomous decisions.
13. Provide complete telemetry, event, and decision logging.
14. Support simulation and offline replay before physical flight testing.

### 3.2 Engineering Goals

The software should be:

- **Modular** — Intelligence, Autonomy, and Flight can be developed independently.
- **Testable** — components can be validated independently and through recorded data.
- **Explainable** — autonomous decisions should have identifiable inputs and reasons.
- **Edge-first** — critical functionality does not depend on cloud connectivity.
- **Fault-tolerant** — failure of one high-level component must not bypass flight safety.
- **Extensible** — additional sensors, models, planners, and localization systems can be integrated later.
- **Hardware-aware** — algorithms must be selected according to actual onboard computational and sensing limitations.

---

## 4. Target Users

### 4.1 Primary Users

#### Search-and-Rescue Operators
Personnel who use ECHO-SAR to conduct autonomous or semi-autonomous aerial searches and receive survivor locations, hazard alerts, drone telemetry, search progress, environmental map information, and mission status.

#### Search-and-Rescue Teams
Ground teams that need actionable information from the drone, particularly estimated survivor coordinates, hazard locations, flooded regions, search-area coverage, and confidence/uncertainty information.

#### Drone Operators
Operators responsible for mission initialization, monitoring drone status, supervising autonomous missions, taking manual control when required, and responding to safety or emergency conditions.

### 4.2 Secondary Users

#### ECHO-SAR Developers
Developers responsible for perception, machine learning, navigation, mapping, sensor fusion, and flight integration.

#### Researchers / Engineers
Users who need to analyze recorded sensor data, autonomous decisions, detection performance, navigation behaviour, mission logs, and model performance.

---

## 5. Product Scope

### In Scope
Autonomous search planning; RGB perception; thermal perception; survivor detection; hazard detection; flood detection; fire/hotspot detection; sensor fusion; survivor geo-localization; LiDAR processing; local mapping; semantic rescue mapping; GPS navigation; GPS-denied navigation support; obstacle avoidance; dynamic path replanning; battery-aware planning; communication-aware operation; MAVLink/Pixhawk integration; telemetry and event logging; offline replay; simulation-first development.

### Out of Scope
The initial product will not attempt to:

- Replace human rescue teams.
- Directly control individual motors through an AI model.
- Depend on cloud connectivity for core autonomy.
- Treat low-resolution thermal sensing as equivalent to a high-resolution thermal camera.
- Treat a horizontal 2D LiDAR as a complete 3D terrain scanner.
- Use BME688 as a dedicated CO₂ or LPG detector.
- Build a completely new flight-control estimator when proven PX4 estimation capabilities are available.

---

## 6. Core Features

### 6.1 Multi-Sensor Perception
ECHO-SAR shall ingest and synchronize data from onboard sensors including RGB camera, MLX90640 thermal sensor, YDLIDAR X2, GPS, IMU, rangefinder, radar, and other available flight and environmental sensors. Every sensor observation should contain accurate timing and be transformable into the appropriate coordinate frame.

### 6.2 Survivor Detection
The system shall detect potential survivors using RGB computer vision, supporting person detection, survivor classification, bounding boxes, confidence scores, optional segmentation, detection timestamps, and sensor source information. The system should use a lightweight YOLO-family model as the initial object-detection approach, fine-tuned for SAR-specific classes.

### 6.3 Thermal Survivor Verification
The MLX90640 thermal array shall provide additional evidence for potential survivor detection by calculating local background temperature, temperature excess, spatial thermal clusters, anomaly tracking over time, and a thermal anomaly score. A thermal hotspot alone should not automatically be classified as a survivor.

### 6.4 RGB–Thermal Sensor Fusion
The system shall combine RGB and thermal observations to improve detection confidence. A fused detection should contain type, confidence, position, timestamp, rgb_confidence, thermal_confidence, sensor_sources, and uncertainty. The architecture should support probabilistic fusion and allow a learned fusion model to be introduced later.

### 6.5 Survivor Geo-Localization
Every significant survivor detection shall be converted into an estimated geographical location using camera pixel coordinates, camera intrinsics, camera-to-body transformation, drone pose, body-to-world transformation, and terrain/ground information. The result should include latitude, longitude, estimated_altitude, and uncertainty. High-uncertainty detections should trigger additional observation rather than immediate mission commitment.

### 6.6 Flood Detection
The system shall identify flooded regions using semantic segmentation rather than simple color thresholds, generating P(water | pixel) and converting detected water regions into a `FloodProbability(x, y)` semantic map layer, considering spatial consistency, temporal consistency, drone movement, terrain, and segmentation confidence.

### 6.7 Fire and Hotspot Detection
The system shall detect potential fire and thermal hotspots using thermal temperature measurements, thermal anomaly detection, RGB fire/smoke detection, temporal persistence, and spatial consistency, producing temperature, area, confidence, and geographical_location, combining thermal and RGB evidence into a hazard confidence score.

### 6.8 LiDAR Processing and Mapping
LiDAR data shall be processed into geometric information via point conversion, coordinate transformation, outlier filtering, free/occupied/unknown-space identification, local mapping, and obstacle representation. Where sufficient vertical information exists, the system should maintain a 2.5D representation with elevation, variance, occupancy, and confidence. A horizontal 2D LiDAR shall not be treated as a complete 3D terrain scanner.

### 6.9 Semantic Rescue Map
The system shall combine perception, localization, terrain, obstacle, and mission information into a continuously updated semantic rescue map with layers for obstacles, free space, unknown space, terrain, flood probability, hazard probability, survivor locations, search priority, communication quality, and uncertainty. This map becomes the primary environmental representation consumed by Autonomy.

### 6.10 ECHO-SAR Fusion Planner
The core autonomous planning component shall use a dynamic rescue cost map where each cell may contain obstacle_cost, flood_cost, terrain_cost, hazard_cost, survivor_value, uncertainty_cost, communication_cost, battery_cost, and search_priority. Survivor value should increase the priority of an area rather than treating a survivor as an obstacle.

### 6.11 Autonomous Search Planning
The system shall support grid search, lawn-mower coverage, and polygon-based area coverage, considering search-area geometry, camera field of view, required image overlap, current drone position, known detections, hazards, and battery state. The planner shall dynamically modify remaining search coverage when new high-value information becomes available.

### 6.12 Survivor Investigation
When a potential survivor is detected, the system shall temporarily interrupt the normal search pattern and investigate the location following: Detect → Estimate Location → Investigate → Observe Again → Update Confidence → Mark Survivor / Continue Search. The ML model must not directly command the drone during this process.

### 6.13 GPS and GPS-Denied Navigation
The system shall support GPS-available (GNSS, waypoints, global coordinates), GPS-degraded (monitoring satellite availability, HDOP/VDOP, position innovations, estimator status), and GPS-unavailable modes (IMU, optical flow, rangefinder, visual odometry, LiDAR odometry). The system should use proven estimator capabilities such as PX4 EKF2 rather than implementing a complete flight estimator from scratch.

### 6.14 Dynamic Path Planning
The planner shall support global path planning, local obstacle avoidance, dynamic replanning, trajectory smoothing, and vehicle constraints. Initial global planning may use A*, with incremental replanning such as D* Lite introduced subsequently. Pipeline: Mission → Semantic Map → Rescue Cost Map → Global Path → Local Obstacle Check → Trajectory Generation → Flight Command.

### 6.15 Mission State Machine
The autonomy system shall explicitly maintain mission states including Initialization, Takeoff, Search, Survivor Investigation, Hazard Investigation, GPS-Denied Navigation, Communication Degradation, Return-to-Home, Emergency, and Landing. Transitions must be based on mission conditions, sensor status, safety conditions, and system state.

### 6.16 AI Safety Layer
AI-generated navigation suggestions must pass through a deterministic safety layer that validates collision distance, maximum velocity, maximum acceleration, altitude limits, geofence, battery reserve, communication state, localization confidence, and vehicle constraints. Unsafe AI outputs must be rejected and replaced with a safe planner output or configured fallback behaviour.

### 6.17 Battery-Aware Autonomy
Battery state shall be incorporated into mission planning. Before committing to a target or search action, the system should estimate E_to_target, E_search, E_return, and E_reserve. A mission should only be considered feasible when E_remaining > E_to_target + E_search + E_return + E_reserve. The final energy model should be calibrated using actual flight measurements.

### 6.18 Communication-Aware Operation
The drone shall support three communication states: Connected, Degraded, and Disconnected. The communication manager shall monitor latency, packet loss, bandwidth, and connection state. Priority shifts toward survivor coordinates, hazard coordinates, emergency information, telemetry, and compressed map information as bandwidth decreases. When disconnected, important events shall be locally buffered and synchronized when communication is restored.

### 6.19 Flight Control Integration
The Flight repository shall provide the interface between Autonomy and the physical drone, communicating with Pixhawk using MAVLink and providing controlled interfaces for arming, disarming, takeoff, landing, waypoint execution, position/velocity commands, return-to-home, and emergency actions. The Flight layer shall validate high-level commands against configured safety rules before executing them.

### 6.20 Telemetry and Event Logging
The system shall maintain a complete timestamped record of sensor observations, survivor detections, hazard detections, navigation decisions, mission transitions, flight states, safety events, communication state, and battery state, supporting both debugging and post-mission analysis.

### 6.21 Offline Replay
Every important sensor stream should be recordable and replayable, allowing developers to reproduce perception results, test navigation algorithms, debug localization, test mapping, re-run planning decisions, and evaluate model changes without repeatedly flying the physical drone.

---

## 7. High-Level System Architecture

```
                 ┌─────────────────────────┐
                 │       SENSORS           │
                 │ RGB • Thermal • LiDAR   │
                 │ GPS • IMU • Radar • etc.│
                 └────────────┬────────────┘
                              │
                              ▼
                 ┌─────────────────────────┐
                 │   ECHO-SAR INTELLIGENCE│
                 │ Perception              │
                 │ Sensor Fusion           │
                 │ Survivor Detection      │
                 │ Hazard Detection        │
                 │ Geo-localization        │
                 │ Semantic Mapping        │
                 └────────────┬────────────┘
                              │
                              ▼
                 ┌─────────────────────────┐
                 │    ECHO-SAR AUTONOMY    │
                 │ State Estimation        │
                 │ Rescue Map              │
                 │ Mission Manager         │
                 │ Search Planner          │
                 │ Fusion Planner          │
                 │ Path Planning           │
                 │ GPS-Denied Navigation   │
                 │ Safety Validation       │
                 └────────────┬────────────┘
                              │
                              ▼
                 ┌─────────────────────────┐
                 │      ECHO-SAR FLIGHT    │
                 │ Command Validation      │
                 │ MAVLink                 │
                 │ Pixhawk Interface       │
                 │ Telemetry               │
                 │ Failsafes               │
                 └────────────┬────────────┘
                              │
                              ▼
                 ┌─────────────────────────┐
                 │       DRONE             │
                 │ Flight Controller       │
                 │ Motors / ESCs           │
                 └─────────────────────────┘
                              │
                              └──────► Feedback
```

The three repositories communicate through standardized messages rather than sharing internal implementation details.

---

## 8. Technology Requirements

**Core:** Python; C/C++ where high-frequency processing requires it; ROS 2; MAVLink; PX4/Pixhawk ecosystem.

**AI / Perception:** PyTorch; YOLO-family models; OpenCV; NumPy; SciPy; ONNX Runtime.

**Robotics / Mapping:** ROS 2 TF2; Nav2; PCL / Open3D where appropriate; occupancy grids; voxel representation; local elevation maps.

**Hardware:** Raspberry Pi 4; Pixhawk-class flight controller; RGB camera; MLX90640; YDLIDAR X2; NEO-M8N GPS; TFmini-S; PMW3901; C4001 radar; ELRS receiver; 4G communication hardware.

Raspberry Pi is the companion computer and Pixhawk is the low-level flight-control platform.

---

## 9. System Requirements

**FR-01 — Sensor Processing:** The system shall ingest and timestamp supported sensor streams.
**FR-02 — Perception:** The system shall detect people, potential survivors, hazards, and relevant environmental features.
**FR-03 — Sensor Fusion:** The system shall combine complementary sensor observations and produce confidence and uncertainty information.
**FR-04 — Geo-Localization:** The system shall associate significant detections with estimated geographic coordinates.
**FR-05 — Mapping:** The system shall maintain local environmental and semantic map representations.
**FR-06 — Autonomous Planning:** The system shall generate and continuously update search and navigation plans.
**FR-07 — GPS-Denied Operation:** The system shall support alternative localization when GPS becomes unreliable or unavailable.
**FR-08 — Obstacle Avoidance:** The system shall detect obstacles and prevent planned trajectories from entering unsafe regions.
**FR-09 — Safety:** No AI or high-level component shall bypass the Flight-layer safety mechanisms.
**FR-10 — Communication:** The system shall continue core autonomous operation during degraded or disconnected communication unless a configured safety condition requires otherwise.
**FR-11 — Battery:** The system shall account for energy required to reach targets, continue searching, return, and maintain reserve.
**FR-12 — Logging:** The system shall record significant sensor, perception, navigation, mission, communication, and safety events.
**FR-13 — Replay:** The system shall support offline replay of recorded sensor data.

---

## 10. Non-Functional Requirements

- **Reliability** — Critical flight safety functions must not depend exclusively on the AI or autonomy software.
- **Modularity** — Each of the three repositories must be independently testable and replaceable.
- **Real-Time Operation** — Perception, navigation, and control pipelines must operate within timing constraints appropriate for autonomous flight.
- **Offline Capability** — Core autonomous functions must continue without internet connectivity.
- **Explainability** — Important autonomous decisions should be traceable to mission state, map information, detections, constraints, or safety conditions.
- **Maintainability** — Repositories should use standardized interfaces, version control, documentation, testing, and consistent release conventions.
- **Scalability** — The architecture should allow future integration of higher-resolution thermal cameras, additional localization sources, more advanced ML models, improved mapping, additional communication technologies, and more advanced autonomous planners.

---

## 11. Development Strategy

Development shall follow a simulation-first and modular approach across eight phases: Foundations → Intelligence → Mapping → Autonomy → Localization → Flight Integration → System Integration → Controlled Physical Testing. Physical flight testing shall begin only after the corresponding software components have been validated through simulation and recorded-data testing.

---

## 12. Success Criteria

The project will be considered functionally successful when the integrated system can demonstrate that it can:

1. Receive and synchronize onboard sensor data.
2. Detect potential survivors and hazards.
3. Produce geo-tagged detections with uncertainty.
4. Construct and update a usable environmental representation.
5. Generate a semantic rescue map.
6. Plan systematic search coverage.
7. Prioritize newly detected high-value locations.
8. Replan around newly detected obstacles and hazards.
9. Continue navigation during GPS degradation using supported alternatives.
10. Continue core mission behaviour during communication degradation.
11. Incorporate battery constraints into mission decisions.
12. Reject unsafe AI-generated trajectories.
13. Execute approved high-level commands through Pixhawk.
14. Record the complete mission for later replay and analysis.

---

## 13. Core Product Principle

ECHO-SAR should not be implemented as three disconnected repositories or as one large black-box AI model.

> **Intelligence understands the environment.**
> **Autonomy decides what to do.**
> **Flight safely executes the decision.**

Together they form one continuous autonomous search-and-rescue system.
