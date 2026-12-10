# ECHO-SAR Development Rules

## 1. Purpose

This document defines the development rules, engineering principles, technology standards, coding conventions, and project-structure requirements for ECHO-SAR.

ECHO-SAR is an integrated autonomous search-and-rescue system composed of three independently maintained software domains:

- **Intelligence** — determines what the drone observes.
- **Autonomy** — determines what the drone should do.
- **Flight** — determines how actions are safely executed.

The three domains must remain modular and communicate through explicit interfaces rather than tightly coupled internal dependencies.

---

## 2. General Development Principles

### 2.1 Safety First

Safety takes priority over autonomy, optimization, and AI performance.

Every autonomous action must pass through a deterministic safety layer before reaching the flight controller.

The safety layer must be able to reject:

- Unsafe trajectories
- Excessive velocity
- Excessive acceleration
- Unsafe altitude
- Geofence violations
- Low-battery operations
- Poor estimator confidence
- Invalid navigation states
- Communication-dependent actions when communication is unavailable

Machine-learning output must never directly bypass flight safety checks.

### 2.2 Modular Architecture

Development must preserve the three-repository architecture:

```
Intelligence
    ↓
Autonomy
    ↓
Flight
```

Each repository must have a clearly defined responsibility.

**Intelligence** is responsible for: sensor processing, object detection, thermal analysis, sensor fusion, survivor detection, hazard detection, environmental understanding, confidence estimation, model training and evaluation. It must not directly control motors or flight actuators.

**Autonomy** is responsible for: mission management, search planning, mapping, navigation, path planning, obstacle avoidance, GPS-denied navigation, survivor investigation, decision-making. It generates high-level commands rather than directly controlling hardware.

**Flight** is responsible for: Pixhawk communication, MAVLink, motor/ESC control interfaces, GPS, optical flow, rangefinder, telemetry, flight modes, arming/disarming, takeoff/landing, failsafes. Flight must validate commands received from Autonomy before execution.

---

## 3. AI Development Rules

### 3.1 AI Is Not the Entire System

Do not make every component AI-based. Use:

```
ML              → Perception
Probabilistic   → State estimation / sensor fusion
Geometry        → Mapping / localization
Algorithms      → Planning / navigation
Deterministic   → Safety
```

This hybrid architecture is a core ECHO-SAR principle.

### 3.2 AI Must Produce Interpretable Outputs

Perception models should provide structured outputs such as: `class`, `confidence`, `bounding box`, `timestamp`, `sensor source`, `estimated position`, `uncertainty`.

AI outputs should be converted into standardized events before being consumed by Autonomy.

### 3.3 No Direct ML-to-Motor Control

Never implement:

```
Camera → Neural Network → Motor command
```

Instead use:

```
Sensors
   ↓
Intelligence
   ↓
Environmental Event
   ↓
Autonomy
   ↓
Candidate Action
   ↓
Safety Layer
   ↓
Flight
   ↓
Pixhawk
```

---

## 4. Sensor Processing Rules

### 4.1 Timestamp Everything

Every sensor measurement must contain a reliable timestamp. This applies to RGB camera, thermal sensor, LiDAR, radar, GPS, IMU, rangefinder, altitude, and orientation. Sensor synchronization and timestamp consistency are required for reliable fusion.

### 4.2 Use Common Coordinate Frames

Coordinate transformations must be explicit. Use calibrated transformations between:

```
Sensor Frame
      ↓
Camera / Body Frame
      ↓
Drone Frame
      ↓
World / Map Frame
```

TF2 should be used where ROS 2 is adopted for coordinate-frame management.

### 4.3 Never Trust a Single Sensor Blindly

Critical detections should use supporting evidence where available. For example:

```
RGB Detection
      +
Thermal Evidence
      ↓
Fusion
      ↓
Confidence
```

A thermal anomaly alone must not automatically be classified as a survivor.

---

## 5. Thermal Sensor Rules

The MLX90640 is a low-resolution thermal array and must be treated as supplementary thermal evidence, not as a high-resolution thermal camera.

Thermal processing should consider: local background temperature, temperature difference, thermal anomaly score, connected components, spatial persistence, temporal persistence.

A single hot pixel must never automatically generate a survivor event.

---

## 6. Mapping Rules

### 6.1 LiDAR Limitations

The YDLIDAR X2 provides a 2D scan. A fixed horizontal 2D LiDAR must not be represented as a complete 3D scanner. True 2.5D environmental representation requires additional geometry such as sensor movement, tilt/downward geometry, or vertical information from another source. This limitation must be reflected in implementation and documentation.

### 6.2 Occupancy Representation

Mapping should distinguish: `Occupied`, `Free`, `Unknown`. Occupancy updates should use ray-tracing and probabilistic/log-odds updates where applicable.

---

## 7. Navigation Rules

### 7.1 Separate Global and Local Planning

Navigation must distinguish between:

**Global Planner** — responsible for long-range route generation, mission-level route planning, search-area traversal.

**Local Planner** — responsible for local obstacle avoidance, short-horizon trajectory generation, dynamic obstacle response, smooth trajectory generation.

The architecture should initially support A* for global planning, with D* Lite/incremental planning as the system matures.

### 7.2 Use a Dynamic Rescue Cost Map

Navigation must consider more than geometric distance. The rescue cost map may incorporate: Obstacle Cost, Flood Cost, Terrain Cost, Hazard Cost, Survivor Value, Uncertainty Cost, Communication Cost, Battery Cost, Search Priority. The planner should balance safety, mission objectives, uncertainty, and resource constraints.

---

## 8. Mission-State Rules

Autonomy must operate through explicit mission states. Recommended states:

```
INITIALIZATION
      ↓
TAKEOFF
      ↓
SEARCH
      ↓
SURVIVOR INVESTIGATION
      ↓
SEARCH / CONTINUE
      ↓
RETURN TO HOME
      ↓
LANDING
```

Additional states must support: `HAZARD INVESTIGATION`, `GPS-DENIED NAVIGATION`, `COMMUNICATION DEGRADED`, `EMERGENCY`.

State transitions must be explicit and logged.

---

## 9. GPS-Denied Navigation Rules

The system must not assume continuous GPS availability. GPS health should consider satellite count, HDOP / VDOP, position innovation, and estimator status.

When GPS quality becomes unacceptable, navigation should transition toward available local-navigation sources such as:

```
IMU + Optical Flow + Rangefinder + Visual / LiDAR Odometry
```

Optical flow must have valid range information for reliable operation.

---

## 10. Battery Rules

Autonomy must consider energy before accepting a mission action. The energy requirement should account for:

```
Energy to Target + Energy for Search + Energy to Return + Reserve
```

An action must not be accepted when the estimated remaining energy cannot satisfy the mission requirement and reserve.

---

## 11. Communication Rules

ECHO-SAR must operate edge-first. Internet connectivity must never be a hard dependency for core autonomous operation.

Communication states should include: `CONNECTED`, `DEGRADED`, `DISCONNECTED`.

When communication degrades: continue safe local operation where possible, reduce non-critical transmissions, prioritize critical alerts, buffer data locally, synchronize when connectivity returns.

4G should be treated as an enhancement rather than a dependency.

---

## 12. Technology Standards

### 12.1 Primary Languages

| Area | Standard |
|---|---|
| AI / Perception | Python |
| Autonomy | Python |
| High-frequency processing | C++ where required |
| Flight-controller level | C / C++ |
| Robotics communication | ROS 2 |
| Flight communication | MAVLink |

The implementation brief recommends Python for most AI/autonomy development and C++ where high-frequency processing requires it.

### 12.2 AI / Computer Vision

Preferred: PyTorch, OpenCV, NumPy, SciPy, ONNX Runtime.
Optional / specialized: PCL, Open3D, TensorRT.

Models should be optimized for edge deployment where necessary.

### 12.3 Robotics

Preferred robotics stack: ROS 2, TF2, Nav2, PX4, Pixhawk, MAVLink.

Nav2 should be reused for established navigation capabilities such as costmaps, obstacle layers, voxel layers, planners, controllers, and behavior-tree interfaces. Do not unnecessarily reimplement mature robotics infrastructure.

---

## 13. Python Coding Standards

### 13.1 Formatting

Python code must follow: PEP 8, clear naming, 4-space indentation, type hints for public interfaces, small focused functions, explicit error handling.

Example:

```python
def calculate_survivor_confidence(
    rgb_confidence: float,
    thermal_confidence: float,
) -> float:
    ...
```

### 13.2 Naming

```
snake_case      → variables/functions/modules
PascalCase      → classes
UPPER_CASE      → constants
```

Avoid unclear names such as `x`, `tmp`, `data2`, `foo` unless they are genuinely local mathematical variables.

---

## 14. C++ Coding Standards

C++ should be used where performance or high-frequency processing justifies it. Rules:

- Follow modern C++ practices.
- Prefer RAII.
- Avoid raw ownership where possible.
- Keep interfaces small.
- Avoid unnecessary global state.
- Document hardware-facing code.
- Separate hardware abstraction from business logic.

---

## 15. ROS 2 Rules

ROS 2 topics, services, and actions must have clearly defined ownership. Example:

```
/intelligence/survivor_events
/intelligence/hazard_events

/autonomy/mission_state
/autonomy/navigation_command

/flight/telemetry
/flight/status
```

Do not create duplicate topics for the same semantic information. Message definitions must remain stable and versioned when shared between repositories.

---

## 16. Inter-Repository Communication

Repositories must communicate using explicit message contracts.

**Intelligence → Autonomy:** Survivor Detection, Hazard Detection, Flood Region, Thermal Hotspot, Environmental Observation.

**Flight → Autonomy:** Position, Altitude, Velocity, Battery, GPS Quality, Flight State.

**Autonomy → Flight:** Waypoint, Velocity Command, Position Command, Takeoff, Landing, Return-to-Home, Emergency Action.

This separation prevents direct coupling between perception and physical control.

---

## 17. Message Standards

Every shared message should contain only information required by its consumer.

**Survivor Event:** `event_type: survivor_detection`, `timestamp`, `confidence`, `estimated_position`, `altitude`, `source_sensor`, `rgb_confidence`, `thermal_confidence`, `uncertainty`.

**Telemetry:** `timestamp`, `position`, `altitude`, `velocity`, `battery`, `gps_quality`, `flight_state`.

**Autonomy Command:** `timestamp`, `command_type`, `target_position`, `target_velocity`, `mission_id`, `reason`.

The implementation must preserve consistent schemas across the three repositories.

---

## 18. Logging and Replay

All critical system events must be logged. Logs should support: sensor replay, perception replay, mission replay, navigation debugging, failure analysis, performance evaluation.

The system should support offline replay of sensor streams so algorithms can be tested without repeatedly flying the drone.

---

## 19. Testing Rules

### 19.1 Test Before Flight

Development must progress through:

```
Unit Testing
      ↓
Offline Sensor Replay
      ↓
Simulation
      ↓
Software Integration
      ↓
Controlled Hardware Testing
      ↓
Controlled Flight
      ↓
Field Testing
```

Simulation and controlled testing should precede uncontrolled real-world deployment.

### 19.2 Safety-Critical Components

The following require dedicated testing: arming/disarming, takeoff, landing, return-to-home, battery failsafe, communication failsafe, GPS-loss handling, collision avoidance, geofence enforcement, command validation.

---

## 20. Project Structure

ECHO-SAR should maintain clear separation between repositories.

```
ECHO-SAR/
│
├── intelligence/
│   ├── perception/
│   │   ├── rgb/
│   │   ├── thermal/
│   │   ├── radar/
│   │   └── fusion/
│   │
│   ├── detection/
│   │   ├── survivor/
│   │   ├── hazard/
│   │   └── hotspot/
│   │
│   ├── localization/
│   ├── models/
│   ├── datasets/
│   ├── training/
│   ├── evaluation/
│   ├── inference/
│   ├── messages/
│   ├── tests/
│   └── configs/
│
├── autonomy/
│   ├── mission/
│   ├── search/
│   ├── mapping/
│   ├── localization/
│   ├── planning/
│   │   ├── global/
│   │   ├── local/
│   │   └── costmap/
│   │
│   ├── navigation/
│   ├── investigation/
│   ├── gps_denied/
│   ├── safety/
│   ├── messages/
│   ├── tests/
│   └── configs/
│
├── flight/
│   ├── mavlink/
│   ├── pixhawk/
│   ├── telemetry/
│   ├── gps/
│   ├── optical_flow/
│   ├── rangefinder/
│   ├── commands/
│   ├── failsafe/
│   ├── hardware/
│   ├── messages/
│   ├── tests/
│   └── configs/
│
├── interfaces/
│   ├── messages/
│   ├── schemas/
│   └── versioning/
│
├── simulation/
│   ├── worlds/
│   ├── scenarios/
│   ├── sensor_data/
│   └── configs/
│
├── tools/
│   ├── replay/
│   ├── visualization/
│   ├── calibration/
│   └── diagnostics/
│
├── docs/
│   ├── architecture.md
│   ├── prd.md
│   └── rules.md
│
└── README.md
```

The exact internal folder names may evolve, but responsibility boundaries must remain clear.

---

## 21. Dependency Rules

Dependencies must follow the architectural direction:

```
Intelligence
      ↓
Autonomy
      ↓
Flight
```

Avoid:

```
Intelligence ↔ Flight
```

or:

```
Autonomy → Intelligence internal implementation
```

Autonomy should consume standardized Intelligence outputs rather than importing internal perception implementation details. Flight should expose controlled interfaces rather than allowing Autonomy to manipulate hardware internals directly.

---

## 22. Configuration Rules

Do not hard-code: camera parameters, sensor calibration, detection thresholds, battery limits, geofence limits, search overlap, planner weights, communication parameters, flight limits.

Place configurable values in configuration files. Example:

```yaml
safety:
  max_velocity:
  max_altitude:
  min_battery_reserve:

perception:
  survivor_threshold:
  thermal_threshold:

planning:
  obstacle_weight:
  survivor_weight:
  battery_weight:
```

---

## 23. Documentation Rules

Every major module must document: purpose, inputs, outputs, dependencies, coordinate frames, failure conditions, configuration parameters, safety considerations.

Public interfaces must be documented before they are consumed by another repository.

---

## 24. Git and Version Control Rules

Use feature-based development. Example:

```
main
│
├── feature/survivor-detection
├── feature/thermal-fusion
├── feature/lidar-mapping
├── feature/search-planner
└── feature/gps-denied-navigation
```

Commit messages should describe the actual change.

Preferred:
```
feat: add thermal survivor fusion
fix: reject unsafe waypoint altitude
refactor: separate local planner interface
test: add GPS-loss navigation tests
docs: update autonomy message schema
```

Avoid: `update`, `changes`, `final`, `final2`, `latest`.

---

## 25. Pull Request Rules

Every significant change should include: description of the change, reason for the change, affected repository/module, testing performed, safety impact, configuration changes, interface/schema changes.

Changes affecting flight behavior require additional review before hardware testing.

---

## 26. Error Handling

Errors must be explicit. Do not silently ignore: sensor failures, invalid timestamps, invalid coordinates, lost GPS, invalid commands, missing telemetry, communication failures, model inference failures.

Use safe fallback behavior where appropriate. Example:

```
Sensor Failure
      ↓
Detect Failure
      ↓
Reduce Confidence / Change State
      ↓
Fallback
      ↓
Continue Safely or Abort Mission
```

---

## 27. Performance Rules

Performance optimization must be based on measurement. Do not optimize prematurely.

Measure: sensor processing latency, model inference latency, planner latency, message latency, CPU utilization, memory usage, GPU utilization where applicable, battery impact.

The Intelligence layer should target edge inference suitable for onboard deployment.

---

## 28. Reproducibility Rules

Every experiment must record: model version, dataset version, configuration, software version, hardware configuration, sensor calibration, environment/scenario, evaluation metrics.

AI results must be reproducible from recorded configurations and datasets.

---

## 29. Development Priorities

When making engineering decisions, use the following order:

```
Safety
  ↓
Correctness
  ↓
Reliability
  ↓
Maintainability
  ↓
Performance
  ↓
Optimization
```

A faster system that behaves incorrectly or unsafely is not an acceptable improvement.

---

## 30. Core Rule

Every implementation decision should preserve the fundamental ECHO-SAR separation:

```
┌───────────────────────────────────────┐
│             INTELLIGENCE              │
│       What does the drone see?        │
└──────────────────┬────────────────────┘
                   │
                   ▼
┌───────────────────────────────────────┐
│               AUTONOMY                │
│        What should the drone do?      │
└──────────────────┬────────────────────┘
                   │
                   ▼
┌───────────────────────────────────────┐
│                FLIGHT                 │
│      How is it safely executed?       │
└───────────────────────────────────────┘
```

The system should remain modular, explainable, testable, edge-first, safety-constrained, and reproducible throughout development.

This is intentionally written as a development governance document, complementing PRD.md and architecture.md rather than duplicating their architecture descriptions.
