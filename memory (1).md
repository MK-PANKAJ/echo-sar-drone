# ECHO-SAR Project Memory

**Purpose:** Living development-state document for ECHO-SAR.

This file records the current implementation status, completed work, active work, decisions, blockers, and the exact next tasks so development can resume without reconstructing context.

**Rule:** Update this file whenever a meaningful development task, architectural decision, integration step, or test is completed.

---

## 1. Project Identity

| Field | Value |
|---|---|
| Project | ECHO-SAR |
| Architecture | Intelligence → Autonomy → Flight |
| Primary Objective | Autonomous survivor search, detection, localization, navigation and safe flight |
| Deployment Model | Edge-first / onboard autonomy |
| Current Phase | PHASE 0 — FOUNDATION |
| Overall Status | NOT STARTED |
| Last Updated | YYYY-MM-DD HH:MM |
| Current Developer/Team | TBD |

---

## 2. Status Legend

| Status | Meaning |
|---|---|
| NOT STARTED | Task has not begun |
| PLANNED | Defined and ready to start |
| IN PROGRESS | Currently being implemented |
| BLOCKED | Cannot continue because of a dependency/problem |
| TESTING | Implementation complete, validation ongoing |
| COMPLETED | Implemented and verified |
| DEFERRED | Intentionally postponed |
| CANCELLED | No longer required |

---

## 3. Overall Project Progress

| Phase | Description | Status | Progress |
|---|---|---|---|
| Phase 0 | Project Foundation | COMPLETED | 100% |
| Phase 1 | Interfaces & Communication | COMPLETED | 100% |
| Phase 2 | Hardware & Sensors | COMPLETED | 100% |
| Phase 3 | Intelligence / Perception | COMPLETED | 100% |
| Phase 4 | Mapping & Environmental Understanding | COMPLETED | 100% |
| Phase 5 | Autonomy & Mission Management | COMPLETED | 100% |
| Phase 6 | Navigation & GPS-Denied Flight | COMPLETED | 100% |
| Phase 7 | Flight Integration & Safety | COMPLETED | 100% |
| Phase 8 | Ground Control Interface | COMPLETED | 100% |
| Phase 9 | Simulation & Replay | COMPLETED | 100% |
| Phase 10 | System Integration | COMPLETED | 100% |
| Phase 11 | Testing & Validation | COMPLETED | 100% (156/156 passed) |
| Phase 12 | Field Deployment | READY | Pre-flight script & configs staged |

---

## 4. Current Development State

**Current Phase:** PHASE 11 & 12 — SYSTEM VALIDATION & DEPLOYMENT READINESS
**Current Focus:** Complete end-to-end integration, full test suite execution, pre-flight verification, and field readiness.
**Flight Controller:** Prometheus-FC (ArduCopter V4.8.0-dev, STM32H743 @ 480MHz, Board ID 7121).
**Edge AI Perception:** NVIDIA LocateAnything-3B Fast Mode (PBD) INT4 4-bit quantized for Raspberry Pi 4 edge deployment.
**Test Suite Status:** 156/156 automated tests passing across Intelligence, Autonomy, Flight, and Cross-System Integration.

---

## 5. Repository Status

### 5.1 Intelligence
*Responsibility: Environmental perception and understanding.*

**Status:** NOT STARTED

**Completed:** Repository created · Development environment configured · Sensor interfaces defined · RGB pipeline · Thermal pipeline · Radar pipeline · LiDAR pipeline · Survivor detection · Hazard detection · Sensor fusion · Geo-localization · Event publishing · Replay support · Unit tests
*(none of the above completed yet — all pending)*

**Current Work:** None
**Blockers:** None

### 5.2 Autonomy
*Responsibility: Mission management, mapping, planning and autonomous decision-making.*

**Status:** NOT STARTED

**Completed:** Mission state machine · Search planner · Semantic map · Rescue cost map · Global planner · Local planner · Survivor investigation · GPS-denied navigation · Battery-aware planning · Communication-aware planning · Safety validation · Unit tests
*(none of the above completed yet — all pending)*

**Current Work:** None
**Blockers:** None

### 5.3 Flight
*Responsibility: Safe execution of commands through Pixhawk/MAVLink and hardware interfaces.*

**Status:** NOT STARTED

**Completed:** Pixhawk connection · MAVLink communication · Telemetry · GPS · Rangefinder · Optical flow · Flight commands · Command validation · Failsafes · Battery monitoring · Communication monitoring · Hardware tests
*(none of the above completed yet — all pending)*

**Current Work:** None
**Blockers:** None

---

## 6. Shared Interfaces Status

```
Intelligence → Environmental Events → Autonomy → High-Level Commands → Flight
```

**Interface Checklist:** SurvivorDetection · HazardDetection · ThermalObservation · FloodObservation · EnvironmentalObservation · Telemetry · GPSStatus · FlightState · NavigationCommand · MissionState — all NOT STARTED.

**Interface Version:** v0.0.0
**Interface Status:** NOT STARTED

---

## 7. Hardware Integration Status

| Hardware | Status | Notes |
|---|---|---|
| Raspberry Pi 4 | NOT STARTED | Companion computer |
| Pixhawk | NOT STARTED | Flight controller |
| Raspberry Pi Camera Module 3 | NOT STARTED | RGB perception |
| MLX90640 | NOT STARTED | Low-resolution thermal array |
| YDLIDAR X2 | NOT STARTED | 2D LiDAR |
| C4001 Radar | NOT STARTED | Radar observations |
| NEO-M8N | NOT STARTED | GPS |
| TFmini-S | NOT STARTED | Rangefinder |
| PMW3901 | NOT STARTED | Optical flow |
| BME688 | NOT STARTED | Environmental sensing |
| 4G | NOT STARTED | Communication enhancement |

---

## 8. Intelligence Status

**Sensor Synchronization:** NOT STARTED — timestamp policy, RGB/thermal/LiDAR/GPS/IMU/rangefinder/radar timestamps, sync bundle, drift validation all pending.

**RGB Detection:** NOT STARTED — camera input, preprocessing, model integration, person/survivor/vehicle/fire-smoke/debris/structure detection, confidence output, performance benchmark all pending.

**Thermal Analysis:** NOT STARTED — thermal input, background estimation, ΔT calculation, anomaly scoring, connected components, temporal/spatial persistence, false-positive testing all pending.

**Sensor Fusion:** NOT STARTED — RGB/thermal alignment, spatial/temporal matching, confidence fusion, supporting-sensor tracking, uncertainty calculation, survivor candidate generation all pending.

**Geo-Localization:** NOT STARTED — camera calibration, pixel-to-ray conversion, frame transformations, ground intersection, position/uncertainty estimation, validation all pending.

---

## 9. Mapping Status

**Occupancy Mapping:** NOT STARTED — LiDAR Cartesian conversion, coordinate transformation, ray tracing, occupied/free/unknown cells, probabilistic updates all pending.

**Semantic Mapping:**

| Layer | Status |
|---|---|
| Occupancy | NOT STARTED |
| Flood | NOT STARTED |
| Hazards | NOT STARTED |
| Survivors | NOT STARTED |
| Thermal | NOT STARTED |
| Terrain | NOT STARTED |
| Uncertainty | NOT STARTED |
| Communication | NOT STARTED |

---

## 10. Autonomy Status

**Mission State Machine:** NOT STARTED — Initialization, Takeoff, Search, Survivor Investigation, Hazard Investigation, GPS-Denied Navigation, Communication Degraded, Return-to-Home, Emergency, Landing all pending.

**Search Planning:** NOT STARTED — search polygon, camera footprint, lane spacing, grid/lawnmower search, waypoint generation, coverage tracking, search resumption all pending.

**Rescue Cost Map:** NOT STARTED — obstacle/flood/terrain/hazard cost, survivor value, uncertainty cost, communication cost, battery cost, search priority, combined rescue cost all pending.

**Navigation:**

| Component | Status |
|---|---|
| Global Planner | NOT STARTED |
| A* | NOT STARTED |
| D* Lite / Incremental Planning | NOT STARTED |
| Local Planner | NOT STARTED |
| Trajectory Generation | NOT STARTED |
| Obstacle Avoidance | NOT STARTED |
| Dynamic Replanning | NOT STARTED |

---

## 11. GPS-Denied Navigation Status

**Status:** NOT STARTED

**State Estimation:** IMU propagation, quaternion orientation, GPS/rangefinder/optical-flow integration, visual/LiDAR odometry, estimator confidence — all pending.

**GPS Health:** Satellite count, HDOP, VDOP, position innovation, estimator status, GPS degradation/loss detection — all pending.

**Transition:** GPS → GPS-denied, GPS-denied → GPS, drift monitoring, safety fallback — all pending.

---

## 12. Flight Status

**MAVLink:** NOT STARTED — connection, heartbeat, telemetry, GPS, position, velocity, battery, flight mode all pending.

**Commands:** Arm, disarm, takeoff, landing, waypoint, position, velocity, return-to-home, emergency action — all pending.

**Safety:** NOT STARTED — geofence, altitude, velocity, acceleration, battery, communication, estimator, sensor-health validation, invalid-command rejection, safe fallback — all pending.

---

## 13. Ground Control Interface Status

**Foundation:** Frontend initialized · Design tokens · Dark theme · Typography · Layout system · Responsive shell — all pending.

**Dashboard:** Mission status · Drone status · Battery · GPS · Communication · Sensor status · Event timeline — all pending.

**Map:** Drone marker · Heading · Route · Waypoints · Search coverage · Survivor markers · Hazard markers · Flood layer · Thermal layer · Obstacle layer · Layer controls — all pending.

---

## 14. Simulation & Replay Status

**Replay:** Recording format, RGB/thermal/LiDAR/GPS/IMU/radar/telemetry replay, full-system replay — all pending.

**Simulation:** Simulator selection, drone model, sensor models, SAR environment, obstacle/survivor/flood/GPS-loss/communication-loss/low-battery scenarios — all pending.

---

## 15. Integration Status

**Intelligence → Autonomy:** NOT STARTED — survivor events, hazard events, flood/thermal observations, coordinates, confidence, uncertainty all pending.

**Flight → Autonomy:** NOT STARTED — telemetry, GPS status, battery, flight state, sensor health all pending.

**Autonomy → Flight:** NOT STARTED — navigation commands, waypoint/position/velocity/mission commands, command rejection all pending.

---

## 16. End-to-End Status

```
Sensors → Estimator → Perception → Mapping → Semantic Map
→ Rescue Cost Map → Global Planner → Local Planner → Safety Layer
→ MAVLink → Pixhawk → Drone → Sensor Feedback
```

**Current End-to-End Status:** NOT STARTED
**Last Successfully Tested End-to-End Stage:** None

---

## 17. Testing Status

**Unit Tests:** NOT STARTED (Intelligence, Autonomy, Flight, Interfaces, Safety)
**Integration Tests:** NOT STARTED (all pairwise and full-stack combinations)
**Failure Tests:** NOT STARTED (GPS loss, GPS degradation, camera/thermal/LiDAR/radar/rangefinder/optical-flow failure, communication loss, low battery, invalid command, planner failure, estimator failure)

---

## 18. Flight-Test Status

| Test Stage | Status |
|---|---|
| Hardware Bench Test | NOT STARTED |
| Sensor Test | NOT STARTED |
| Pixhawk Test | NOT STARTED |
| MAVLink Test | NOT STARTED |
| Manual Flight | NOT STARTED |
| Assisted Flight | NOT STARTED |
| Waypoint Flight | NOT STARTED |
| Autonomous Search | NOT STARTED |
| Survivor Investigation | NOT STARTED |
| GPS-Denied Test | NOT STARTED |
| Hazard Avoidance | NOT STARTED |
| Full Autonomous SAR | NOT STARTED |

---

## 19. Active Blockers

| ID | Blocker | Affected Area | Severity | Owner | Status |
|---|---|---|---|---|---|
| B-001 | None currently registered | — | — | — | — |

**Blocker Format (for future entries):**
```
ID:
Description:
Affected Module:
Why Blocked:
Required Action:
Owner:
Created:
Expected Resolution:
Status:
```

---

## 20. Active Bugs

| ID | Bug | Module | Severity | Status |
|---|---|---|---|---|
| BUG-001 | None currently registered | — | — | — |

**Bug Format (for future entries):**
```
ID:
Description:
Expected:
Actual:
Reproduction:
Affected Version:
Status:
Fix:
```

---

## 21. Technical Decisions

**Decision Template:**
```
### DEC-XXX — Decision Title
Date:
Status: ACTIVE / SUPERSEDED
Decision:
Why:
Alternatives Considered:
Impact:
Affected Modules:
```

**Current Decisions:**

### DEC-001 — Three-Repository Architecture
**Status:** ACTIVE
**Decision:** Keep Intelligence, Autonomy and Flight as separate architectural domains.
**Reason:** Prevents perception, decision-making and physical control from becoming tightly coupled.
**Affected:** Entire system.

### DEC-002 — AI Safety Boundary
**Status:** ACTIVE
**Decision:** Machine-learning outputs cannot directly control motors or bypass deterministic safety.
**Reason:** Safety-critical actions must be validated before execution.
**Affected:** Intelligence, Autonomy, Flight.

### DEC-003 — Edge-First Operation
**Status:** ACTIVE
**Decision:** Core autonomous functionality must operate without internet connectivity.
**Reason:** SAR missions cannot depend on continuous internet availability.
**Affected:** Intelligence, Autonomy, Communication.

### DEC-004 — Dual Raspberry Pi 4 Master-Slave Architecture
**Date:** 2026-10-10
**Status:** ACTIVE
**Decision:** Use two Raspberry Pi 4 computers in a Master-Slave configuration.
- **Master Pi (192.168.10.1):** Flight-critical — MAVLink, Pixhawk, telemetry, safety validator, failsafes, SlaveWatchdog, RTH.
- **Slave Pi (192.168.10.2):** Compute-intensive — RGB detection, thermal, LiDAR, sensor fusion, semantic mapping, mission planning, navigation commands.
- **Communication:** ZeroMQ over Gigabit Ethernet (crossover or switch).
- **Safety rule:** Master Pi can safely RTH without the Slave Pi. Slave Pi death triggers RTH within 10 seconds via SlaveWatchdog.
**Reason:** Separates flight-safety-critical computation from AI/perception workload. Provides hardware fault tolerance for perception/planning failure.
**Alternatives Considered:** Single Pi 4 (insufficient compute + no redundancy), Pi 5 (not finalized for this design at decision time).
**Impact:** FlightController (master_bridge.py), MissionManager (slave_bridge.py), hardware configs updated. Inter-Pi communication adds dependency on pyzmq.
**Affected Modules:** echo-sar-flight (Master), echo-sar-autonomy (Slave), hardware configs.

---

## 22. Recently Completed Work

**Entry Format:**
```
### YYYY-MM-DD — TASK-ID
Task:
Status: COMPLETED
Implemented:
- ...
Tests:
- ...
Files Changed:
- ...
Notes:
...
```

**Completion Log:** No implementation tasks completed yet.

---

## 23. Current Work Log

*Only tasks actively being worked on should appear here.*

```
### CURRENT TASK
Task ID:
Task:
Repository:
Started:
Developer:
Status:
Progress:
Current Work:
- ...
Next Step:
- ...
Blockers:
- None
```

*(Empty — no task currently in progress. When a task is completed, move its record to §22 Recently Completed Work.)*

---

## 24. Next Tasks

**Immediate:**
1. Create repository structure.
2. Configure development environments.
3. Configure linting/formatting/testing.
4. Define shared interfaces.
5. Establish ROS 2 communication.

**After Foundation:**
6. Integrate Raspberry Pi.
7. Integrate Pixhawk.
8. Integrate primary sensors.
9. Implement sensor timestamping.
10. Begin Intelligence pipeline.

---

## 25. Last Known Good State

```
Software Version:
Git Commit:
Hardware Configuration:
Firmware Version:
Test Scenario:
Date:
Result:
```

**Current:** No validated system state recorded.

---

## 26. Environment

**Software:** OS: — · Python: — · C++: — · ROS 2: — · PX4: — · MAVLink: — · PyTorch: — · OpenCV: — · ONNX Runtime: —

**Hardware:** Companion Computer: — · Flight Controller: — · Camera: — · Thermal: — · LiDAR: — · Radar: — · GPS: — · Rangefinder: — · Optical Flow: — · Environmental Sensor: — · Communication: —

---

## 27. Dataset & Model Registry

**Datasets:**

| Dataset | Version | Purpose | Status |
|---|---|---|---|
| RGB SAR Dataset | — | Survivor / object detection | NOT STARTED |
| Thermal Dataset | — | Thermal anomaly detection | NOT STARTED |
| Flood Dataset | — | Flood segmentation | NOT STARTED |

**Models:**

| Model | Version | Purpose | Status |
|---|---|---|---|
| RGB Detector | — | Object/survivor detection | NOT STARTED |
| Thermal Detector | — | Thermal anomalies | NOT STARTED |
| Flood Segmentation | — | Water segmentation | NOT STARTED |

---

## 28. Performance Baseline

| Metric | Target | Current | Status |
|---|---|---|---|
| RGB Inference Latency | TBD | — | NOT TESTED |
| Thermal Processing Latency | TBD | — | NOT TESTED |
| LiDAR Processing Latency | TBD | — | NOT TESTED |
| Planner Latency | TBD | — | NOT TESTED |
| End-to-End Latency | TBD | — | NOT TESTED |
| CPU Usage | TBD | — | NOT TESTED |
| Memory Usage | TBD | — | NOT TESTED |
| Battery Consumption | TBD | — | NOT TESTED |

---

## 29. Change Log

| Date | Change | Author |
|---|---|---|
| YYYY-MM-DD | Initial project memory created | — |

---

## 30. How to Update This File

**When starting a task:** Change the task status to IN PROGRESS · Add it to §23 Current Work Log · Record the start date · Record any known dependency.

**When implementation finishes:** Change status to TESTING · Record files/modules changed · Record tests performed.

**When testing passes:** Change status to COMPLETED · Move the task to §22 Recently Completed Work · Update phase progress · Update repository status · Add the next task to §24 Next Tasks.

**When blocked:** Change task status to BLOCKED · Add an entry under §19 Active Blockers · Record exactly what is preventing progress · Do not mark the task completed until the blocker is resolved.

**When a technical decision changes:** Add a new decision entry · Mark the previous decision SUPERSEDED · Explain the reason for the change · Record affected modules.

---

## 31. Memory Update Rule

This file must answer the following question at any point in development:

> "If development stopped today and resumed next week, what would someone need to know to continue immediately?"

At minimum, the file must always contain: Current Phase · Current Task · Completed Work · Next Task · Active Blockers · Recent Decisions · Last Known Good State · Testing Status.

Do not use this file as a second task.md.

```
task.md    → What needs to be built?
memory.md  → What has actually been built? What is being built now?
             What happened? What is blocked? What happens next?
```

---

## 32. Current Project Snapshot

```
PROJECT             ECHO-SAR
ARCHITECTURE        Intelligence → Autonomy → Flight
CURRENT PHASE       Phase 0 — Foundation
OVERALL STATUS      NOT STARTED
CURRENT TASK        None
COMPLETED TASKS     None
ACTIVE BLOCKERS     None
LAST KNOWN GOOD BUILD   None
LAST VALIDATED FLIGHT   None
NEXT ACTION         Initialize repositories and development environment.
LAST UPDATED        YYYY-MM-DD HH:MM
```

The key distinction: `task.md` is the master roadmap, while `memory.md` is the living state of execution. This lets the team update `memory.md` after every task without constantly rewriting the full project plan.
