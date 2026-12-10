# ECHO-SAR — System Architecture

## 1. High-Level Architecture

ECHO-SAR is a modular autonomous search-and-rescue drone system composed of three primary software repositories:

1. **ECHO-SAR Intelligence**
   - Perception
   - Machine learning
   - Computer vision
   - Sensor processing
   - Sensor fusion
   - Survivor and hazard detection
   - Geo-localization
   - Semantic mapping

2. **ECHO-SAR Autonomy**
   - State estimation
   - Mission management
   - Search planning
   - Rescue cost-map generation
   - Path planning
   - Obstacle avoidance
   - GPS-denied navigation
   - Dynamic replanning
   - Autonomous decision making

3. **ECHO-SAR Flight**
   - Pixhawk communication
   - MAVLink
   - Hardware interfaces
   - Flight commands
   - Telemetry
   - Safety validation
   - Failsafe behaviour

The architectural principle is:

> **Intelligence answers: "What is the drone seeing?"**
> **Autonomy answers: "What should the drone do?"**
> **Flight answers: "How can the drone safely execute it?"**

This separation prevents perception, autonomous decision-making, and physical flight control from becoming tightly coupled.

---

## 2. High-Level System Flow

```
┌──────────────────────────────────────────────────────────────┐
│                         DRONE SENSORS                        │
│                                                              │
│ RGB Camera │ Thermal │ LiDAR │ Radar │ GPS │ IMU │ Range    │
└─────────────────────────────┬────────────────────────────────┘
                              │
                              │ Sensor Data
                              ▼
┌──────────────────────────────────────────────────────────────┐
│                    ECHO-SAR INTELLIGENCE                     │
│                                                              │
│ Sensor Synchronization                                       │
│        ↓                                                     │
│ Computer Vision / ML                                         │
│        ↓                                                     │
│ RGB + Thermal Fusion                                         │
│        ↓                                                     │
│ Survivor / Hazard Detection                                  │
│        ↓                                                     │
│ Geo-Localization                                             │
│        ↓                                                     │
│ Semantic Mapping                                             │
└─────────────────────────────┬────────────────────────────────┘
                              │
                              │ Perception Events
                              │ Semantic Map
                              │ Detections
                              ▼
┌──────────────────────────────────────────────────────────────┐
│                     ECHO-SAR AUTONOMY                        │
│                                                              │
│ State Estimation                                             │
│        ↓                                                     │
│ Environment Representation                                   │
│        ↓                                                     │
│ Rescue Cost Map                                              │
│        ↓                                                     │
│ Mission Manager                                              │
│        ↓                                                     │
│ Search / Global Planner                                      │
│        ↓                                                     │
│ Local Planner / Obstacle Avoidance                           │
│        ↓                                                     │
│ Trajectory Generation                                        │
│        ↓                                                     │
│ Deterministic Safety Layer                                   │
└─────────────────────────────┬────────────────────────────────┘
                              │
                              │ Validated Commands
                              ▼
┌──────────────────────────────────────────────────────────────┐
│                       ECHO-SAR FLIGHT                        │
│                                                              │
│ Command Validation                                           │
│        ↓                                                     │
│ MAVLink                                                       │
│        ↓                                                     │
│ Pixhawk / PX4                                                │
│        ↓                                                     │
│ Motors / ESCs / Flight Hardware                              │
│                                                              │
│ Telemetry + Safety + Failsafes                               │
└─────────────────────────────┬────────────────────────────────┘
                              │
                              │ Telemetry / State
                              └───────────────► Feedback
```

The system therefore operates as a continuous feedback loop:

```
Sense → Estimate → Map → Understand → Prioritize → Plan → Validate → Fly → Observe Again
  └───────────────────────────────────────────────────────────────────────────────►
```

This continuous loop is the intended final operating model of ECHO-SAR.

---

## 3. Architectural Layers

### 3.1 Hardware & Flight Layer

The lowest layer contains the physical drone and flight controller.

**Responsibilities:** Low-level flight control · Motor/ESC control · Flight modes · Sensor interfaces (GPS, IMU, rangefinder, optical flow) · Telemetry · Failsafe behaviour.

**Main Components:** Pixhawk / PX4 · Raspberry Pi 4 · GPS · IMU · TFmini-S · PMW3901 · ELRS · Motors / ESCs.

The Raspberry Pi operates as the companion computer while Pixhawk remains responsible for core flight-control functions.

### 3.2 Intelligence Layer

The Intelligence layer converts raw sensor data into structured information.

**Responsibilities:** Sensor synchronization · RGB processing · Thermal processing · LiDAR processing · Radar processing where applicable · Object detection · Survivor detection · Flood detection · Fire/hotspot detection · Sensor fusion · Confidence estimation · Geo-tagging · Semantic map generation · Dataset preparation · Model training · Model evaluation · Edge inference.

The Intelligence layer must not directly control motors or issue low-level flight commands.

### 3.3 Autonomy Layer

The Autonomy layer consumes perception outputs and determines what the drone should do next.

**Responsibilities:** State estimation · Mission management · Search-area planning · Coverage planning · Survivor investigation · Hazard investigation · Rescue cost-map generation · Global path planning · Local planning · Obstacle avoidance · GPS-denied navigation · Dynamic replanning · Battery-aware planning · Communication-aware decisions · Safety validation.

The autonomy system should maintain both global and local environmental representations.

---

## 4. Repository Architecture

ECHO-SAR should be implemented as three independent repositories.

```
ECHO-SAR/
│
├── echo-sar-intelligence/
│
├── echo-sar-autonomy/
│
└── echo-sar-flight/
```

The repositories communicate through standardized interfaces rather than sharing internal implementation details.

---

## 5. ECHO-SAR Intelligence Architecture

```
Sensors
   │
   ▼
Sensor Synchronization
   │
   ├─────────────┐
   ▼             ▼
RGB Pipeline   Thermal Pipeline
   │             │
   └──────┬──────┘
          ▼
     Sensor Fusion
          │
          ▼
   Detection Engine
          │
     ┌────┼─────────┐
     ▼    ▼         ▼
 Survivor Flood   Hazard
 Detection        Detection
     │    │         │
     └────┼─────────┘
          ▼
    Geo-Localization
          │
          ▼
    Semantic Map
          │
          ▼
    Event Interface
```

**Key Outputs:** `SurvivorDetection` · `HazardDetection` · `FloodRegion` · `ThermalAnomaly` · `ObstacleObservation` · `SemanticMapUpdate`

---

## 6. ECHO-SAR Autonomy Architecture

```
                ┌─────────────────────┐
                │ Intelligence Events │
                └──────────┬──────────┘
                           │
                           ▼
                 ┌──────────────────┐
                 │ Semantic Map      │
                 │ + Telemetry       │
                 └────────┬─────────┘
                          │
                          ▼
                 ┌──────────────────┐
                 │ State Estimator   │
                 └────────┬─────────┘
                          │
                          ▼
                 ┌──────────────────┐
                 │ Rescue Cost Map   │
                 └────────┬─────────┘
                          │
              ┌───────────┴───────────┐
              ▼                       ▼
      Global Mission Planner     Local Planner
              │                       │
              └───────────┬───────────┘
                          ▼
                 Trajectory Generator
                          │
                          ▼
                 Safety Validation
                          │
                          ▼
                  Flight Command
```

The central planning concept is the **ECHO-SAR Fusion Planner**, which combines obstacles, terrain, hazards, flood regions, uncertainty, communication, battery state, survivor value, and search priority into the planning process.

---

## 7. ECHO-SAR Flight Architecture

```
             Autonomy Command
                    │
                    ▼
          ┌────────────────────┐
          │ Command Validator  │
          └─────────┬──────────┘
                    │
             Safety Checks
                    │
                    ▼
               MAVLink
                    │
                    ▼
              Pixhawk / PX4
                    │
          ┌─────────┼─────────┐
          ▼         ▼         ▼
        Motors     Sensors   Flight State
                              │
                              ▼
                         Telemetry
                              │
                              └──────► Autonomy
```

The Flight layer acts as the protected boundary between high-level autonomy and physical aircraft control.

---

## 8. Inter-Repository Communication

The three repositories shall communicate using common message schemas.

### 8.1 Survivor Detection Message
```yaml
event_type: survivor_detection
timestamp: <timestamp>
confidence: <float>
position:
  latitude: <float>
  longitude: <float>
  altitude: <float>

rgb_confidence: <float>
thermal_confidence: <float>

sensor_sources:
  - rgb
  - thermal

uncertainty:
  position: <float>
```

### 8.2 Flight Telemetry Message
```yaml
timestamp: <timestamp>

position:
  latitude: <float>
  longitude: <float>
  altitude: <float>

velocity:
  x: <float>
  y: <float>
  z: <float>

battery:
  voltage: <float>
  current: <float>
  remaining: <float>

gps:
  quality: <float>

flight_mode: <string>
```

### 8.3 Autonomy Command Message
```yaml
command_type: <string>

mission_id: <string>

target:
  latitude: <float>
  longitude: <float>
  altitude: <float>

velocity:
  x: <float>
  y: <float>
  z: <float>

reason: <string>
timestamp: <timestamp>
```

These interfaces ensure that repositories remain independent and testable.

---

## 9. Technology Stack

### 9.1 Programming Languages

| Area | Technology |
|---|---|
| AI / Perception | Python |
| Autonomy | Python |
| High-frequency processing | C++ |
| Flight Controller | PX4 / C/C++ ecosystem |
| Robotics Middleware | ROS 2 |
| Flight Communication | MAVLink |

Python is the primary development language for Intelligence and Autonomy, while C++ may be introduced where high-frequency processing requires it.

### 9.2 AI / Machine Learning

| Component | Technology |
|---|---|
| Deep Learning | PyTorch |
| Object Detection | YOLO-family models |
| Computer Vision | OpenCV |
| Numerical Processing | NumPy |
| Scientific Computing | SciPy |
| Model Deployment | ONNX Runtime |
| Point Cloud Processing | PCL / Open3D |

The implementation brief explicitly identifies PyTorch, OpenCV, NumPy, SciPy, ONNX Runtime and PCL/Open3D as part of the intended technology ecosystem.

### 9.3 Robotics

| Component | Technology |
|---|---|
| Middleware | ROS 2 |
| Transform Management | TF2 |
| Navigation | Nav2 |
| Global Planning | A* initially |
| Incremental Planning | D* Lite / equivalent |
| Mapping | Occupancy / voxel representations |
| Localization | PX4 EKF2 + external sources |

Nav2 is intended to provide reusable capabilities such as costmaps, obstacle layers, voxel layers, planners, controllers, and behaviour-tree interfaces rather than rebuilding all robotics infrastructure from scratch.

### 9.4 Flight & Hardware

| Component | Technology / Hardware |
|---|---|
| Companion Computer | Raspberry Pi 4 |
| Flight Controller | Pixhawk-class controller |
| Flight Stack | PX4 |
| Communication | MAVLink |
| GPS | NEO-M8N |
| Rangefinder | TFmini-S |
| Optical Flow | PMW3901 |
| RGB | Raspberry Pi Camera Module 3 |
| Thermal | MLX90640 |
| LiDAR | YDLIDAR X2 |
| Radar | C4001 |
| Remote Link | ELRS |
| Cellular | A7600C1 4G |

The hardware/software architecture identifies Raspberry Pi 4 as the companion computer and Pixhawk as the low-level flight-control platform, with the listed sensors divided between the two systems.

---

## 10. Folder Structure

The recommended top-level project structure is:

```
ECHO-SAR/
│
├── README.md
├── PRD.md
├── ARCHITECTURE.md
├── CONTRIBUTING.md
├── LICENSE
│
├── docs/
│   ├── system/
│   │   ├── architecture.md
│   │   ├── data-flow.md
│   │   └── safety.md
│   │
│   ├── interfaces/
│   │   ├── messages.md
│   │   ├── telemetry.md
│   │   └── commands.md
│   │
│   └── testing/
│       ├── simulation.md
│       └── flight-testing.md
│
├── echo-sar-intelligence/
│   │
│   ├── README.md
│   ├── package.xml
│   ├── pyproject.toml
│   │
│   ├── src/
│   │   └── echo_sar_intelligence/
│   │       │
│   │       ├── perception/
│   │       │   ├── rgb/
│   │       │   ├── thermal/
│   │       │   ├── lidar/
│   │       │   └── radar/
│   │       │
│   │       ├── detection/
│   │       │   ├── survivor/
│   │       │   ├── hazard/
│   │       │   ├── flood/
│   │       │   └── fire/
│   │       │
│   │       ├── fusion/
│   │       │   ├── rgb_thermal.py
│   │       │   └── confidence.py
│   │       │
│   │       ├── localization/
│   │       │   ├── geo_projection.py
│   │       │   └── uncertainty.py
│   │       │
│   │       ├── mapping/
│   │       │   ├── semantic_map.py
│   │       │   ├── occupancy.py
│   │       │   └── elevation.py
│   │       │
│   │       ├── models/
│   │       │   ├── training/
│   │       │   ├── inference/
│   │       │   └── export/
│   │       │
│   │       ├── ros/
│   │       │   ├── nodes/
│   │       │   ├── publishers/
│   │       │   └── subscribers/
│   │       │
│   │       └── utils/
│   │
│   ├── models/
│   ├── configs/
│   ├── datasets/
│   ├── launch/
│   ├── tests/
│   └── scripts/
│
│
├── echo-sar-autonomy/
│   │
│   ├── README.md
│   ├── package.xml
│   ├── pyproject.toml
│   │
│   ├── src/
│   │   └── echo_sar_autonomy/
│   │       │
│   │       ├── mission/
│   │       │   ├── manager.py
│   │       │   ├── state_machine.py
│   │       │   └── states/
│   │       │
│   │       ├── planning/
│   │       │   ├── coverage/
│   │       │   ├── global/
│   │       │   ├── local/
│   │       │   └── replanning/
│   │       │
│   │       ├── costmap/
│   │       │   ├── rescue_costmap.py
│   │       │   ├── obstacle_layer.py
│   │       │   ├── flood_layer.py
│   │       │   ├── hazard_layer.py
│   │       │   └── survivor_layer.py
│   │       │
│   │       ├── localization/
│   │       │   ├── gps.py
│   │       │   ├── optical_flow.py
│   │       │   ├── visual_odometry.py
│   │       │   └── gps_denied.py
│   │       │
│   │       ├── mapping/
│   │       │   ├── local_map.py
│   │       │   ├── global_map.py
│   │       │   └── occupancy.py
│   │       │
│   │       ├── trajectory/
│   │       │   ├── generator.py
│   │       │   ├── smoothing.py
│   │       │   └── constraints.py
│   │       │
│   │       ├── safety/
│   │       │   ├── validator.py
│   │       │   ├── geofence.py
│   │       │   └── failsafe.py
│   │       │
│   │       ├── battery/
│   │       │   └── energy_model.py
│   │       │
│   │       ├── communication/
│   │       │   └── link_manager.py
│   │       │
│   │       ├── ros/
│   │       │   ├── nodes/
│   │       │   ├── publishers/
│   │       │   └── subscribers/
│   │       │
│   │       └── utils/
│   │
│   ├── configs/
│   ├── launch/
│   ├── tests/
│   └── scripts/
│
│
├── echo-sar-flight/
│   │
│   ├── README.md
│   ├── package.xml
│   ├── pyproject.toml
│   │
│   ├── src/
│   │   └── echo_sar_flight/
│   │       │
│   │       ├── mavlink/
│   │       │   ├── connection.py
│   │       │   ├── commands.py
│   │       │   └── telemetry.py
│   │       │
│   │       ├── pixhawk/
│   │       │   ├── interface.py
│   │       │   └── modes.py
│   │       │
│   │       ├── hardware/
│   │       │   ├── gps/
│   │       │   ├── rangefinder/
│   │       │   ├── optical_flow/
│   │       │   └── telemetry/
│   │       │
│   │       ├── safety/
│   │       │   ├── command_validator.py
│   │       │   ├── failsafe.py
│   │       │   └── health_monitor.py
│   │       │
│   │       ├── flight/
│   │       │   ├── arm.py
│   │       │   ├── takeoff.py
│   │       │   ├── landing.py
│   │       │   └── return_home.py
│   │       │
│   │       ├── ros/
│   │       │   ├── nodes/
│   │       │   ├── publishers/
│   │       │   └── subscribers/
│   │       │
│   │       └── utils/
│   │
│   ├── configs/
│   ├── launch/
│   ├── tests/
│   └── scripts/
│
│
├── interfaces/
│   ├── msg/
│   │   ├── SurvivorDetection.msg
│   │   ├── HazardDetection.msg
│   │   ├── ThermalAnomaly.msg
│   │   ├── FloodRegion.msg
│   │   ├── SemanticMapUpdate.msg
│   │   ├── FlightTelemetry.msg
│   │   └── AutonomyCommand.msg
│   │
│   ├── srv/
│   │   └── MissionCommand.srv
│   │
│   └── action/
│       ├── ExecuteMission.action
│       └── InvestigateTarget.action
│
├── simulation/
│   ├── worlds/
│   ├── models/
│   ├── launch/
│   └── configs/
│
├── data/
│   ├── raw/
│   ├── processed/
│   ├── recordings/
│   └── maps/
│
└── tools/
    ├── replay/
    ├── calibration/
    ├── dataset/
    └── evaluation/
```

---

## 11. Interface Ownership

To prevent tight coupling, each repository should own a clearly defined responsibility.

| Component | Owner | Output |
|---|---|---|
| RGB processing | Intelligence | RGB observations |
| Thermal processing | Intelligence | Thermal observations |
| Survivor detection | Intelligence | Survivor events |
| Flood detection | Intelligence | Flood map layer |
| Fire/hotspot detection | Intelligence | Hazard events |
| Sensor fusion | Intelligence | Fused detections |
| Geo-localization | Intelligence | Geo-tagged events |
| Semantic map | Intelligence | Environmental information |
| Mission manager | Autonomy | Mission state |
| Search planner | Autonomy | Search route |
| Rescue cost map | Autonomy | Planning costs |
| Global planner | Autonomy | Global path |
| Local planner | Autonomy | Local trajectory |
| GPS-denied navigation | Autonomy | Local pose |
| Safety validation | Autonomy / Flight boundary | Validated command |
| MAVLink | Flight | Flight-controller communication |
| Pixhawk | Flight | Physical flight execution |
| Failsafes | Flight | Safe fallback behaviour |

---

## 12. Data Flow

```
                    SENSOR DATA
                        │
                        ▼
              ┌───────────────────┐
              │   Intelligence    │
              └─────────┬─────────┘
                        │
       ┌────────────────┼────────────────┐
       │                │                │
       ▼                ▼                ▼
  Detections      Semantic Map      Observations
       │                │                │
       └────────────────┼────────────────┘
                        ▼
              ┌───────────────────┐
              │     Autonomy      │
              └─────────┬─────────┘
                        │
                 Mission Command
                        │
                        ▼
              ┌───────────────────┐
              │      Flight       │
              └─────────┬─────────┘
                        │
                      MAVLink
                        │
                        ▼
                    Pixhawk
                        │
                        ▼
                     Drone
                        │
                        │
                    Telemetry
                        │
                        └──────────────► Autonomy
```

---

## 13. Safety Architecture

Safety is implemented as a layered boundary.

```
AI / ML
   │
   ▼
High-Level Autonomy
   │
   ▼
Trajectory / Command
   │
   ▼
┌────────────────────────────┐
│ Deterministic Safety Layer │
│                            │
│ Collision                  │
│ Geofence                   │
│ Velocity                   │
│ Acceleration               │
│ Altitude                   │
│ Battery                    │
│ Localization Confidence    │
│ Communication State        │
└──────────────┬─────────────┘
               │
               ▼
            MAVLink
               │
               ▼
            Pixhawk
```

The AI must never directly control motors. AI-generated navigation output must be validated before being passed to the Flight layer.

---

## 14. Deployment Architecture

```
┌────────────────────────────────────────────────────┐
│                    DRONE                           │
│                                                    │
│  ┌──────────────────────┐                          │
│  │ Raspberry Pi 4       │                          │
│  │                      │                          │
│  │ Intelligence         │                          │
│  │ Autonomy             │                          │
│  │ ROS 2                │                          │
│  │ MAVLink Companion    │                          │
│  └──────────┬───────────┘                          │
│             │                                      │
│             │ MAVLink                              │
│             ▼                                      │
│  ┌──────────────────────┐                          │
│  │ Pixhawk / PX4        │                          │
│  │                      │                          │
│  │ Flight Control       │                          │
│  │ Estimation           │                          │
│  │ Failsafes             │                          │
│  └──────────┬───────────┘                          │
│             │                                      │
│             ▼                                      │
│        Motors / ESCs                               │
│                                                    │
└────────────────────────────────────────────────────┘
                     │
                     │ 4G / Telemetry
                     ▼
┌────────────────────────────────────────────────────┐
│                  GROUND SYSTEM                     │
│                                                    │
│ Mission Monitoring                                │
│ Telemetry                                          │
│ Survivor Locations                                 │
│ Hazard Alerts                                      │
│ Map Visualization                                  │
│ Mission Status                                     │
└────────────────────────────────────────────────────┘
```

The drone is intended to remain capable of core autonomous operation without internet connectivity; 4G is treated as a communication enhancement rather than an autonomy dependency.

---

## 15. Architectural Principles

1. **Separation of Concerns** — Intelligence, Autonomy, and Flight must remain independently testable.
2. **Edge-First** — Critical perception, navigation, mapping, and safety functions must operate onboard.
3. **AI for Perception, Algorithms for Control** — Machine learning should primarily handle perception, while estimation, mapping, planning, and safety use appropriate deterministic or probabilistic methods.
4. **Safety Above Autonomy** — No autonomous component may bypass the Flight safety boundary.
5. **Continuous Feedback** — The system must continuously update its environmental representation and re-evaluate its mission.
6. **Simulation Before Flight** — New autonomy and perception capabilities should first be validated in simulation or through recorded-data replay.
7. **Standardized Interfaces** — Repositories communicate through defined ROS 2 messages/interfaces rather than internal implementation dependencies.
8. **Hardware-Aware Design** — Models and algorithms must be evaluated against the actual computational and sensing capabilities of the onboard hardware.

---

## 16. Final Architecture Summary

The ECHO-SAR architecture can be summarized in three layers:

```
┌────────────────────────────────────┐
│          INTELLIGENCE              │
│                                    │
│ "What am I seeing?"                │
│                                    │
│ AI • Vision • Thermal • Fusion     │
│ Detection • Geo-localization       │
│ Semantic Mapping                   │
└─────────────────┬──────────────────┘
                  │
                  ▼
┌────────────────────────────────────┐
│            AUTONOMY                │
│                                    │
│ "What should I do?"                │
│                                    │
│ Mapping • Mission • Planning       │
│ Search • Navigation • Replanning   │
│ Cost Maps • Safety                 │
└─────────────────┬──────────────────┘
                  │
                  ▼
┌────────────────────────────────────┐
│             FLIGHT                │
│                                    │
│ "How do I safely do it?"           │
│                                    │
│ MAVLink • Pixhawk • PX4            │
│ Telemetry • Hardware • Failsafes   │
└────────────────────────────────────┘
```

This three-layer architecture allows ECHO-SAR to evolve its perception, autonomous planning, and flight-control capabilities independently while integrating them into one continuous autonomous search-and-rescue system.
