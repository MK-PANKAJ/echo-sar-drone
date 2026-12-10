# ECHO-SAR — Dual Raspberry Pi 4 Hardware Architecture

## Overview

ECHO-SAR uses two Raspberry Pi 4 computers in a **Master-Slave** configuration.

```
┌──────────────────────────────────────────────────────────────┐
│                         DRONE                                │
│                                                              │
│  ┌─────────────────────────┐   ┌──────────────────────────┐  │
│  │   MASTER PI (Pi-1)      │   │   SLAVE PI (Pi-2)        │  │
│  │                         │   │                          │  │
│  │  Flight-Critical        │◄──┤  Compute-Intensive       │  │
│  │  ─────────────          │   │  ─────────────────       │  │
│  │  MAVLink / Pixhawk      │   │  RGB Detection (YOLO)    │  │
│  │  Flight Commands        │   │  Thermal Processing      │  │
│  │  Telemetry              │   │  LiDAR Mapping           │  │
│  │  GPS Monitoring         │   │  Sensor Fusion           │  │
│  │  Battery Monitoring     │   │  Geo-Localization        │  │
│  │  Failsafes              │   │  Semantic Mapping        │  │
│  │  Safety Validator       │   │  Mission Planning        │  │
│  │  Return-to-Home         │   │  Path Planning           │  │
│  │  Slave Watchdog ──────► │   │  Cost Map                │  │
│  │  Basic Hover Hold       │   │  Survivor Investigation  │  │
│  │                         │   │                          │  │
│  └────────────┬────────────┘   └──────────────────────────┘  │
│               │ Gigabit Ethernet (crossover / switch)         │
│               │ Protocol: ZeroMQ over TCP                     │
│               │                                               │
│               ▼                                               │
│  ┌────────────────────────┐                                   │
│  │    Pixhawk / PX4       │                                   │
│  │  (UART: /dev/ttyAMA0)  │                                   │
│  └────────────┬───────────┘                                   │
│               │ MAVLink                                        │
│               ▼                                               │
│          Motors / ESCs                                        │
└──────────────────────────────────────────────────────────────┘
```

---

## Design Principle: Flight Safety Independence

> **The Master Pi must be able to safely return the drone home without the Slave Pi.**

The Slave Pi can fail completely (power loss, crash, hardware fault) and the drone must:
1. Detect the failure within the watchdog timeout.
2. Immediately command Return-to-Home (or safe hover).
3. Execute the RTH independently using only GPS + Pixhawk.
4. Land safely without any Slave Pi involvement.

---

## Master Pi (Pi-1) — Flight-Critical

### Responsibilities

| Responsibility | Always Available (Slave Dead) |
|---|---|
| MAVLink ↔ Pixhawk connection | ✅ Yes |
| Heartbeat monitoring | ✅ Yes |
| Flight telemetry reception | ✅ Yes |
| GPS monitoring | ✅ Yes |
| Battery monitoring | ✅ Yes |
| Safety command validation | ✅ Yes |
| Return-to-Home command | ✅ Yes |
| Emergency land command | ✅ Yes |
| Failsafe execution | ✅ Yes |
| Slave Pi heartbeat monitoring | ✅ Yes |
| Basic hover hold (no nav commands) | ✅ Yes |
| Receiving navigation commands from Slave | ✅ When slave alive |
| Forwarding perception events to GCS | ✅ When slave alive |

### Hardware Connections (Master Pi)

```
Master Pi GPIO/Ports:
    UART (/dev/ttyAMA0) ──────► Pixhawk (MAVLink @ 921600 baud)
    Ethernet (eth0)    ──────► Slave Pi (ZeroMQ, 192.168.10.1)
    GPIO               ──────► Pixhawk Companion Port
    USB                ──────► 4G Modem (A7600C1) — optional
    ELRS               ──────► via Pixhawk SBUS
```

### Static IP: `192.168.10.1`

---

## Slave Pi (Pi-2) — Compute Node

### Responsibilities

| Responsibility | Degraded if Slave Dead |
|---|---|
| RGB camera (YOLO inference) | ❌ Lost |
| Thermal processing (MLX90640) | ❌ Lost |
| LiDAR mapping (YDLIDAR X2) | ❌ Lost |
| Radar processing (C4001) | ❌ Lost |
| Sensor fusion | ❌ Lost |
| Survivor detection events | ❌ Lost |
| Semantic map | ❌ Lost |
| Mission state machine | ❌ Lost |
| Search planner | ❌ Lost |
| Rescue cost map | ❌ Lost |
| Navigation commands to Master | ❌ Lost |

> **When slave is dead:** The drone reverts to RTH mode automatically.
> **Search mission capability is lost, but the drone survives.**

### Hardware Connections (Slave Pi)

```
Slave Pi GPIO/Ports:
    CSI (Camera Port)  ──────► Raspberry Pi Camera Module 3 (RGB)
    I2C (GPIO 2/3)     ──────► MLX90640 (Thermal Sensor)
    USB / UART         ──────► YDLIDAR X2 (LiDAR)
    UART / SPI         ──────► C4001 Radar
    Ethernet (eth0)    ──────► Master Pi (ZeroMQ, 192.168.10.2)
    UART               ──────► NEO-M8N GPS (secondary/reference)
```

### Static IP: `192.168.10.2`

---

## Inter-Pi Communication

### Protocol: ZeroMQ over Ethernet

**Why ZeroMQ:**
- Sub-millisecond latency on local Ethernet.
- Built-in message framing and reconnection.
- Publisher/Subscriber pattern maps to sensor event streams.
- Request/Reply for command acknowledgement.
- Language-agnostic (Python, C++ both supported).

### Topic Map

| Direction | Topic | Rate | Content |
|---|---|---|---|
| Slave → Master | `NAVIGATION_COMMAND` | ~10 Hz | Waypoint / velocity command |
| Slave → Master | `SURVIVOR_DETECTION` | On event | SurvivorDetection event |
| Slave → Master | `HAZARD_DETECTION` | On event | HazardDetection event |
| Slave → Master | `SLAVE_HEARTBEAT` | 1 Hz | Slave liveness ping |
| Master → Slave | `TELEMETRY` | 10 Hz | FlightTelemetry state |
| Master → Slave | `MISSION_COMMAND` | On event | Start/Stop/RTH from GCS |
| Master → Slave | `MASTER_HEARTBEAT` | 1 Hz | Master liveness ping |

### Ports

| Port | Direction | Use |
|---|---|---|
| 5550 | Slave PUB → Master SUB | Navigation commands, detections, heartbeat |
| 5551 | Master PUB → Slave SUB | Telemetry, mission commands, heartbeat |

---

## Slave Failure Detection & Recovery

### Watchdog

The **Master Pi** runs a `SlaveWatchdog` that monitors the `SLAVE_HEARTBEAT` topic.

```
Normal Operation:
    Slave publishes HEARTBEAT every 1 second.
    Master watchdog resets 5-second timer on each HEARTBEAT received.

Failure Detection:
    If no HEARTBEAT received in 5 seconds → SLAVE_DEGRADED warning.
    If no HEARTBEAT received in 10 seconds → SLAVE_DEAD → RTH triggered.

Recovery:
    If HEARTBEAT resumes → SLAVE_RECONNECTED → resume normal operation.
    Navigation commands from Slave resume automatically.
```

### Failure Response

```
SLAVE_DEAD event
    ↓
Master checks: is drone in air?
    ├─ YES: Is GPS healthy?
    │         ├─ YES: Command RTH via MAVLink
    │         └─ NO:  Command HOLD/HOVER, alert GCS
    └─ NO:  Log event, wait for slave recovery or operator input
```

---

## Power Architecture

```
Battery
  │
  ├── PDB ──── ESCs ──── Motors
  │
  ├── 5V BEC ─── Pixhawk
  │
  ├── 5V/3A ─── Master Pi 4     ← Always powered with drone
  │
  └── 5V/3A ─── Slave Pi 4      ← Can be powered via separate BEC
                                    Allows power cycling without drone restart
```

> **Recommendation:** Power the Master Pi and Pixhawk from the same BEC/regulator.
> The Slave Pi can use a separate power rail so it can be safely power-cycled.

---

## Boot Sequence

```
1. Power ON
2. Master Pi boots → starts MAVLink watchdog → connects to Pixhawk
3. Slave Pi boots → starts perception pipeline → starts heartbeat publisher
4. Master Pi detects Slave heartbeat → enables navigation command receiver
5. Full system operational
```

If the Slave Pi fails to boot within 30 seconds, the Master proceeds with RTH-only mode and alerts the GCS.

---

## Configuration

```yaml
# configs/hardware.yaml (Master Pi)
companion:
  role: master
  master_ip: "192.168.10.1"
  slave_ip: "192.168.10.2"
  nav_command_port: 5550
  telemetry_publish_port: 5551
  slave_heartbeat_timeout_s: 10.0
  slave_heartbeat_warn_s: 5.0
  slave_reconnect_wait_s: 30.0

# configs/hardware.yaml (Slave Pi)
companion:
  role: slave
  master_ip: "192.168.10.1"
  slave_ip: "192.168.10.2"
  nav_command_port: 5550
  telemetry_subscribe_port: 5551
  heartbeat_interval_s: 1.0
```
