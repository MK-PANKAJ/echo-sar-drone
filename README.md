# ECHO-SAR — Autonomous Search and Rescue Drone System

<div align="center">

![ECHO-SAR](https://img.shields.io/badge/ECHO--SAR-v0.1.0-blue)
![Python](https://img.shields.io/badge/Python-3.11+-green)
![ROS 2](https://img.shields.io/badge/ROS%202-Humble%2FJazzy-orange)
![ArduPilot](https://img.shields.io/badge/ArduPilot-4.5+-red)
![License](https://img.shields.io/badge/License-MIT-lightgrey)

**Edge-first, GPS-denied-capable, multi-sensor SAR drone system on dual Raspberry Pi 4.**

</div>

---

## Overview

ECHO-SAR is a fully autonomous Search and Rescue drone system capable of:
- **Autonomous area coverage** using boustrophedon, spiral, or expanding-square search patterns
- **Multi-sensor survivor detection** — RGB camera, 32×24 thermal (MLX90640), millimetre-wave radar (C4001)
- **Through-foliage detection** via micro-Doppler respiration analysis
- **Flood and fire hazard mapping** onto a real-time semantic map
- **GPS-denied operation** using optical flow + IMU dead-reckoning with reverse-path RTH
- **Full offline operation** — no internet or GCS required for mission execution

## Architecture

```
┌─────────────────────────────────────────────────────┐
│                    SLAVE PI 4                        │
│  Intelligence (perception, detection, fusion)        │
│  Autonomy     (mission, planning, safety)            │
└──────────────────┬──────────────────────────────────┘
                   │ ZeroMQ (ETH 192.168.10.x)
┌──────────────────▼──────────────────────────────────┐
│                   MASTER PI 4                        │
│  Flight   (MAVLink, command validator, watchdog)     │
└──────────────────┬──────────────────────────────────┘
                   │ UART 115200 baud (SERIAL2)
              ┌────▼────┐
              │ Prometheus-FC (H743) │ → ESCs → Motors
              └─────────┘
```

**Core principle:** *Intelligence understands the environment. Autonomy decides what to do. Flight safely executes the decision.*

AI/ML outputs **never directly command motors**. Every command passes through the deterministic `SafetyCommandValidator` before reaching Prometheus-FC.

## Hardware

| Component | Specification | Pi |
|-----------|--------------|-----|
| Companion computer | Raspberry Pi 4 Model B (4GB) × 2 | — |
| Flight controller | Prometheus-FC (ArduCopter V4.8.0-dev, STM32H743) | Master |
| RGB camera | Arducam IMX477 / RPi Camera M3 | Slave |
| Thermal camera | Melexis MLX90640 (32×24, I2C) | Slave |
| LiDAR | YDLIDAR X2 (360°, 8m, USB) | Slave |
| Radar | C4001 24GHz FMCW (UART) | Slave |
| Rangefinder | Benewake TFmini-S (UART) | Master |
| Optical Flow | PX4FLOW / PMW3901 (SPI) | Master |
| GPS | u-blox NEO-M8N × 2 | Both |
| 4G Modem | A7600C1 LTE (USB) | Master |
| Frame | 450mm quad (or equivalent) | — |
| Battery | 4S LiPo 5200mAh | — |

## Repository Structure

```
drone/
├── echo-sar-intelligence/     # Slave Pi: perception, detection, mapping
│   ├── src/echo_sar_intelligence/
│   │   ├── perception/        # LiDAR, thermal, GPS, radar, optical flow drivers
│   │   ├── detection/         # Flood, fire, survivor classifier
│   │   ├── mapping/           # 7-layer semantic map
│   │   ├── localization/      # Camera-to-world geo-localization
│   │   └── ros/nodes/         # ROS 2 Intelligence node
│   └── tests/
│
├── echo-sar-autonomy/         # Slave Pi: mission planning, safety
│   ├── src/echo_sar_autonomy/
│   │   ├── mission/           # Mission manager (state machine)
│   │   ├── planning/          # A*, coverage, trajectory, obstacle avoider
│   │   ├── safety/            # Geofence, command validator
│   │   ├── battery/           # Energy model, RTH feasibility
│   │   ├── localization/      # GPS-denied estimator (flow + IMU fusion)
│   │   ├── communication/     # GCS link manager
│   │   ├── logging/           # Mission data logger
│   │   └── ros/nodes/         # ROS 2 Autonomy node
│   └── tests/
│
├── echo-sar-flight/           # Master Pi: flight control, safety gate
│   ├── src/echo_sar_flight/
│   │   ├── flight/            # MAVLink commands (arm, takeoff, RTH…)
│   │   ├── safety/            # Command validator (10-layer), health monitor
│   │   ├── hardware/          # TFmini, PMW3901 drivers
│   │   ├── companion/         # Slave watchdog, ZeroMQ bridge
│   │   └── ros/nodes/         # ROS 2 Flight node
│   └── tests/
│
├── interfaces/                # ROS 2 interface definitions (.msg, .srv)
│   ├── msg/
│   └── srv/
│
├── simulation/                # Gazebo simulation
│   ├── worlds/                # SAR outdoor world
│   ├── models/                # Drone SDF model
│   └── launch/                # ROS 2 launch files
│
├── deploy/                    # Deployment
│   ├── scripts/               # setup_master.sh, setup_slave.sh, preflight_check.py
│   └── systemd/               # echo-sar-master.service, echo-sar-slave.service
│
├── tests/                     # Integration tests
├── conftest.py                # Shared pytest fixtures
└── pytest.ini                 # Test configuration
```

## Quick Start

### Simulation

```bash
# 1. Install ROS 2 Humble + Gazebo Garden
# 2. Clone and build
cd ~/ros2_ws/src
cp -r /path/to/drone .
cd ~/ros2_ws
colcon build --symlink-install

# 3. Launch simulation
source install/setup.bash
ros2 launch echo_sar_flight simulation/launch/sar_simulation.launch.py
```

### Raspberry Pi Deployment

```bash
# On Master Pi:
sudo ./deploy/scripts/setup_master.sh
sudo reboot
sudo systemctl start echo-sar-master

# On Slave Pi:
sudo ./deploy/scripts/setup_slave.sh
sudo reboot
sudo systemctl start echo-sar-slave

# Pre-flight check:
python3 deploy/scripts/preflight_check.py --slave-ip 192.168.10.2
```

### Running Tests

```bash
# All tests (excluding hardware/simulation):
pytest -m "not hardware and not simulation and not ros2"

# Specific package:
pytest echo-sar-autonomy/tests/ -v

# Integration tests:
pytest tests/test_integration.py -v
```

## Safety Design

| Layer | Mechanism | Location |
|-------|-----------|----------|
| 1 | AI output never commands motors | Architecture |
| 2 | Slave watchdog → RTH on heartbeat loss (3s) | Master Pi |
| 3 | SafetyCommandValidator (10 checks) | Master Pi |
| 4 | Geofence enforcement | Slave Pi |
| 5 | Battery emergency → LAND | Both |
| 6 | GPS-denied → reverse-path RTH | Slave Pi |
| 7 | Prometheus-FC hardware failsafe (FS_GCS_ENABLE, Dual IMU/Baro EKF) | Prometheus-FC |
| 8 | RC override always available | Pilot |

## License

MIT License — see [LICENSE](LICENSE) for details.
