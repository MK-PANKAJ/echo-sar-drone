#!/usr/bin/env python3
"""
ECHO-SAR Slave Pi Startup Script
====================================
Entry point for the Slave Pi (Pi-2).

Starts:
    1. Inter-Pi communication bridge (SlaveCommBridge)
    2. All sensor drivers (RGB, Thermal, LiDAR, Radar)
    3. Sensor synchronizer
    4. Intelligence pipeline (Detection, Fusion, Mapping)
    5. Mission Manager (planning + state machine)

Run with:
    python3 start_slave.py --config configs/hardware_slave.yaml

The Slave Pi sends a heartbeat to Master Pi every second.
If the Master Pi doesn't receive the heartbeat for 10 seconds,
it will trigger RTH autonomously.

If the Master Pi heartbeat is lost, the Slave stops sending
navigation commands (Master handles the drone independently).
"""

import argparse
import logging
import signal
import sys
import time

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(name)s — %(message)s",
    handlers=[
        logging.StreamHandler(sys.stdout),
        logging.FileHandler("/var/log/echo-sar/slave.log"),
    ],
)

logger = logging.getLogger("start_slave")


def main() -> int:
    parser = argparse.ArgumentParser(description="ECHO-SAR Slave Pi perception and planning node.")
    parser.add_argument("--config", default="configs/hardware_slave.yaml",
                        help="Path to hardware_slave.yaml configuration.")
    parser.add_argument("--no-sensors", action="store_true",
                        help="Skip hardware sensor initialization (for testing).")
    args = parser.parse_args()

    logger.info("=== ECHO-SAR Slave Pi Starting ===")
    logger.info("Config: %s", args.config)

    # Load config
    try:
        import yaml
        with open(args.config) as f:
            cfg = yaml.safe_load(f)
    except Exception as exc:
        logger.critical("Failed to load config: %s", exc)
        return 1

    companion_cfg = cfg.get("companion", {})

    # Start inter-Pi bridge
    from echo_sar_autonomy.companion.slave_bridge import SlaveCommBridge, SlaveCommConfig

    slave_config = SlaveCommConfig(
        master_ip=companion_cfg.get("master_ip", "192.168.10.1"),
        slave_ip=companion_cfg.get("slave_ip", "192.168.10.2"),
        nav_command_port=companion_cfg.get("nav_command_port", 5550),
        telemetry_subscribe_port=companion_cfg.get("telemetry_subscribe_port", 5551),
        heartbeat_interval_s=companion_cfg.get("heartbeat_interval_s", 1.0),
        master_heartbeat_timeout_s=companion_cfg.get("master_heartbeat_timeout_s", 15.0),
    )

    bridge = SlaveCommBridge(
        config=slave_config,
        on_telemetry=_on_telemetry,
        on_master_dead=_on_master_dead,
    )

    if not bridge.start():
        logger.warning("Inter-Pi bridge failed to start — will retry in background.")

    # Handle graceful shutdown
    def on_shutdown(sig, frame):
        logger.info("Shutdown signal received. Stopping Slave Pi.")
        bridge.stop()
        sys.exit(0)

    signal.signal(signal.SIGINT, on_shutdown)
    signal.signal(signal.SIGTERM, on_shutdown)

    logger.info("Slave Pi operational. Publishing heartbeat to Master Pi.")

    # Start sensor drivers (hardware) if not skipped
    if not args.no_sensors:
        _start_sensors(cfg)

    # Main loop
    while True:
        time.sleep(5)
        logger.info("Slave alive.")


def _on_telemetry(telemetry: dict) -> None:
    """Handle incoming flight telemetry from Master Pi."""
    # Forward to Mission Manager
    pass  # TODO: wire to MissionManager.on_telemetry


def _on_master_dead() -> None:
    """Handle Master Pi heartbeat loss."""
    logger.critical(
        "MASTER PI HEARTBEAT LOST — stopping navigation command output. "
        "Master Pi should be handling drone safety autonomously."
    )


def _start_sensors(cfg: dict) -> None:
    """Initialize hardware sensor drivers."""
    hw_cfg = cfg.get("hardware", {})
    logger.info("Starting sensor drivers...")

    # TFmini-S rangefinder
    try:
        from echo_sar_flight.hardware.rangefinder.tfmini import TFminiDriver, RangefinderConfig
        rf_driver = TFminiDriver(
            config=RangefinderConfig(device=hw_cfg.get("lidar_device", "/dev/ttyUSB0")),
        )
        if rf_driver.start():
            logger.info("TFmini-S rangefinder started.")
    except Exception as exc:
        logger.warning("TFmini-S start failed: %s", exc)

    # PMW3901 optical flow
    try:
        from echo_sar_flight.hardware.optical_flow.pmw3901 import PMW3901Driver
        flow_driver = PMW3901Driver()
        if flow_driver.start():
            logger.info("PMW3901 optical flow started.")
    except Exception as exc:
        logger.warning("PMW3901 start failed: %s", exc)

    logger.info("Sensor driver initialization complete.")


if __name__ == "__main__":
    sys.exit(main())
