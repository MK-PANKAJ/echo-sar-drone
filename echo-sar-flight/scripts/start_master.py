#!/usr/bin/env python3
"""
ECHO-SAR Master Pi Startup Script
====================================
Entry point for the Master Pi (Pi-1).

Starts:
    1. MAVLink connection to Pixhawk
    2. Slave Pi watchdog
    3. Inter-Pi communication bridge
    4. Health monitor
    5. Flight commands interface
    6. (Optionally) GCS communication

Run with:
    python3 start_master.py --config configs/hardware_master.yaml

On boot (add to systemd or rc.local):
    sudo python3 /home/pi/echo-sar/echo-sar-flight/scripts/start_master.py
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
        logging.FileHandler("/var/log/echo-sar/master.log"),
    ],
)

logger = logging.getLogger("start_master")


def main() -> int:
    parser = argparse.ArgumentParser(description="ECHO-SAR Master Pi flight controller.")
    parser.add_argument("--config", default="configs/hardware_master.yaml",
                        help="Path to hardware_master.yaml configuration.")
    parser.add_argument("--simulate", action="store_true",
                        help="Use UDP MAVLink connection instead of UART (for simulation).")
    args = parser.parse_args()

    logger.info("=== ECHO-SAR Master Pi Starting ===")
    logger.info("Config: %s", args.config)

    # Load config
    try:
        import yaml
        with open(args.config) as f:
            cfg = yaml.safe_load(f)
    except Exception as exc:
        logger.critical("Failed to load config: %s", exc)
        return 1

    # Configure MAVLink connection
    from echo_sar_flight.mavlink.connection import MAVLinkConfig
    from echo_sar_flight.companion.master_bridge import InterPiConfig
    from echo_sar_flight.flight_controller import FlightControllerConfig, MasterFlightController

    mavlink_config = MAVLinkConfig(
        connection_string=(
            "udp:0.0.0.0:14550" if args.simulate
            else cfg.get("mavlink", {}).get("connection_string", "/dev/ttyAMA0,921600")
        ),
        heartbeat_timeout_s=cfg.get("mavlink", {}).get("heartbeat_timeout_s", 3.0),
    )

    companion_cfg = cfg.get("companion", {})
    inter_pi_config = InterPiConfig(
        master_ip=companion_cfg.get("master_ip", "192.168.10.1"),
        slave_ip=companion_cfg.get("slave_ip", "192.168.10.2"),
        nav_command_port=companion_cfg.get("nav_command_port", 5550),
        telemetry_publish_port=companion_cfg.get("telemetry_publish_port", 5551),
        slave_heartbeat_warn_s=companion_cfg.get("slave_heartbeat_warn_s", 5.0),
        slave_heartbeat_timeout_s=companion_cfg.get("slave_heartbeat_timeout_s", 10.0),
    )

    fc_config = FlightControllerConfig(
        mavlink=mavlink_config,
        inter_pi=inter_pi_config,
    )

    controller = MasterFlightController(config=fc_config)

    # Handle graceful shutdown
    def on_shutdown(sig, frame):
        logger.info("Shutdown signal received (%s). Landing and stopping.", sig)
        try:
            controller.command_return_to_home("Shutdown signal received.")
        except Exception:
            pass
        controller.stop()
        sys.exit(0)

    signal.signal(signal.SIGINT, on_shutdown)
    signal.signal(signal.SIGTERM, on_shutdown)

    # Start the controller
    if not controller.start():
        logger.critical("Master Flight Controller failed to start.")
        return 1

    logger.info("Master Pi operational. Monitoring Slave Pi and Pixhawk.")
    logger.info("Press Ctrl+C to initiate graceful shutdown.")

    # Main loop — keep alive and periodic health log
    while True:
        time.sleep(10)
        logger.info("Master alive. Heartbeat running.")


if __name__ == "__main__":
    sys.exit(main())
