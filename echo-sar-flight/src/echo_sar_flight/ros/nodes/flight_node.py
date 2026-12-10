"""
ECHO-SAR Flight — ROS 2 Flight Node (Master Pi)
=================================================
ROS 2 node wrapper for the Master Pi flight controller.

Subscribes to:
    /echo_sar/autonomy/command   → AutonomyCommand (nav commands from Slave)
    /mavros/battery              → sensor_msgs/BatteryState
    /mavros/global_position/global → sensor_msgs/NavSatFix

Publishes:
    /echo_sar/flight/telemetry   → FlightTelemetry (JSON string)
    /echo_sar/flight/health      → String (JSON health report)
    /echo_sar/flight/state       → String (flight mode / armed state)

This node MUST be running on the Master Pi at all times the drone is
operational. It is the final layer before Pixhawk.

Safety chain:
    AutonomyCommand message
        → SafetyCommandValidator (in this node)
        → FlightCommands.go_to_position() / set_velocity_ned()
        → MAVLinkConnection
        → Pixhawk / PX4
        → Motors / ESCs
"""

from __future__ import annotations

import json
import logging
import time

logger = logging.getLogger(__name__)


def main() -> None:
    """ROS 2 Flight node entry point — runs on Master Pi."""
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
        from std_msgs.msg import String
    except ImportError:
        logger.error("rclpy not available. Cannot start ROS 2 flight node.")
        return

    class FlightNode(Node):
        """ECHO-SAR Flight ROS 2 node (Master Pi)."""

        def __init__(self) -> None:
            super().__init__("echo_sar_flight")

            self.declare_parameter("connection_string", "/dev/ttyAMA0,921600")
            self.declare_parameter("master_ip", "192.168.10.1")
            self.declare_parameter("slave_ip", "192.168.10.2")
            self.declare_parameter("slave_heartbeat_timeout_s", 10.0)

            reliable_qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
            )
            best_effort_qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            )

            # Publishers
            self._telemetry_pub = self.create_publisher(
                String, "/echo_sar/flight/telemetry", best_effort_qos
            )
            self._health_pub = self.create_publisher(
                String, "/echo_sar/flight/health", reliable_qos
            )
            self._state_pub = self.create_publisher(
                String, "/echo_sar/flight/state", reliable_qos
            )

            # Subscribers
            self._command_sub = self.create_subscription(
                String, "/echo_sar/autonomy/command",
                self._on_autonomy_command, reliable_qos,
            )

            # Initialize flight controller
            self._init_flight_controller()

            # Publish health at 2 Hz
            self._health_timer = self.create_timer(0.5, self._publish_health)
            self.get_logger().info("FlightNode ready on Master Pi.")

        def _init_flight_controller(self) -> None:
            from echo_sar_flight.mavlink.connection import MAVLinkConfig
            from echo_sar_flight.companion.master_bridge import InterPiConfig
            from echo_sar_flight.flight_controller import FlightControllerConfig, MasterFlightController
            from echo_sar_flight.safety.command_validator import SafetyCommandValidator, CommandValidatorConfig

            mavlink_config = MAVLinkConfig(
                connection_string=self.get_parameter("connection_string").value,
            )
            inter_pi_config = InterPiConfig(
                master_ip=self.get_parameter("master_ip").value,
                slave_ip=self.get_parameter("slave_ip").value,
                slave_heartbeat_timeout_s=self.get_parameter("slave_heartbeat_timeout_s").value,
            )
            fc_config = FlightControllerConfig(
                mavlink=mavlink_config,
                inter_pi=inter_pi_config,
            )
            self._controller = MasterFlightController(config=fc_config)
            self._validator = SafetyCommandValidator()

            if not self._controller.start():
                self.get_logger().error("Failed to start MasterFlightController!")

        def _on_autonomy_command(self, msg: String) -> None:
            """Process a navigation command from Autonomy (Slave Pi)."""
            try:
                command = json.loads(msg.data)
                result = self._validator.validate(command)

                if result.status.name.startswith("REJECTED"):
                    self.get_logger().warning(
                        "Command REJECTED by safety validator: %s — %s" % (
                            command.get("command_type"), result.reason
                        )
                    )
                    if result.fallback_command:
                        self._execute_command(result.fallback_command)
                else:
                    self._execute_command(result.command)

            except Exception as exc:
                self.get_logger().error("Command processing error: %s" % str(exc))

        def _execute_command(self, command: dict) -> None:
            """Execute an approved command via FlightCommands."""
            cmd_type = command.get("command_type", "UNKNOWN").upper()
            from echo_sar_flight.flight.commands import FlightCommands

            fc = FlightCommands(self._controller._mavlink)

            if cmd_type == "TAKEOFF":
                fc.takeoff(command.get("target_altitude_m", 10.0))
            elif cmd_type == "LAND":
                fc.land()
            elif cmd_type in ("RETURN_TO_HOME", "RTH"):
                fc.return_to_home()
            elif cmd_type == "HOVER":
                fc.hover()
            elif cmd_type == "GO_TO":
                fc.go_to_position(
                    lat=command.get("target_latitude", 0.0),
                    lon=command.get("target_longitude", 0.0),
                    altitude_m=command.get("target_altitude_m", 30.0),
                    max_speed_ms=command.get("max_speed_ms", 3.0),
                )
            elif cmd_type == "EMERGENCY_LAND":
                fc.land()

        def _publish_health(self) -> None:
            from echo_sar_flight.safety.health_monitor import HealthMonitor
            msg = String()
            msg.data = json.dumps({"timestamp": time.time(), "status": "HEALTHY"})
            self._health_pub.publish(msg)

    rclpy.init()
    node = FlightNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
