"""
ECHO-SAR Autonomy — ROS 2 Autonomy Node
=========================================
ROS 2 node wrapper for the Mission Manager, planner, and safety systems.

Subscribes to:
    /echo_sar/intelligence/survivor_detection → SurvivorDetection events
    /echo_sar/intelligence/hazard_detection   → HazardDetection events
    /echo_sar/intelligence/flood_region       → FloodRegion events
    /echo_sar/flight/telemetry               → FlightTelemetry

Publishes:
    /echo_sar/autonomy/command               → AutonomyCommand (nav commands)
    /echo_sar/autonomy/mission_state         → String (current state name)
    /echo_sar/autonomy/health                → String (JSON health report)

Services:
    /echo_sar/autonomy/mission_command       → MissionCommand.srv
        Accepts: START, STOP, ABORT, PAUSE, RESUME from GCS or operator

Actions:
    /echo_sar/autonomy/execute_mission       → ExecuteMission.action
        Accepts mission parameters, provides feedback and result.
"""

from __future__ import annotations

import json
import logging
import time

logger = logging.getLogger(__name__)


def main() -> None:
    """ROS 2 Autonomy node entry point."""
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
        from std_msgs.msg import String
    except ImportError:
        logger.error("rclpy not available. Cannot start ROS 2 autonomy node.")
        return

    class AutonomyNode(Node):
        """ECHO-SAR Autonomy ROS 2 node."""

        def __init__(self) -> None:
            super().__init__("echo_sar_autonomy")

            self.declare_parameter("search_altitude_m", 30.0)
            self.declare_parameter("search_speed_ms", 3.0)
            self.declare_parameter("home_latitude", 0.0)
            self.declare_parameter("home_longitude", 0.0)
            self.declare_parameter("max_battery_return_pct", 30.0)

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
            self._command_pub = self.create_publisher(
                String, "/echo_sar/autonomy/command", reliable_qos
            )
            self._state_pub = self.create_publisher(
                String, "/echo_sar/autonomy/mission_state", reliable_qos
            )

            # Subscribers
            self._survivor_sub = self.create_subscription(
                String, "/echo_sar/intelligence/survivor_detection",
                self._on_survivor, reliable_qos,
            )
            self._hazard_sub = self.create_subscription(
                String, "/echo_sar/intelligence/hazard_detection",
                self._on_hazard, reliable_qos,
            )
            self._telemetry_sub = self.create_subscription(
                String, "/echo_sar/flight/telemetry",
                self._on_telemetry, best_effort_qos,
            )

            # Initialize Mission Manager
            from echo_sar_autonomy.mission.manager import MissionManager, MissionParameters

            params = MissionParameters(
                search_altitude_m=self.get_parameter("search_altitude_m").value,
                search_speed_ms=self.get_parameter("search_speed_ms").value,
                home_latitude=self.get_parameter("home_latitude").value,
                home_longitude=self.get_parameter("home_longitude").value,
                max_battery_return_pct=self.get_parameter("max_battery_return_pct").value,
            )
            self._mission = MissionManager(
                params=params,
                on_command=self._publish_command,
                on_mission_event=self._on_mission_event,
            )

            # Publish state at 1 Hz
            self._state_timer = self.create_timer(1.0, self._publish_state)
            self.get_logger().info("AutonomyNode ready. Mission state: %s" % self._mission.state.name)

        def _on_survivor(self, msg: String) -> None:
            try:
                detection = json.loads(msg.data)
                self._mission.on_survivor_detection(detection)
            except Exception as exc:
                self.get_logger().error("Survivor callback error: %s" % str(exc))

        def _on_hazard(self, msg: String) -> None:
            try:
                detection = json.loads(msg.data)
                self._mission.on_hazard_detection(detection)
            except Exception as exc:
                self.get_logger().error("Hazard callback error: %s" % str(exc))

        def _on_telemetry(self, msg: String) -> None:
            try:
                telemetry = json.loads(msg.data)
                self._mission.on_telemetry(telemetry)
            except Exception as exc:
                self.get_logger().error("Telemetry callback error: %s" % str(exc))

        def _publish_command(self, command: dict) -> None:
            msg = String()
            msg.data = json.dumps(command)
            self._command_pub.publish(msg)

        def _on_mission_event(self, event_type: str, data: dict) -> None:
            self.get_logger().info("Mission event: %s → %s" % (event_type, json.dumps(data)))

        def _publish_state(self) -> None:
            msg = String()
            msg.data = self._mission.state.name
            self._state_pub.publish(msg)

    rclpy.init()
    node = AutonomyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
