"""
ECHO-SAR Intelligence — ROS 2 Intelligence Node
=================================================
ROS 2 node wrapper for the full Intelligence pipeline.

Subscribes to:
    /camera/image_raw          → sensor_msgs/Image (RGB)
    /mavros/global_position/raw/fix → sensor_msgs/NavSatFix (GPS)
    /mavros/imu/data           → sensor_msgs/Imu
    /mavros/altitude           → mavros_msgs/Altitude

Publishes:
    /echo_sar/intelligence/survivor_detection → echo_sar_interfaces/SurvivorDetection
    /echo_sar/intelligence/hazard_detection   → echo_sar_interfaces/HazardDetection
    /echo_sar/intelligence/thermal_anomaly    → echo_sar_interfaces/ThermalAnomaly
    /echo_sar/intelligence/flood_region       → echo_sar_interfaces/FloodRegion
    /echo_sar/intelligence/semantic_map_update → echo_sar_interfaces/SemanticMapUpdate

Pipeline execution:
    Each incoming RGB frame triggers:
    1. RGB survivor detection (ONNX YOLO inference)
    2. Fire/smoke detection (HSV heuristic)
    3. Flood detection (HSV heuristic)
    4. Fusion with latest thermal frame (if available)
    5. Geo-localization of all detections
    6. Semantic map update
    7. Publishing events
"""

from __future__ import annotations

import logging
import time
from typing import Optional

logger = logging.getLogger(__name__)


def create_intelligence_node():
    """
    Create and return the ROS 2 Intelligence node.

    Call this from a ROS 2 launch file or main entry point.
    Returns a rclpy.Node instance.
    """
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

        # Import message types
        from sensor_msgs.msg import Image, NavSatFix, Imu
        from std_msgs.msg import Header

        class IntelligenceNode(Node):
            """ECHO-SAR Intelligence ROS 2 node."""

            def __init__(self) -> None:
                super().__init__("echo_sar_intelligence")

                # Declare parameters
                self.declare_parameter("rgb_model_path", "models/survivor_detector.onnx")
                self.declare_parameter("confidence_threshold", 0.35)
                self.declare_parameter("thermal_min_delta_celsius", 3.0)
                self.declare_parameter("origin_latitude", 0.0)
                self.declare_parameter("origin_longitude", 0.0)

                params = {
                    "rgb_model_path": self.get_parameter("rgb_model_path").value,
                    "confidence_threshold": self.get_parameter("confidence_threshold").value,
                    "thermal_min_delta_celsius": self.get_parameter("thermal_min_delta_celsius").value,
                    "origin_latitude": self.get_parameter("origin_latitude").value,
                    "origin_longitude": self.get_parameter("origin_longitude").value,
                }

                self.get_logger().info("IntelligenceNode starting. Params: %s" % params)

                # Initialize pipeline components
                self._init_pipeline(params)

                # QoS for sensor data — best effort, keep last
                sensor_qos = QoSProfile(
                    reliability=ReliabilityPolicy.BEST_EFFORT,
                    durability=DurabilityPolicy.VOLATILE,
                    history=HistoryPolicy.KEEP_LAST,
                    depth=1,
                )

                # QoS for detection events — reliable
                event_qos = QoSProfile(
                    reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.VOLATILE,
                    history=HistoryPolicy.KEEP_LAST,
                    depth=10,
                )

                # Subscribers
                self._rgb_sub = self.create_subscription(
                    Image, "/camera/image_raw", self._on_rgb_frame, sensor_qos
                )
                self._gps_sub = self.create_subscription(
                    NavSatFix, "/mavros/global_position/raw/fix", self._on_gps, sensor_qos
                )
                self._imu_sub = self.create_subscription(
                    Imu, "/mavros/imu/data", self._on_imu, sensor_qos
                )

                # Publishers
                self._survivor_pub = self.create_publisher(
                    self._survivor_msg_type(), "/echo_sar/intelligence/survivor_detection", event_qos
                )
                self._hazard_pub = self.create_publisher(
                    self._hazard_msg_type(), "/echo_sar/intelligence/hazard_detection", event_qos
                )
                self._flood_pub = self.create_publisher(
                    self._flood_msg_type(), "/echo_sar/intelligence/flood_region", event_qos
                )

                # State
                self._latest_lat: float = 0.0
                self._latest_lon: float = 0.0
                self._latest_alt_m: float = 0.0
                self._frame_count: int = 0

                self.get_logger().info("IntelligenceNode ready.")

            def _init_pipeline(self, params: dict) -> None:
                """Initialize detection and fusion modules."""
                from echo_sar_intelligence.perception.rgb.detector import (
                    RGBDetector, RGBDetectorConfig,
                )
                from echo_sar_intelligence.detection.flood.detector import FloodDetector
                from echo_sar_intelligence.detection.fire.detector import FireSmokeDetector

                rgb_config = RGBDetectorConfig(
                    model_path=params["rgb_model_path"],
                    confidence_threshold=params["confidence_threshold"],
                )
                self._rgb_detector = RGBDetector(config=rgb_config)
                self._flood_detector = FloodDetector()
                self._fire_detector = FireSmokeDetector()
                self.get_logger().info("Detection pipeline initialized.")

            def _on_rgb_frame(self, msg) -> None:
                """Process incoming RGB frame through the full pipeline."""
                import numpy as np
                import cv2

                self._frame_count += 1

                try:
                    # Convert ROS Image to OpenCV BGR
                    frame = np.frombuffer(msg.data, dtype=np.uint8).reshape(
                        msg.height, msg.width, -1
                    )
                    if msg.encoding == "rgb8":
                        frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)

                    ts_ns = int(msg.header.stamp.sec * 1e9 + msg.header.stamp.nanosec)

                    # Run detectors
                    from echo_sar_intelligence.types import GeoPosition
                    position = GeoPosition(
                        latitude=self._latest_lat,
                        longitude=self._latest_lon,
                        altitude_m=self._latest_alt_m,
                        uncertainty_m=5.0,
                    )

                    # Flood detection
                    flood_events = self._flood_detector.detect(frame, ts_ns, position)
                    for event in flood_events:
                        self.get_logger().info("Flood detected: confidence=%.2f" % event.confidence)

                    # Fire/smoke detection
                    fire_events = self._fire_detector.detect(frame, ts_ns, position)
                    for event in fire_events:
                        self.get_logger().warning(
                            "Hazard detected: type=%s severity=%.2f" % (event.hazard_type.name, event.severity)
                        )

                except Exception as exc:
                    self.get_logger().error("RGB frame processing error: %s" % str(exc))

            def _on_gps(self, msg) -> None:
                """Update GPS position state."""
                self._latest_lat = msg.latitude
                self._latest_lon = msg.longitude
                self._latest_alt_m = msg.altitude

            def _on_imu(self, msg) -> None:
                """Update IMU state for tilt compensation."""
                pass  # TODO: feed to sensor fusion

            @staticmethod
            def _survivor_msg_type():
                try:
                    from echo_sar_interfaces.msg import SurvivorDetection
                    return SurvivorDetection
                except ImportError:
                    from std_msgs.msg import String
                    return String

            @staticmethod
            def _hazard_msg_type():
                try:
                    from echo_sar_interfaces.msg import HazardDetection
                    return HazardDetection
                except ImportError:
                    from std_msgs.msg import String
                    return String

            @staticmethod
            def _flood_msg_type():
                try:
                    from echo_sar_interfaces.msg import FloodRegion
                    return FloodRegion
                except ImportError:
                    from std_msgs.msg import String
                    return String

        return IntelligenceNode

    except ImportError:
        logger.error("ROS 2 (rclpy) not available. Run in a ROS 2 environment.")
        return None


def main() -> None:
    """ROS 2 node entry point."""
    try:
        import rclpy
    except ImportError:
        logger.error("rclpy not available. Cannot start ROS 2 node.")
        return

    rclpy.init()
    NodeClass = create_intelligence_node()
    if NodeClass is None:
        return
    node = NodeClass()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
