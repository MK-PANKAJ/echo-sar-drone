"""
ECHO-SAR Simulation — Gazebo Garden World
==========================================
Simulation world for ECHO-SAR in Gazebo.
Includes terrain, SAR scenario props, and drone spawn.

Run with:
    ros2 launch echo_sar_simulation sar_simulation.launch.py

Requires:
    - ROS 2 Humble or Jazzy
    - Gazebo Garden (gz-sim)
    - MAVROS (mavros_extras)
    - ardupilot_gazebo plugin
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Generate the simulation launch description."""

    # Launch arguments
    world_arg = DeclareLaunchArgument(
        "world",
        default_value="sar_outdoor.world",
        description="Gazebo world file name",
    )
    headless_arg = DeclareLaunchArgument(
        "headless",
        default_value="false",
        description="Run Gazebo headless (no GUI)",
    )
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use simulation clock",
    )
    spawn_drone_arg = DeclareLaunchArgument(
        "spawn_drone",
        default_value="true",
        description="Spawn the ECHO-SAR drone model",
    )

    world = LaunchConfiguration("world")
    headless = LaunchConfiguration("headless")
    use_sim_time = LaunchConfiguration("use_sim_time")

    # Gazebo server
    gz_server = ExecuteProcess(
        cmd=["gz", "sim", "-r", "-s", PathJoinSubstitution(["worlds", world])],
        output="screen",
        condition=None,
    )

    # Drone spawn
    spawn_drone = ExecuteProcess(
        cmd=[
            "gz", "service",
            "-s", "/world/sar_outdoor/create",
            "--reqtype", "gz.msgs.EntityFactory",
            "--reptype", "gz.msgs.Boolean",
            "--timeout", "5000",
            "--req",
            'sdf_filename: "models/echo_sar_drone/model.sdf" pose {position {x: 0 y: 0 z: 0.3}}',
        ],
        output="screen",
    )

    # MAVROS bridge (simulated MAVLink)
    mavros_node = Node(
        package="mavros",
        executable="mavros_node",
        name="mavros",
        output="screen",
        parameters=[
            {"fcu_url": "udp://127.0.0.1:14550@14555"},
            {"gcs_url": "udp://@127.0.0.1:14556"},
            {"system_id": 1},
            {"component_id": 1},
            {"use_sim_time": use_sim_time},
        ],
    )

    # Intelligence node (on sim — uses sim time)
    intelligence_node = Node(
        package="echo_sar_intelligence",
        executable="intelligence_node",
        name="echo_sar_intelligence",
        output="screen",
        parameters=[
            {"use_sim_time": use_sim_time},
            {"rgb_model_path": "models/survivor_detector.onnx"},
            {"confidence_threshold": 0.35},
            {"origin_latitude": 51.5},
            {"origin_longitude": -0.1},
        ],
    )

    # Autonomy node
    autonomy_node = Node(
        package="echo_sar_autonomy",
        executable="autonomy_node",
        name="echo_sar_autonomy",
        output="screen",
        parameters=[
            {"use_sim_time": use_sim_time},
            {"search_altitude_m": 30.0},
            {"search_speed_ms": 3.0},
            {"home_latitude": 51.5},
            {"home_longitude": -0.1},
        ],
    )

    # Flight node (connects to ArduPilot SITL)
    flight_node = Node(
        package="echo_sar_flight",
        executable="flight_node",
        name="echo_sar_flight",
        output="screen",
        parameters=[
            {"use_sim_time": use_sim_time},
            {"connection_string": "udp:0.0.0.0:14550"},
            {"master_ip": "127.0.0.1"},
            {"slave_ip": "127.0.0.1"},
        ],
    )

    return LaunchDescription([
        world_arg,
        headless_arg,
        use_sim_time_arg,
        spawn_drone_arg,
        gz_server,
        spawn_drone,
        mavros_node,
        intelligence_node,
        autonomy_node,
        flight_node,
    ])
