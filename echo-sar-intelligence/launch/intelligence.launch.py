"""
ECHO-SAR Intelligence — Launch File
=====================================
Launches the standalone Intelligence node for perception, detection, and mapping.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation clock if true",
    )

    intelligence_node = Node(
        package="echo_sar_intelligence",
        executable="intelligence_node",
        name="echo_sar_intelligence",
        output="screen",
        parameters=[
            {"use_sim_time": LaunchConfiguration("use_sim_time")},
        ],
    )

    return LaunchDescription([
        use_sim_time_arg,
        intelligence_node,
    ])
