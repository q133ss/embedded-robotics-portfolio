"""Launch the Smart Anti-Ice ROS 2 bridge against a local telemetry hub.

    ros2 launch smart_anti_ice_bridge bridge.launch.py
    ros2 launch smart_anti_ice_bridge bridge.launch.py hub_url:=http://192.168.1.50:8000/api/latest
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "hub_url",
            default_value="http://127.0.0.1:8000/api/latest",
            description="URL of the Smart Anti-Ice hub /api/latest endpoint",
        ),
        DeclareLaunchArgument(
            "stale_after_s",
            default_value="4.0",
            description="Samples older than this are reported as stale diagnostics",
        ),
        Node(
            package="smart_anti_ice_bridge",
            executable="telemetry_bridge",
            name="smart_anti_ice_bridge",
            output="screen",
            parameters=[{
                "hub_url": LaunchConfiguration("hub_url"),
                "stale_after_s": LaunchConfiguration("stale_after_s"),
            }],
        ),
    ])
