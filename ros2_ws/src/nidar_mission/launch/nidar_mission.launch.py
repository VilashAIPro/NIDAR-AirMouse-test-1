"""Launch the NIDAR mission manager."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="nidar_mission",
            executable="mission_manager",
            name="nidar_mission_manager",
            output="screen",
            parameters=[{
                "sensor_timeout_sec": 1.5,
                "map_timeout_sec": 10.0,
                "arrival_tolerance_m": 0.30,
                "max_survivors": 6,
                "occupied_threshold": 65,
            }],
        )
    ])
