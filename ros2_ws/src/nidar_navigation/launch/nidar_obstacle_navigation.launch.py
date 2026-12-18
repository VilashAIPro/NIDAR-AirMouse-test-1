"""Launch NIDAR obstacle perception, local mapping, avoidance and planning."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="nidar_navigation",
            executable="obstacle_detector",
            name="nidar_obstacle_detector",
            output="screen",
            parameters=[{
                "scan_topic": "/scan",
                "warning_distance": 1.5,
                "critical_distance": 0.65,
            }],
        ),
        Node(
            package="nidar_navigation",
            executable="local_costmap",
            name="nidar_local_costmap",
            output="screen",
            parameters=[{
                "width": 160,
                "height": 160,
                "resolution": 0.10,
                "inflation_radius": 0.35,
            }],
        ),
        Node(
            package="nidar_navigation",
            executable="obstacle_avoidance",
            name="nidar_obstacle_avoidance",
            output="screen",
        ),
        Node(
            package="nidar_navigation",
            executable="adaptive_navigation",
            name="nidar_adaptive_navigation",
            output="screen",
        ),
        Node(
            package="nidar_navigation",
            executable="safety_validator",
            name="nidar_safety_validator",
            output="screen",
        ),
    ])
