"""Bring up the NIDAR software stack; no flight controller is started."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def include(package, launch_file):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare(package), "launch", launch_file
            ])
        )
    )


def generate_launch_description():
    use_virtual_sensors = LaunchConfiguration("use_virtual_sensors")
    enable_phone_camera = LaunchConfiguration("enable_phone_camera")
    enable_person_detection = LaunchConfiguration("enable_person_detection")

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_virtual_sensors", default_value="true",
            description="Publish simulated /scan and /odom for software testing.",
        ),
        DeclareLaunchArgument(
            "enable_phone_camera", default_value="false",
            description="Start the Android IP Webcam source (requires NIDAR_CAMERA_URL).",
        ),
        DeclareLaunchArgument(
            "enable_person_detection", default_value="false",
            description="Start YOLO11 + ByteTrack (requires ultralytics and model weights).",
        ),
        Node(
            package="nidar_lidar",
            executable="virtual_x2_simulator",
            name="virtual_x2_simulator",
            output="screen",
            condition=IfCondition(use_virtual_sensors),
        ),
        include("nidar_mapping", "nidar_slam.launch.py"),
        include("nidar_navigation", "nidar_obstacle_navigation.launch.py"),
        include("nidar_mission", "nidar_mission.launch.py"),
        Node(
            package="nidar_gcs_bridge",
            executable="bridge",
            name="nidar_gcs_bridge",
            output="screen",
        ),
        Node(
            package="nidar_vision",
            executable="phone_camera",
            name="nidar_phone_camera",
            output="screen",
            condition=IfCondition(enable_phone_camera),
        ),
        Node(
            package="nidar_vision",
            executable="person_detection",
            name="nidar_person_detection",
            output="screen",
            condition=IfCondition(enable_person_detection),
        ),
    ])
