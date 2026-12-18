"""ROS 2 nodes for NIDAR obstacle perception, local mapping and safe planning."""
import json
import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener, TransformException

from .planning_core import (
    adaptive_plan, build_local_costmap, classify_scan_sectors,
    occupancy_to_grid, validate_path,
)


def yaw_from_quaternion(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class ObstacleDetector(Node):
    def __init__(self):
        super().__init__("nidar_obstacle_detector")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("warning_distance", 1.5)
        self.declare_parameter("critical_distance", 0.65)
        self.declare_parameter("obstacle_topic", "/nidar/obstacles")
        self.declare_parameter("warning_topic", "/nidar/proximity_warning")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.publisher = self.create_publisher(
            String, self.get_parameter("obstacle_topic").value, 10
        )
        self.warning_pub = self.create_publisher(
            Bool, self.get_parameter("warning_topic").value, 10
        )
        self.subscription = self.create_subscription(
            LaserScan, self.get_parameter("scan_topic").value,
            self.scan_callback, 10
        )
        self.get_logger().info("LiDAR obstacle detector ready.")

    def scan_callback(self, msg):
        sensor_x = sensor_y = sensor_yaw = 0.0
        source_frame = msg.header.frame_id or "base_link"
        try:
            if source_frame != "base_link":
                transform = self.tf_buffer.lookup_transform(
                    "base_link", source_frame, rclpy.time.Time()
                )
                translation = transform.transform.translation
                sensor_x, sensor_y = translation.x, translation.y
                sensor_yaw = yaw_from_quaternion(transform.transform.rotation)
        except TransformException as exc:
            self.get_logger().warning(f"LiDAR transform unavailable: {exc}")
            result = {
                "sectors": {
                    name: {"nearest_m": None, "status": "unknown"}
                    for name in ("front", "front_left", "left", "front_right", "right")
                },
                "hazard": True,
                "critical": False,
                "points": [],
                "valid_returns": 0,
                "transform_valid": False,
            }
        else:
            result = classify_scan_sectors(
                msg.ranges, msg.angle_min, msg.angle_increment,
                msg.range_min, msg.range_max,
                float(self.get_parameter("warning_distance").value),
                float(self.get_parameter("critical_distance").value),
                sensor_x, sensor_y, sensor_yaw,
            )
            result["transform_valid"] = True
        packet = {
            "frame_id": msg.header.frame_id,
            "stamp_sec": msg.header.stamp.sec,
            "stamp_nanosec": msg.header.stamp.nanosec,
            **result,
        }
        output = String()
        output.data = json.dumps(packet, separators=(",", ":"))
        self.publisher.publish(output)
        warning = Bool()
        warning.data = result["hazard"]
        self.warning_pub.publish(warning)


class LocalCostmap(Node):
    def __init__(self):
        super().__init__("nidar_local_costmap")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("map_topic", "/nidar/local_costmap")
        self.declare_parameter("width", 160)
        self.declare_parameter("height", 160)
        self.declare_parameter("resolution", 0.10)
        self.declare_parameter("inflation_radius", 0.35)
        self.odom = None
        self.last_scan_monotonic = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.publisher = self.create_publisher(
            OccupancyGrid, self.get_parameter("map_topic").value, 10
        )
        self.create_subscription(
            Odometry, self.get_parameter("odom_topic").value,
            self.odom_callback, 10
        )
        self.create_subscription(
            LaserScan, self.get_parameter("scan_topic").value,
            self.scan_callback, 10
        )
        self.get_logger().info("Rolling local costmap node ready.")

    def odom_callback(self, msg):
        self.odom = msg

    def scan_callback(self, scan):
        self.last_scan_monotonic = time.monotonic()
        if self.odom is None:
            return
        pose = self.odom.pose.pose
        position = pose.position
        yaw = yaw_from_quaternion(pose.orientation)
        sensor_x = sensor_y = sensor_yaw = 0.0
        source_frame = scan.header.frame_id or "base_link"
        try:
            if source_frame != "base_link":
                transform = self.tf_buffer.lookup_transform(
                    "base_link", source_frame, rclpy.time.Time()
                )
                translation = transform.transform.translation
                sensor_x, sensor_y = translation.x, translation.y
                sensor_yaw = yaw_from_quaternion(transform.transform.rotation)
        except TransformException as exc:
            self.get_logger().warning(f"LiDAR transform unavailable; costmap skipped: {exc}")
            return
        width = int(self.get_parameter("width").value)
        height = int(self.get_parameter("height").value)
        resolution = float(self.get_parameter("resolution").value)
        data, origin_x, origin_y = build_local_costmap(
            scan.ranges, scan.angle_min, scan.angle_increment,
            scan.range_min, scan.range_max, position.x, position.y, yaw,
            width, height, resolution,
            float(self.get_parameter("inflation_radius").value),
            sensor_x, sensor_y, sensor_yaw,
        )
        msg = OccupancyGrid()
        msg.header.stamp = scan.header.stamp
        msg.header.frame_id = self.odom.header.frame_id or "odom"
        msg.info.resolution = resolution
        msg.info.width = width
        msg.info.height = height
        msg.info.origin.position.x = origin_x
        msg.info.origin.position.y = origin_y
        msg.info.origin.orientation.w = 1.0
        msg.data = data
        self.publisher.publish(msg)


class ObstacleAvoidance(Node):
    """Produces advisory safe-direction decisions; never commands motors."""
    def __init__(self):
        super().__init__("nidar_obstacle_avoidance")
        self.declare_parameter("obstacle_topic", "/nidar/obstacles")
        self.declare_parameter("recommendation_topic", "/nidar/avoidance/recommendation")
        self.publisher = self.create_publisher(
            String, self.get_parameter("recommendation_topic").value, 10
        )
        self.create_subscription(
            String, self.get_parameter("obstacle_topic").value,
            self.obstacle_callback, 10
        )

    def obstacle_callback(self, msg):
        try:
            packet = json.loads(msg.data)
            sectors = packet["sectors"]
            front = sectors["front"]["status"]
            left = sectors["front_left"]["nearest_m"]
            right = sectors["front_right"]["nearest_m"]
            if front == "unknown":
                action, reason = "HOLD", "front_sector_not_observed"
            elif front == "critical":
                action = "HOLD"
                reason = "critical_front_obstacle"
            elif front == "warning":
                ldist = left if left is not None else 0.0
                rdist = right if right is not None else 0.0
                if max(ldist, rdist) <= 0.65:
                    action, reason = "HOLD", "no_verified_clear_side"
                else:
                    action = "TURN_LEFT" if ldist > rdist else "TURN_RIGHT"
                    reason = "front_obstacle_choose_larger_clearance"
            else:
                action, reason = "PROCEED_CANDIDATE", "front_sector_not_in_warning"
            out = String()
            out.data = json.dumps({
                "recommendation": action,
                "reason": reason,
                "motor_command_sent": False,
                "requires_path_safety_validation": True,
            })
            self.publisher.publish(out)
        except (KeyError, TypeError, ValueError, json.JSONDecodeError) as exc:
            self.get_logger().warning(f"Invalid obstacle packet: {exc}")


class AdaptiveNavigation(Node):
    def __init__(self):
        super().__init__("nidar_adaptive_navigation")
        self.declare_parameter("costmap_topic", "/nidar/local_costmap")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("goal_topic", "/nidar/goal")
        self.declare_parameter("path_topic", "/nidar/planned_path")
        self.declare_parameter("unknown_is_blocked", True)
        self.declare_parameter("preferred_planner", "D* Lite")
        self.costmap = None
        self.odom = None
        self.goal = None
        self.dstar_planner = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.publisher = self.create_publisher(
            Path, self.get_parameter("path_topic").value, 10
        )
        self.status_pub = self.create_publisher(
            String, "/nidar/planner/status", 10
        )
        self.create_subscription(
            OccupancyGrid, self.get_parameter("costmap_topic").value,
            self.map_callback, 10
        )
        self.create_subscription(
            Odometry, self.get_parameter("odom_topic").value,
            self.odom_callback, 10
        )
        self.create_subscription(
            PoseStamped, self.get_parameter("goal_topic").value,
            self.goal_callback, 10
        )
        self.create_timer(0.5, self.try_plan)

    def map_callback(self, msg):
        self.costmap = msg

    def odom_callback(self, msg):
        self.odom = msg

    def goal_callback(self, msg):
        if msg.header.frame_id == "nidar_clear_goal":
            self.goal = None
            self.publisher.publish(Path())
            return
        self.goal = msg

    def transform_xy(self, x, y, source_frame, target_frame):
        if not source_frame or source_frame == target_frame:
            return x, y
        transform = self.tf_buffer.lookup_transform(
            target_frame, source_frame, rclpy.time.Time()
        )
        translation = transform.transform.translation
        yaw = yaw_from_quaternion(transform.transform.rotation)
        return (
            translation.x + math.cos(yaw) * x - math.sin(yaw) * y,
            translation.y + math.sin(yaw) * x + math.cos(yaw) * y,
        )

    def publish_invalid_path(self, reason, grid_msg=None):
        path_msg = Path()
        if grid_msg is not None:
            path_msg.header = grid_msg.header
        self.publisher.publish(path_msg)
        status = String()
        status.data = json.dumps({
            "planner": "NONE",
            "valid": False,
            "reason": reason,
        })
        self.status_pub.publish(status)

    def try_plan(self):
        if self.costmap is None or self.odom is None or self.goal is None:
            return
        grid_msg = self.costmap
        width, height = grid_msg.info.width, grid_msg.info.height
        if width == 0 or height == 0 or grid_msg.info.resolution <= 0:
            self.publish_invalid_path("invalid_costmap", grid_msg)
            return
        grid = occupancy_to_grid(
            grid_msg.data, width, height, occupied_threshold=50,
            unknown_is_blocked=bool(self.get_parameter("unknown_is_blocked").value),
        )
        origin = grid_msg.info.origin.position
        origin_yaw = yaw_from_quaternion(grid_msg.info.origin.orientation)
        c, s = math.cos(-origin_yaw), math.sin(-origin_yaw)

        def world_to_cell(x, y):
            dx, dy = x-origin.x, y-origin.y
            local_x, local_y = c*dx-s*dy, s*dx+c*dy
            return (
                int(math.floor(local_x/grid_msg.info.resolution)),
                int(math.floor(local_y/grid_msg.info.resolution)),
            )

        target_frame = grid_msg.header.frame_id or "odom"
        odom_frame = self.odom.header.frame_id or "odom"
        goal_frame = self.goal.header.frame_id or target_frame
        try:
            start_x, start_y = self.transform_xy(
                self.odom.pose.pose.position.x,
                self.odom.pose.pose.position.y,
                odom_frame, target_frame,
            )
            goal_x, goal_y = self.transform_xy(
                self.goal.pose.position.x,
                self.goal.pose.position.y,
                goal_frame, target_frame,
            )
        except TransformException as exc:
            self.get_logger().warning(f"Planner transform unavailable: {exc}")
            self.publish_invalid_path("planner_transform_unavailable", grid_msg)
            return
        start = world_to_cell(start_x, start_y)
        goal = world_to_cell(goal_x, goal_y)
        result = adaptive_plan(
            grid, start, goal,
            str(self.get_parameter("preferred_planner").value),
            dstar_planner=self.dstar_planner,
            evaluate_all=False,
        )
        self.dstar_planner = result.get("planner_instance", self.dstar_planner)
        status = String()
        status.data = json.dumps({
            "planner": result["algorithm"],
            "valid": result["valid"],
            "planning_ms": result.get("planning_ms"),
            "path_length_cells": result.get("path_length_cells"),
            "turns": result.get("turns"),
            "clearance_cells": result.get("clearance_cells"),
            "replanning_ms": result.get("replanning_ms"),
            "reason": "planned" if result["valid"] else "no_safe_path",
        })
        self.status_pub.publish(status)
        path_msg = Path()
        path_msg.header = grid_msg.header
        if result["valid"]:
            for gx, gy in result["path"]:
                pose = PoseStamped()
                pose.header = path_msg.header
                local_x = (gx + 0.5) * grid_msg.info.resolution
                local_y = (gy + 0.5) * grid_msg.info.resolution
                pose.pose.position.x = (
                    origin.x + math.cos(origin_yaw) * local_x
                    - math.sin(origin_yaw) * local_y
                )
                pose.pose.position.y = (
                    origin.y + math.sin(origin_yaw) * local_x
                    + math.cos(origin_yaw) * local_y
                )
                pose.pose.orientation.w = 1.0
                path_msg.poses.append(pose)
        self.publisher.publish(path_msg)


class SafetyValidator(Node):
    def __init__(self):
        super().__init__("nidar_safety_validator")
        self.declare_parameter("costmap_topic", "/nidar/local_costmap")
        self.declare_parameter("path_topic", "/nidar/planned_path")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("sensor_timeout_sec", 1.0)
        self.map_msg = None
        self.map_time = None
        self.scan_time = None
        self.odom_time = None
        self.publisher = self.create_publisher(Bool, "/nidar/path_valid", 10)
        self.status_pub = self.create_publisher(String, "/nidar/safety_status", 10)
        self.create_subscription(
            OccupancyGrid, self.get_parameter("costmap_topic").value,
            self.map_callback, 10
        )
        self.create_subscription(
            LaserScan, self.get_parameter("scan_topic").value,
            self.scan_callback, 10
        )
        self.create_subscription(
            Odometry, "/odom", self.odom_callback, 10
        )
        self.create_subscription(
            Path, self.get_parameter("path_topic").value,
            self.path_callback, 10
        )

    def map_callback(self, msg):
        self.map_msg = msg
        self.map_time = time.monotonic()

    def scan_callback(self, _msg):
        self.scan_time = time.monotonic()

    def odom_callback(self, _msg):
        self.odom_time = time.monotonic()

    def path_callback(self, msg):
        valid, reason = False, "missing_costmap"
        now = time.monotonic()
        timeout = float(self.get_parameter("sensor_timeout_sec").value)
        has_inputs = (
            self.map_msg is not None
            and self.scan_time is not None
            and self.odom_time is not None
        )
        if has_inputs:
            if now - self.scan_time > timeout:
                reason = "stale_lidar"
            elif self.map_time is None or now - self.map_time > timeout:
                reason = "stale_costmap"
            elif now - self.odom_time > timeout:
                reason = "stale_localization"
            else:
                m = self.map_msg
                grid = occupancy_to_grid(
                    m.data, m.info.width, m.info.height,
                    occupied_threshold=50, unknown_is_blocked=True,
                )
                origin = m.info.origin.position
                yaw = yaw_from_quaternion(m.info.origin.orientation)
                c, s = math.cos(-yaw), math.sin(-yaw)
                cells = []
                for pose in msg.poses:
                    dx, dy = pose.pose.position.x-origin.x, pose.pose.position.y-origin.y
                    lx = c * dx - s * dy
                    ly = s * dx + c * dy
                    cells.append((
                        int(math.floor(lx/m.info.resolution)),
                        int(math.floor(ly/m.info.resolution)),
                    ))
                valid, reason = validate_path(grid, cells)
        result = Bool()
        result.data = valid
        self.publisher.publish(result)
        status = String()
        status.data = json.dumps({
            "valid": valid,
            "status": "SAFE" if valid else "HOLD",
            "reason": reason,
            "motor_command_sent": False,
        })
        self.status_pub.publish(status)


def obstacle_detector_main(args=None):
    rclpy.init(args=args); node = ObstacleDetector()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally: node.destroy_node(); rclpy.shutdown()


def local_costmap_main(args=None):
    rclpy.init(args=args); node = LocalCostmap()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally: node.destroy_node(); rclpy.shutdown()


def avoidance_main(args=None):
    rclpy.init(args=args); node = ObstacleAvoidance()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally: node.destroy_node(); rclpy.shutdown()


def navigation_main(args=None):
    rclpy.init(args=args); node = AdaptiveNavigation()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally: node.destroy_node(); rclpy.shutdown()


def safety_validator_main(args=None):
    rclpy.init(args=args); node = SafetyValidator()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally: node.destroy_node(); rclpy.shutdown()
