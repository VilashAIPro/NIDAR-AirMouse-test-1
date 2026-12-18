"""ROS 2 mission orchestration: frontier goals, survivor registry and return planning.

This node publishes navigation goals only. It does not arm, fly, land, or send
motor commands. A separately validated vehicle controller is required for motion.
"""
import json
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener, TransformException

from .mission_core import find_nearest_frontier
from .mission_core import world_to_grid
from .mission_core import transition_mission_state


def yaw_from_quaternion(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class MissionManager(Node):
    """Coordinate search and return goals without controlling vehicle actuators."""

    def __init__(self):
        super().__init__("nidar_mission_manager")
        self.declare_parameter("map_topic", "/map")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("goal_topic", "/nidar/goal")
        self.declare_parameter("sensor_timeout_sec", 1.5)
        self.declare_parameter("map_timeout_sec", 10.0)
        self.declare_parameter("arrival_tolerance_m", 0.30)
        self.declare_parameter("max_survivors", 6)
        self.declare_parameter("occupied_threshold", 65)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.map_msg = None
        self.odom_msg = None
        self.map_time = None
        self.odom_time = None
        self.scan_time = None
        self.path_valid = None
        self.path_invalid_since = None
        self.home_map = None
        self.current_goal_map = None
        self.goal_sent_at = None
        self.detected_tracks = {}
        self.localized_survivors = {}
        self.phase = "standby"
        self.resume_phase = "searching"
        self.reason = "waiting_for_preflight"
        self.message = "Waiting for software pre-flight request."
        self.last_status = None

        self.goal_pub = self.create_publisher(
            PoseStamped, self.get_parameter("goal_topic").value, 10
        )
        self.status_pub = self.create_publisher(String, "/nidar/mission/status", 10)
        self.survivors_pub = self.create_publisher(String, "/nidar/survivors", 10)
        self.create_subscription(
            OccupancyGrid, self.get_parameter("map_topic").value,
            self.map_callback, 1
        )
        self.create_subscription(
            Odometry, self.get_parameter("odom_topic").value,
            self.odom_callback, 10
        )
        self.create_subscription(
            LaserScan, self.get_parameter("scan_topic").value,
            self.scan_callback, 10
        )
        self.create_subscription(Bool, "/nidar/path_valid", self.path_valid_callback, 10)
        self.create_subscription(String, "/nidar/tracking", self.tracking_callback, 10)
        self.create_subscription(
            String, "/nidar/survivor_locations",
            self.survivor_locations_callback, 10
        )
        self.create_subscription(String, "/nidar/gcs_command", self.command_callback, 10)
        self.create_timer(0.5, self.update_mission)
        self.get_logger().info(
            "NIDAR mission manager ready. Goal planning only; actuator output is disabled."
        )

    def map_callback(self, msg):
        if (
            msg.info.width <= 0
            or msg.info.height <= 0
            or msg.info.resolution <= 0
            or len(msg.data) != msg.info.width * msg.info.height
        ):
            self.get_logger().warning("Ignoring malformed occupancy grid.")
            return
        self.map_msg = msg
        self.map_time = time.monotonic()

    def odom_callback(self, msg):
        self.odom_msg = msg
        self.odom_time = time.monotonic()

    def scan_callback(self, _msg):
        self.scan_time = time.monotonic()

    def path_valid_callback(self, msg):
        self.path_valid = bool(msg.data)
        if self.path_valid:
            self.path_invalid_since = None
        elif self.path_invalid_since is None:
            self.path_invalid_since = time.monotonic()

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

    def current_pose_in_map(self):
        if self.odom_msg is None or self.map_msg is None:
            return None
        source_frame = self.odom_msg.header.frame_id or "odom"
        map_frame = self.map_msg.header.frame_id or "map"
        pose = self.odom_msg.pose.pose
        try:
            x, y = self.transform_xy(
                pose.position.x, pose.position.y, source_frame, map_frame
            )
        except TransformException:
            return None
        if not math.isfinite(x) or not math.isfinite(y):
            return None
        return x, y

    def command_callback(self, msg):
        try:
            packet = json.loads(msg.data)
            command = str(packet.get("command", ""))
        except (ValueError, TypeError):
            command = msg.data.strip()

        now = time.monotonic()
        fresh = self.inputs_fresh(now)
        home_available = self.home_map is not None
        accepted, message = self.apply_command(command, fresh, home_available)
        if command in {"pause", "emergency_stop", "reset_session"}:
            self.clear_goal()
        if command == "reset_session":
            self.home_map = None
            self.localized_survivors.clear()
            self.detected_tracks.clear()
            self.path_valid = None
            self.publish_survivors()
        self.message = message
        self.publish_status(force=True)
        if not accepted:
            self.get_logger().warning(f"Rejected GCS command {command!r}: {message}")
        else:
            self.get_logger().info(f"Accepted GCS command {command!r}: {message}")

    def apply_command(self, command, fresh, home_available):
        (
            self.phase,
            self.resume_phase,
            accepted,
            self.reason,
            self.message,
        ) = transition_mission_state(
            self.phase, self.resume_phase, command, fresh, home_available
        )
        return accepted, self.message

    def inputs_fresh(self, now=None):
        now = time.monotonic() if now is None else now
        sensor_timeout = float(self.get_parameter("sensor_timeout_sec").value)
        map_timeout = float(self.get_parameter("map_timeout_sec").value)
        return (
            self.map_time is not None
            and now - self.map_time <= map_timeout
            and self.odom_time is not None
            and now - self.odom_time <= sensor_timeout
            and self.scan_time is not None
            and now - self.scan_time <= sensor_timeout
        )

    def clear_goal(self):
        self.current_goal_map = None
        self.goal_sent_at = None
        clear_msg = PoseStamped()
        clear_msg.header.frame_id = "nidar_clear_goal"
        clear_msg.header.stamp = self.get_clock().now().to_msg()
        self.goal_pub.publish(clear_msg)

    def publish_goal(self, x, y):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_msg.header.frame_id or "map"
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.orientation.w = 1.0
        self.goal_pub.publish(msg)
        self.current_goal_map = (float(x), float(y))
        self.goal_sent_at = time.monotonic()
        self.path_valid = None
        self.path_invalid_since = None

    def map_yaw(self):
        return yaw_from_quaternion(self.map_msg.info.origin.orientation)

    def choose_frontier(self, pose_map):
        if self.map_msg is None or pose_map is None:
            return None
        info = self.map_msg.info
        origin = info.origin.position
        try:
            return find_nearest_frontier(
                self.map_msg.data, info.width, info.height, info.resolution,
                origin.x, origin.y, self.map_yaw(),
                pose_map[0], pose_map[1],
                int(self.get_parameter("occupied_threshold").value),
            )
        except ValueError as exc:
            self.get_logger().warning(f"Frontier selection skipped: {exc}")
            return None

    def survivor_locations_callback(self, msg):
        try:
            packet = json.loads(msg.data)
        except (ValueError, TypeError):
            self.get_logger().warning("Ignored invalid survivor-localization JSON.")
            return
        items = packet.get("survivors", packet.get("detections", []))
        if not isinstance(items, list):
            return
        map_frame = (self.map_msg.header.frame_id or "map") if self.map_msg else "map"
        for item in items:
            if not isinstance(item, dict) or item.get("localized") is not True:
                continue
            if item.get("id") is None or not isinstance(item.get("x"), (int, float)) or not isinstance(item.get("y"), (int, float)):
                continue
            survivor_id = str(item["id"])
            if survivor_id not in self.localized_survivors and len(self.localized_survivors) >= int(self.get_parameter("max_survivors").value):
                continue
            frame_id = str(item.get("frame_id") or map_frame)
            try:
                x, y = self.transform_xy(float(item["x"]), float(item["y"]), frame_id, map_frame)
                confidence = float(item.get("confidence", 0.0))
                if not math.isfinite(x) or not math.isfinite(y) or not math.isfinite(confidence):
                    continue
                confidence = max(0.0, min(1.0, confidence))
                info = self.map_msg.info if self.map_msg is not None else None
                if info is None or info.resolution <= 0:
                    continue
                origin = info.origin.position
                cell_x, cell_y = world_to_grid(
                    x, y, origin.x, origin.y, yaw_from_quaternion(info.origin.orientation),
                    info.resolution,
                )
            except (TransformException, TypeError, ValueError):
                continue
            if not (0 <= cell_x < info.width and 0 <= cell_y < info.height):
                continue
            cell_value = int(self.map_msg.data[cell_y * info.width + cell_x])
            if cell_value >= int(self.get_parameter("occupied_threshold").value):
                continue
            self.localized_survivors[survivor_id] = {
                "id": survivor_id,
                "x": x,
                "y": y,
                "confidence": confidence,
                "method": str(item.get("method") or "external depth/geometry localizer"),
            }
        self.publish_survivors()

    def tracking_callback(self, msg):
        try:
            packet = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        for item in packet.get("detections", []):
            if not isinstance(item, dict):
                continue
            track_id = item.get("person_id", item.get("track_id"))
            if track_id is not None:
                self.detected_tracks[str(track_id)] = {
                    "confidence": float(item.get("confidence", 0.0)),
                    "last_seen": time.monotonic(),
                }

    def publish_survivors(self):
        payload = {
            "survivors": [
                {
                    "id": survivor["id"],
                    "name": f"Survivor {survivor['id']}",
                    "found": True,
                    "status": "LOCALIZED",
                    "confidence": round(survivor["confidence"] * 100.0, 1),
                    "method": survivor["method"],
                    "x": survivor["x"],
                    "y": survivor["y"],
                    "grid": "MAP POSITION",
                }
                for survivor in self.localized_survivors.values()
            ]
        }
        msg = String()
        msg.data = json.dumps(payload, separators=(",", ":"))
        self.survivors_pub.publish(msg)

    def update_mission(self):
        now = time.monotonic()
        fresh = self.inputs_fresh(now)
        pose_map = self.current_pose_in_map()

        if self.home_map is None and pose_map is not None and fresh:
            self.home_map = pose_map
            self.get_logger().info(
                f"Recorded entry/exit reference in map frame: ({pose_map[0]:.2f}, {pose_map[1]:.2f})"
            )

        if self.phase == "preflight" and fresh and self.home_map is not None:
            self.phase = "ready"
            self.reason = "preflight_passed"
            self.message = "Software pre-flight checks passed."

        if self.phase in {"searching", "returning"}:
            if not fresh or pose_map is None:
                self.enter_hold("stale_or_missing_inputs", "Mission held: map, LiDAR or localization data is stale.")
            elif (
                self.current_goal_map is not None
                and self.path_invalid_since is not None
                and now - self.path_invalid_since > 2.0
            ):
                self.enter_hold("path_safety_validation_failed", "Mission held: planner path did not pass safety validation.")
            elif self.phase == "searching":
                if len(self.localized_survivors) >= int(self.get_parameter("max_survivors").value):
                    self.phase = "returning"
                    self.reason = "survivor_limit_reached"
                    self.message = "Localized-survivor limit reached; planning return to entry/exit."
                    self.current_goal_map = None
                elif self.current_goal_map is not None and math.dist(pose_map, self.current_goal_map) <= float(self.get_parameter("arrival_tolerance_m").value):
                    self.current_goal_map = None
                    self.goal_sent_at = None
                if self.phase == "searching" and self.current_goal_map is None:
                    frontier = self.choose_frontier(pose_map)
                    if frontier is None:
                        self.phase = "returning"
                        self.reason = "no_reachable_frontier"
                        self.message = "No reachable frontier remains; planning return to entry/exit."
                    else:
                        self.publish_goal(frontier["x"], frontier["y"])
                        self.reason = "frontier_goal_published"
                        self.message = (
                            f"Frontier goal published at ({frontier['x']:.2f}, {frontier['y']:.2f}) m."
                        )
            if self.phase == "returning" and self.home_map is not None:
                if math.dist(pose_map, self.home_map) <= float(self.get_parameter("arrival_tolerance_m").value):
                    self.clear_goal()
                    self.phase = "complete"
                    self.reason = "entry_exit_reached"
                    self.message = "Entry/exit reference reached in the reported localization frame."
                elif self.current_goal_map is None:
                    self.publish_goal(*self.home_map)
                    self.reason = "return_goal_published"
                    self.message = "Return-to-entry/exit goal published; vehicle actuation is not connected."

        self.publish_status()

    def enter_hold(self, reason, message):
        if self.phase in {"searching", "returning"}:
            self.resume_phase = self.phase
        self.phase = "hold"
        self.reason = reason
        self.message = message
        self.clear_goal()

    def publish_status(self, force=False):
        phase_map = {
            "standby": "preflight",
            "preflight": "preflight",
            "ready": "ready",
            "searching": "explore",
            "returning": "return",
            "paused": "paused",
            "hold": "paused",
            "emergency": "emergency",
            "complete": "complete",
        }
        phase = phase_map.get(self.phase, "preflight")
        home = (
            {"x": self.home_map[0], "y": self.home_map[1]}
            if self.home_map is not None else None
        )
        goal = (
            {"x": self.current_goal_map[0], "y": self.current_goal_map[1]}
            if self.current_goal_map is not None else None
        )
        status = {
            "phase": phase,
            "missionStatus": {
                "internal_phase": self.phase,
                "reason": self.reason,
                "message": self.message,
                "detected_tracks": len(self.detected_tracks),
                "localized_survivors": len(self.localized_survivors),
                "home": home,
                "goal": goal,
                "actuation_enabled": False,
                "sensor_inputs_fresh": self.inputs_fresh(),
            },
            "exitFound": False,
            "entry": home,
            "exit": home,
            "log": self.message,
            "logLevel": "alert" if self.phase in {"hold", "emergency"} else "info",
        }
        encoded = json.dumps(status, separators=(",", ":"))
        if not force and encoded == self.last_status:
            return
        self.last_status = encoded
        msg = String()
        msg.data = encoded
        self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
