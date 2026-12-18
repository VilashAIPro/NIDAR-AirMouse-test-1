import json
import math
import socket
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from std_msgs.msg import String, Bool
from tf2_ros import Buffer, TransformListener, TransformException


def quaternion_yaw(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class NidarGCSBridge(Node):
    """Forward ROS map, pose and navigation overlays to the local GCS UDP bridge."""

    def __init__(self):
        super().__init__('nidar_gcs_bridge')
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp_target = ("127.0.0.1", 8766)
        self.declare_parameter("command_port", 8767)
        self.command_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.command_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.command_socket.bind(
            ("127.0.0.1", int(self.get_parameter("command_port").value))
        )
        self.command_socket.setblocking(False)
        self.command_pub = self.create_publisher(String, "/nidar/gcs_command", 10)

        self.display_resolution = 0.25
        self.map_origin_x = 0.0
        self.map_origin_y = 0.0
        self.map_origin_yaw = 0.0
        self.display_rows = 0
        self.map_ready = False
        self.latest_odom = None
        self.latest_obstacles = []
        self.pending_mission_status = None
        self.pending_survivors = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        odom_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE
        )

        self.create_subscription(OccupancyGrid, '/map', self.map_callback, map_qos)
        self.create_subscription(
            OccupancyGrid, '/nidar/local_costmap', self.local_costmap_callback, 10
        )
        self.create_subscription(Odometry, '/odom', self.odom_callback, odom_qos)
        self.create_subscription(String, '/nidar/obstacles', self.obstacle_callback, 10)
        self.create_subscription(Path, '/nidar/planned_path', self.path_callback, 10)
        self.create_subscription(Bool, '/nidar/path_valid', self.safety_callback, 10)
        self.create_subscription(
            String, '/nidar/planner/status', self.planner_callback, 10
        )
        self.create_subscription(
            String, '/nidar/tracking', self.tracking_callback, 10
        )
        self.create_subscription(
            String, '/nidar/survivors', self.localized_survivors_callback, 10
        )
        self.create_subscription(
            String, '/nidar/mission/status', self.mission_status_callback, 10
        )
        self.create_timer(0.05, self.poll_commands)

        self.get_logger().info('NIDAR GCS ROS 2 bridge started.')
        self.get_logger().info('Forwarding map, pose, obstacles, route and safety telemetry.')

    def send_packet(self, packet):
        try:
            payload = json.dumps(packet, separators=(',', ':')).encode('utf-8')
            self.udp.sendto(payload, self.udp_target)
        except (OSError, ValueError) as error:
            self.get_logger().error(f'UDP send failed: {error}')

    def world_to_display(self, x, y):
        dx, dy = x - self.map_origin_x, y - self.map_origin_y
        c, s = math.cos(self.map_origin_yaw), math.sin(self.map_origin_yaw)
        local_x = c * dx + s * dy
        local_y = -s * dx + c * dy
        grid_x = local_x / self.display_resolution
        # ROS OccupancyGrid row 0 is the bottom row; canvas row 0 is the top.
        grid_y = self.display_rows - local_y / self.display_resolution
        return grid_x, grid_y

    def transform_odom_to_map(self, x, y, yaw, source_frame='odom'):
        if source_frame == 'map':
            return x, y, yaw
        transform = self.tf_buffer.lookup_transform(
            'map', source_frame or 'odom', rclpy.time.Time()
        )
        t = transform.transform.translation
        tf_yaw = quaternion_yaw(transform.transform.rotation)
        mx = t.x + math.cos(tf_yaw) * x - math.sin(tf_yaw) * y
        my = t.y + math.sin(tf_yaw) * x + math.cos(tf_yaw) * y
        return mx, my, tf_yaw + yaw

    def map_callback(self, msg):
        if (
            msg.info.resolution <= 0
            or msg.info.width <= 0
            or msg.info.height <= 0
            or len(msg.data) != msg.info.width * msg.info.height
        ):
            self.get_logger().warning('Ignoring malformed occupancy grid.')
            return
        factor = max(1, round(self.display_resolution / msg.info.resolution))
        rows = []
        for y in range(0, msg.info.height, factor):
            row = []
            for x in range(0, msg.info.width, factor):
                block = []
                for by in range(y, min(y + factor, msg.info.height)):
                    start = by * msg.info.width + x
                    end = min(x + factor, msg.info.width)
                    block.extend(msg.data[start:end])
                if any(value >= 65 for value in block):
                    cell = 3
                elif block and all(0 <= value <= 20 for value in block):
                    cell = 1
                else:
                    cell = 2
                row.append(cell)
            rows.append(row)

        self.map_origin_x = msg.info.origin.position.x
        self.map_origin_y = msg.info.origin.position.y
        self.map_origin_yaw = quaternion_yaw(msg.info.origin.orientation)
        self.display_resolution = msg.info.resolution * factor
        rows.reverse()
        self.display_rows = len(rows)
        self.map_ready = True
        self.send_packet({
            'source': 'NIDAR_ROS2',
            'grid': rows,
            'mapResolution': self.display_resolution,
        })
        if self.pending_mission_status is not None:
            pending = String()
            pending.data = self.pending_mission_status
            self.pending_mission_status = None
            self.mission_status_callback(pending)
        if self.pending_survivors is not None:
            pending = String()
            pending.data = self.pending_survivors
            self.pending_survivors = None
            self.localized_survivors_callback(pending)

    def odom_callback(self, msg):
        self.latest_odom = msg
        if not self.map_ready:
            return
        try:
            pose = msg.pose.pose
            px, py, heading = self.transform_odom_to_map(
                pose.position.x, pose.position.y,
                quaternion_yaw(pose.orientation), msg.header.frame_id or 'odom'
            )
        except TransformException:
            return
        grid_x, grid_y = self.world_to_display(px, py)
        self.send_packet({
            'source': 'NIDAR_ROS2',
            'x': grid_x,
            'y': grid_y,
            'headingRad': heading,
            'speed': math.hypot(
                msg.twist.twist.linear.x,
                msg.twist.twist.linear.y
            ),
            'mapResolution': self.display_resolution,
        })


    def local_costmap_callback(self, msg):
        if not self.map_ready or msg.info.resolution <= 0:
            return
        candidates = []
        for gy in range(msg.info.height):
            row_start = gy * msg.info.width
            for gx in range(msg.info.width):
                cost = int(msg.data[row_start + gx])
                if cost >= 50:
                    candidates.append((gx, gy, cost))
        if len(candidates) > 1000:
            stride = math.ceil(len(candidates) / 1000)
            candidates = candidates[::stride]

        try:
            source_frame = msg.header.frame_id or 'odom'
            if source_frame == 'map':
                tx = ty = tf_yaw = 0.0
            else:
                transform = self.tf_buffer.lookup_transform(
                    'map', source_frame, rclpy.time.Time()
                )
                t = transform.transform.translation
                tx, ty = t.x, t.y
                tf_yaw = quaternion_yaw(transform.transform.rotation)

            origin = msg.info.origin.position
            origin_yaw = quaternion_yaw(msg.info.origin.orientation)
            oc, os = math.cos(origin_yaw), math.sin(origin_yaw)
            tc, ts = math.cos(tf_yaw), math.sin(tf_yaw)
            points = []
            for gx, gy, cost in candidates:
                lx = (gx + 0.5) * msg.info.resolution
                ly = (gy + 0.5) * msg.info.resolution
                wx = origin.x + oc * lx - os * ly
                wy = origin.y + os * lx + oc * ly
                mx = tx + tc * wx - ts * wy
                my = ty + ts * wx + tc * wy
                dx, dy = self.world_to_display(mx, my)
                points.append({'x': round(dx, 2), 'y': round(dy, 2), 'cost': cost})
            self.send_packet({
                'source': 'NIDAR_ROS2',
                'localCostmap': points,
                'mapResolution': self.display_resolution,
            })
        except TransformException:
            return

    def obstacle_callback(self, msg):
        if not self.map_ready or self.latest_odom is None:
            return
        try:
            packet = json.loads(msg.data)
            odom = self.latest_odom
            pose = odom.pose.pose
            yaw = quaternion_yaw(pose.orientation)
            source_frame = odom.header.frame_id or 'odom'
            if source_frame == 'map':
                tx = ty = tf_yaw = 0.0
            else:
                transform = self.tf_buffer.lookup_transform(
                    'map', source_frame, rclpy.time.Time()
                )
                t = transform.transform.translation
                tx, ty = t.x, t.y
                tf_yaw = quaternion_yaw(transform.transform.rotation)
            oc, os = math.cos(yaw), math.sin(yaw)
            tc, ts = math.cos(tf_yaw), math.sin(tf_yaw)
            map_points = []
            for point in packet.get('points', []):
                lx, ly = float(point['x']), float(point['y'])
                ox = pose.position.x + oc * lx - os * ly
                oy = pose.position.y + os * lx + oc * ly
                mx = tx + tc * ox - ts * oy
                my = ty + ts * ox + tc * oy
                gx, gy = self.world_to_display(mx, my)
                map_points.append({'x': round(gx, 2), 'y': round(gy, 2)})
            self.latest_obstacles = map_points
            self.send_packet({
                'source': 'NIDAR_ROS2',
                'obstacles': map_points,
                'mapResolution': self.display_resolution,
            })
        except (ValueError, TypeError, KeyError, json.JSONDecodeError, TransformException):
            return

    def path_callback(self, msg):
        if not self.map_ready:
            return
        try:
            source_frame = msg.header.frame_id or (
                msg.poses[0].header.frame_id if msg.poses else 'odom'
            )
            if source_frame == 'map':
                tx = ty = tf_yaw = 0.0
            else:
                transform = self.tf_buffer.lookup_transform(
                    'map', source_frame, rclpy.time.Time()
                )
                t = transform.transform.translation
                tx, ty = t.x, t.y
                tf_yaw = quaternion_yaw(transform.transform.rotation)
            tc, ts = math.cos(tf_yaw), math.sin(tf_yaw)
            points = []
            for pose_stamped in msg.poses:
                p = pose_stamped.pose
                mx = tx + tc * p.position.x - ts * p.position.y
                my = ty + ts * p.position.x + tc * p.position.y
                gx, gy = self.world_to_display(mx, my)
                points.append({'x': round(gx, 2), 'y': round(gy, 2)})
            self.send_packet({
                'source': 'NIDAR_ROS2',
                'plannedPath': points,
                'mapResolution': self.display_resolution,
            })
        except TransformException:
            return

    def tracking_callback(self, msg):
        """Forward visual tracks as detections, never as localized survivors."""
        try:
            payload = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if not isinstance(payload, dict):
            return
        detections = payload.get("detections", [])
        if not isinstance(detections, list):
            return
        survivors = []
        for detection in detections:
            if not isinstance(detection, dict):
                continue
            track_id = detection.get("person_id", detection.get("track_id"))
            if track_id is None:
                continue
            try:
                confidence = max(0.0, min(100.0, float(detection.get("confidence", 0.0)) * 100.0))
            except (TypeError, ValueError):
                confidence = 0.0
            survivors.append({
                "id": f"P{int(track_id):03d}" if str(track_id).isdigit() else str(track_id),
                "name": f"Person track {track_id}",
                "found": False,
                "status": "DETECTED - LOCATION PENDING",
                "confidence": round(confidence, 1),
                "method": "YOLO11 + ByteTrack",
                "grid": "LOCATION PENDING",
            })
        self.send_packet({
            "source": "NIDAR_ROS2",
            "detections": {
                "person_count": int(payload.get("person_count", len(survivors))),
                "unique_person_count": int(payload.get("unique_person_count", 0)),
            },
            "survivors": survivors,
        })

    def localized_survivors_callback(self, msg):
        """Forward only independently localized survivor coordinates."""
        if not self.map_ready:
            self.pending_survivors = msg.data
            return
        try:
            payload = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if not isinstance(payload, dict):
            return
        survivors = []
        for item in payload.get("survivors", []):
            if not isinstance(item, dict):
                continue
            try:
                world_x, world_y = float(item["x"]), float(item["y"])
                gx, gy = self.world_to_display(world_x, world_y)
                confidence = max(0.0, min(100.0, float(item.get("confidence", 0.0))))
            except (KeyError, TypeError, ValueError):
                continue
            survivors.append({
                "id": str(item.get("id", "UNKNOWN")),
                "name": str(item.get("name", "Localized survivor")),
                "found": True,
                "status": "LOCALIZED",
                "confidence": round(confidence, 1),
                "method": str(item.get("method", "External depth/geometry localizer")),
                "x": round(gx, 2),
                "y": round(gy, 2),
                "grid": f"{round(gx)},{round(gy)}",
            })
        self.send_packet({"source": "NIDAR_ROS2", "survivors": survivors})

    def mission_status_callback(self, msg):
        if not self.map_ready:
            self.pending_mission_status = msg.data
            return
        try:
            packet = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if not isinstance(packet, dict):
            return
        home = packet.get("entry")
        exit_point = packet.get("exit")
        try:
            if isinstance(home, dict) and "x" in home and "y" in home:
                gx, gy = self.world_to_display(float(home["x"]), float(home["y"]))
                packet["entry"] = {"x": round(gx, 2), "y": round(gy, 2)}
            if isinstance(exit_point, dict) and "x" in exit_point and "y" in exit_point:
                gx, gy = self.world_to_display(float(exit_point["x"]), float(exit_point["y"]))
                packet["exit"] = {"x": round(gx, 2), "y": round(gy, 2)}
            mission_status = packet.get("missionStatus")
            if isinstance(mission_status, dict):
                goal = mission_status.get("goal")
                if isinstance(goal, dict) and "x" in goal and "y" in goal:
                    gx, gy = self.world_to_display(float(goal["x"]), float(goal["y"]))
                    mission_status["goal_display"] = {"x": round(gx, 2), "y": round(gy, 2)}
        except (TypeError, ValueError):
            self.get_logger().warning("Ignored malformed map-frame mission coordinates.")
            return
        packet["source"] = "NIDAR_ROS2"
        self.send_packet(packet)

    def poll_commands(self):
        """Receive localhost-only GCS requests and publish them to ROS."""
        while True:
            try:
                data, _address = self.command_socket.recvfrom(4096)
            except BlockingIOError:
                return
            except OSError as error:
                self.get_logger().error(f"GCS command socket error: {error}")
                return
            try:
                packet = json.loads(data.decode("utf-8"))
                if not isinstance(packet, dict) or packet.get("source") != "NIDAR_GCS_COMMAND":
                    continue
                command = str(packet.get("command", ""))
                if command not in {
                    "pre_flight", "start_mission", "pause", "resume",
                    "return_to_exit", "emergency_stop", "emergency_reset",
                    "reset_session",
                }:
                    continue
                message = String()
                message.data = json.dumps({
                    "command": command,
                    "source": "gcs",
                    "received_at": time.time(),
                })
                self.command_pub.publish(message)
            except (UnicodeDecodeError, ValueError, TypeError):
                self.get_logger().warning("Ignored malformed GCS command datagram.")

    def safety_callback(self, msg):
        self.send_packet({
            'source': 'NIDAR_ROS2',
            'safetyStatus': {
                'valid': bool(msg.data),
                'status': 'SAFE' if msg.data else 'HOLD',
            },
        })

    def planner_callback(self, msg):
        try:
            status = json.loads(msg.data)
        except (ValueError, TypeError):
            status = {'message': msg.data}
        self.send_packet({'source': 'NIDAR_ROS2', 'plannerStatus': status})


def main(args=None):
    rclpy.init(args=args)
    node = NidarGCSBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.udp.close()
        node.command_socket.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
