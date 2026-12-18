import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class VirtualX2Simulator(Node):
    def __init__(self):
        super().__init__('virtual_x2_simulator')

        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.start_time = time.monotonic()
        self.angle_min = -math.pi
        self.angle_increment = math.radians(1.0)
        self.sample_count = 360
        self.range_min = 0.10
        self.range_max = 8.0

        # Indoor room boundaries: 8 m x 6 m.
        self.segments = [
            ((0, 0), (8, 0)),
            ((8, 0), (8, 6)),
            ((8, 6), (0, 6)),
            ((0, 6), (0, 0)),
        ]

        # Static rectangular obstacles.
        rectangles = [
            (2.0, 1.5, 2.8, 2.2),
            (5.0, 1.0, 5.8, 2.0),
            (3.5, 4.0, 4.5, 4.8),
        ]

        for x1, y1, x2, y2 in rectangles:
            self.segments.extend([
                ((x1, y1), (x2, y1)),
                ((x2, y1), (x2, y2)),
                ((x2, y2), (x1, y2)),
                ((x1, y2), (x1, y1)),
            ])

        self.create_timer(0.1, self.publish_simulation)
        self.get_logger().info(
            'Virtual X2 LiDAR simulator started. '
            'Publishing /scan and /odom at 10 Hz.'
        )

    def robot_pose(self, elapsed):
        # Repeatable figure-eight-like indoor movement.
        w = 0.12
        x = 4.0 + 1.1 * math.cos(w * elapsed)
        y = 3.0 + 0.8 * math.sin(2.0 * w * elapsed)

        dx = -1.1 * w * math.sin(w * elapsed)
        dy = 1.6 * w * math.cos(2.0 * w * elapsed)
        yaw = math.atan2(dy, dx)

        return x, y, yaw, dx, dy

    def ray_distance(self, ox, oy, angle):
        rx = math.cos(angle)
        ry = math.sin(angle)
        nearest = self.range_max

        for (x1, y1), (x2, y2) in self.segments:
            sx = x2 - x1
            sy = y2 - y1
            qx = x1 - ox
            qy = y1 - oy

            denominator = rx * sy - ry * sx
            if abs(denominator) < 1e-9:
                continue

            distance = (qx * sy - qy * sx) / denominator
            segment_pos = (qx * ry - qy * rx) / denominator

            if distance >= self.range_min and 0.0 <= segment_pos <= 1.0:
                nearest = min(nearest, distance)

        return nearest

    def publish_simulation(self):
        elapsed = time.monotonic() - self.start_time
        x, y, yaw, vx, vy = self.robot_pose(elapsed)

        now = self.get_clock().now().to_msg()
        half_yaw = yaw / 2.0

        # Publish simulated odometry.
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.orientation.z = math.sin(half_yaw)
        odom.pose.pose.orientation.w = math.cos(half_yaw)
        odom.twist.twist.linear.x = vx * math.cos(yaw) + vy * math.sin(yaw)
        odom.twist.twist.linear.y = -vx * math.sin(yaw) + vy * math.cos(yaw)
        odom_pub = self.odom_pub
        odom_pub.publish(odom)

        # Publish odom -> base_link transform.
        transform = TransformStamped()
        transform.header.stamp = now
        transform.header.frame_id = 'odom'
        transform.child_frame_id = 'base_link'
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.rotation.z = math.sin(half_yaw)
        transform.transform.rotation.w = math.cos(half_yaw)
        self.tf_broadcaster.sendTransform(transform)

        # Generate 360 simulated laser measurements.
        scan = LaserScan()
        scan.header.stamp = now
        scan.header.frame_id = 'base_link'
        scan.angle_min = self.angle_min
        scan.angle_increment = self.angle_increment
        scan.angle_max = (
            self.angle_min + (self.sample_count - 1) * self.angle_increment
        )
        scan.time_increment = 0.0
        scan.scan_time = 0.1
        scan.range_min = self.range_min
        scan.range_max = self.range_max

        scan.ranges = [
            self.ray_distance(
                x, y, yaw + self.angle_min + i * self.angle_increment
            )
            for i in range(self.sample_count)
        ]
        scan.intensities = []
        self.scan_pub.publish(scan)


def main(args=None):
    rclpy.init(args=args)
    node = VirtualX2Simulator()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
