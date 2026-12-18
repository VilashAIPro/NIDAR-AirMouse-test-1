import os
import cv2

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class PhoneCameraNode(Node):

    def __init__(self):
        super().__init__('nidar_phone_camera')

        self.bridge = CvBridge()

        self.stream_url = os.getenv('NIDAR_CAMERA_URL', '')

        if not self.stream_url:
            self.get_logger().error(
                'NIDAR_CAMERA_URL environment variable is not set.'
            )
            raise RuntimeError('Camera URL is missing')

        self.publisher = self.create_publisher(
            Image,
            '/nidar/camera/image_raw',
            10
        )

        self.cap = cv2.VideoCapture(self.stream_url)

        if not self.cap.isOpened():
            raise RuntimeError('Could not connect to phone camera')

        self.timer = self.create_timer(0.1, self.publish_frame)

        self.get_logger().info('Phone camera connected.')
        self.get_logger().info(
            'Publishing images on /nidar/camera/image_raw'
        )

    def publish_frame(self):
        ret, frame = self.cap.read()

        if not ret:
            self.get_logger().warning('Could not read camera frame.')
            return

        msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'phone_camera_frame'

        self.publisher.publish(msg)

    def destroy_node(self):
        if hasattr(self, 'cap'):
            self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = None

    try:
        node = PhoneCameraNode()
        rclpy.spin(node)
    except (RuntimeError, KeyboardInterrupt) as error:
        if node is not None:
            node.get_logger().info(str(error))
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
