import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from std_msgs.msg import String

from cv_bridge import CvBridge
from ultralytics import YOLO

import cv2
import json


class PersonDetectionNode(Node):

    def __init__(self):
        super().__init__('nidar_person_detection')

        self.bridge = CvBridge()

        self.model = YOLO('yolo11n.pt')

        self.subscription = self.create_subscription(
            Image,
            '/nidar/camera/image_raw',
            self.image_callback,
            10
        )

        self.detection_pub = self.create_publisher(
            String,
            '/nidar/detections',
            10
        )

        self.image_pub = self.create_publisher(
            Image,
            '/nidar/camera/detection_image',
            10
        )

        self.get_logger().info('NIDAR YOLO person detection started')

    def image_callback(self, msg):

        frame = self.bridge.imgmsg_to_cv2(
            msg,
            desired_encoding='bgr8'
        )

        results = self.model.predict(
            frame,
            classes=[0],
            conf=0.45,
            imgsz=640,
            device='cpu',
            verbose=False
        )

        detections = []

        for result in results:
            for box in result.boxes:

                x1, y1, x2, y2 = map(
                    int, box.xyxy[0].tolist()
                )

                confidence = float(box.conf[0])

                detections.append({
                    'class': 'person',
                    'confidence': round(confidence, 3),
                    'bbox': [x1, y1, x2, y2]
                })

                cv2.rectangle(
                    frame,
                    (x1, y1),
                    (x2, y2),
                    (0, 255, 0),
                    2
                )

                cv2.putText(
                    frame,
                    f'Person {confidence:.2f}',
                    (x1, max(y1 - 10, 20)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 255, 0),
                    2
                )

        output = {
            'person_count': len(detections),
            'detections': detections
        }

        detection_msg = String()
        detection_msg.data = json.dumps(output)

        self.detection_pub.publish(detection_msg)

        image_msg = self.bridge.cv2_to_imgmsg(
            frame,
            encoding='bgr8'
        )

        image_msg.header = msg.header

        self.image_pub.publish(image_msg)


def main(args=None):

    rclpy.init(args=args)

    node = PersonDetectionNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
