
import os

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from std_msgs.msg import String

from cv_bridge import CvBridge
from ultralytics import YOLO

from datetime import datetime, timezone
from ament_index_python.packages import get_package_share_directory
import cv2
import json


class PersonDetectionNode(Node):

    def __init__(self):
        super().__init__('nidar_person_detection')

        self.bridge = CvBridge()
        self.declare_parameter("model_path", "")
        configured_path = str(self.get_parameter("model_path").value).strip()
        model_path = configured_path or os.environ.get("NIDAR_YOLO_MODEL", "")
        if not model_path:
            model_path = os.path.join(
                get_package_share_directory("nidar_vision"),
                "models",
                "yolo11n.pt",
            )
        if not os.path.isfile(model_path):
            raise FileNotFoundError(
                f"YOLO model not found at {model_path!r}; set NIDAR_YOLO_MODEL."
            )
        self.model = YOLO(model_path)

        self.seen_ids = set()
        self.track_to_person = {}
        self.next_person_number = 1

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

        self.tracking_pub = self.create_publisher(
            String,
            '/nidar/tracking',
            10
        )

        self.image_pub = self.create_publisher(
            Image,
            '/nidar/camera/detection_image',
            10
        )

        self.get_logger().info(
            'NIDAR YOLO + ByteTrack tracking started'
        )

    def image_callback(self, msg):

        try:
            frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8'
            )

            results = self.model.track(
                frame,
                persist=True,
                tracker='bytetrack.yaml',
                classes=[0],
                conf=0.45,
                imgsz=640,
                device='cpu',
                verbose=False
            )

            detections = []

            for result in results:
                if result.boxes is None:
                    continue

                for box in result.boxes:

                    x1, y1, x2, y2 = map(
                        int, box.xyxy[0].tolist()
                    )

                    confidence = float(box.conf[0])

                    track_id = None
                    person_number = None

                    if box.id is not None:
                        track_id = int(box.id[0].item())

                        if track_id not in self.track_to_person:
                            self.track_to_person[track_id] = (
                                self.next_person_number
                            )
                            self.next_person_number += 1

                        person_number = self.track_to_person[track_id]
                        self.seen_ids.add(track_id)

                    label = (
                        f'Person {person_number:03d}'
                        if person_number is not None
                        else 'Person -'
                    )

                    detections.append({
                        'class': 'person',
                        'track_id': track_id,
                        'person_id': person_number,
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
                        f'{label} {confidence:.2f}',
                        (x1, max(y1 - 10, 20)),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.6,
                        (0, 255, 0),
                        2
                    )

            output = {
                'timestamp': datetime.now(
                    timezone.utc
                ).isoformat(),
                'person_count': len(detections),
                'unique_person_count': len(self.seen_ids),
                'detections': detections
            }

            detection_msg = String()
            detection_msg.data = json.dumps(output)

            self.detection_pub.publish(detection_msg)
            self.tracking_pub.publish(detection_msg)

            cv2.putText(
                frame,
                f'Current: {len(detections)}  Unique: {len(self.seen_ids)}',
                (20, 35),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 255, 255),
                2
            )

            image_msg = self.bridge.cv2_to_imgmsg(
                frame,
                encoding='bgr8'
            )

            image_msg.header = msg.header
            self.image_pub.publish(image_msg)

        except Exception as error:
            self.get_logger().error(
                f'Processing error: {error}'
            )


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

