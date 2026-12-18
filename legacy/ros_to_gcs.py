

import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import websocket


class NidarGCSPublisher(Node):
    def __init__(self):
        super().__init__('nidar_gcs_publisher')

        self.ws = None
        self.last_connect_attempt = 0

        self.subscription = self.create_subscription(
            String,
            '/nidar/tracking',
            self.tracking_callback,
            10
        )

        self.get_logger().info(
            'NIDAR ROS-to-GCS bridge started. Listening on /nidar/tracking'
        )

    def connect_websocket(self):
        if self.ws is not None:
            try:
                if self.ws.connected:
                    return True
                self.ws.close()
            except Exception:
                pass
            self.ws = None

        if time.time() - self.last_connect_attempt < 3:
            return False

        self.last_connect_attempt = time.time()

        try:
            self.ws = websocket.create_connection(
                'ws://localhost:8765',
                timeout=2
            )
            self.ws.settimeout(0.5)
            self.get_logger().info('Connected to NIDAR GCS WebSocket')
            return True

        except Exception as error:
            self.get_logger().warning(
                f'GCS connection unavailable: {error}'
            )
            self.ws = None
            return False

    def tracking_callback(self, msg):
        try:
            detection_data = json.loads(msg.data)

            payload = {
                'source': 'NIDAR_ROS2',
                'bridgeStatus': 'online',
                'timestamp': detection_data.get('timestamp'),
                'person_count': detection_data.get('person_count', 0),
                'detections': detection_data.get('detections', [])
            }

            if self.connect_websocket():
                self.ws.send(json.dumps(payload))
                self.get_logger().info(
                    f'Forwarded {payload["person_count"]} person detection(s) to GCS'
                )

        except json.JSONDecodeError:
            self.get_logger().error('Invalid JSON received from ROS tracking topic')

        except Exception as error:
            self.get_logger().error(f'Forwarding error: {error}')
            try:
                if self.ws:
                    self.ws.close()
            except Exception:
                pass
            self.ws = None

    def destroy_node(self):
        if self.ws:
            try:
                self.ws.close()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = NidarGCSPublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

