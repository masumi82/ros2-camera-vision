import os
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
import cv2


class DetectionMonitor(Node):
    """Watches the /detections summary for a target class (default: person).
    When it appears, logs an event, saves a snapshot of the annotated image,
    and publishes an event message — with a cooldown so one visit does not
    produce hundreds of events."""

    def __init__(self):
        super().__init__('detection_monitor')
        self.declare_parameter('watch_class', 'person')
        self.declare_parameter('cooldown_sec', 10.0)
        self.declare_parameter('image_topic', '/image_detections')
        self.declare_parameter('save_dir',
                               os.path.expanduser('~/ros2_ws/detections'))
        self.watch = str(self.get_parameter('watch_class').value)
        self.cooldown = float(self.get_parameter('cooldown_sec').value or 10.0)
        image_topic = str(self.get_parameter('image_topic').value)
        self.save_dir = str(self.get_parameter('save_dir').value)
        os.makedirs(self.save_dir, exist_ok=True)

        self.bridge = CvBridge()
        self.last_image = None
        self.last_event_time = 0.0

        self.create_subscription(String, '/detections', self.on_summary, 10)
        self.create_subscription(Image, image_topic, self.on_image, 1)
        self.event_pub = self.create_publisher(String, '/detection_events', 10)

        self.get_logger().info(
            f'watching for "{self.watch}" (cooldown {self.cooldown}s, '
            f'snapshots -> {self.save_dir})')

    def on_image(self, msg: Image):
        self.last_image = msg

    def on_summary(self, msg: String):
        if self.watch not in msg.data:
            return
        now = time.monotonic()
        if now - self.last_event_time < self.cooldown:
            return
        self.last_event_time = now

        stamp = time.strftime('%Y%m%d_%H%M%S')
        path = ''
        if self.last_image is not None:
            path = os.path.join(self.save_dir, f'{self.watch}_{stamp}.png')
            cv2.imwrite(path, self.bridge.imgmsg_to_cv2(self.last_image, 'bgr8'))

        event = String()
        event.data = f'{stamp} {self.watch} detected [{msg.data}] snapshot={path or "n/a"}'
        self.event_pub.publish(event)
        self.get_logger().warn(f'EVENT: {event.data}')


def main(args=None):
    rclpy.init(args=args)
    node = DetectionMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
