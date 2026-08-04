import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CompressedImage
from cv_bridge import CvBridge
import cv2
import numpy as np


class Decompressor(Node):
    """Subscribes to a JPEG-compressed image topic (as published by
    image_transport on the camera side) and republishes raw images,
    so downstream nodes can keep using sensor_msgs/Image while only
    the compressed stream crosses the Wi-Fi link (~1/40 bandwidth)."""

    def __init__(self):
        super().__init__('decompressor')
        self.declare_parameter('input_topic', '/image_raw/compressed')
        self.declare_parameter('output_topic', '/image_decompressed')
        input_topic = str(self.get_parameter('input_topic').value)
        output_topic = str(self.get_parameter('output_topic').value)

        self.bridge = CvBridge()
        self.frame_count = 0
        self.subscription = self.create_subscription(
            CompressedImage, input_topic, self.on_image, qos_profile_sensor_data)
        self.publisher = self.create_publisher(Image, output_topic, 10)
        self.get_logger().info(f'{input_topic} -> {output_topic}')

    def on_image(self, msg: CompressedImage):
        frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            self.get_logger().warn('failed to decode compressed frame')
            return
        out = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        out.header = msg.header
        self.publisher.publish(out)

        self.frame_count += 1
        if self.frame_count % 90 == 0:
            self.get_logger().info(f'{self.frame_count} frames decompressed')


def main(args=None):
    rclpy.init(args=args)
    node = Decompressor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
