import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2


class FileImagePublisher(Node):
    """Publishes a still image file repeatedly, standing in for a camera
    while no real camera is attached (e.g. before the Raspberry Pi arrives)."""

    def __init__(self):
        super().__init__('file_image_publisher')
        self.declare_parameter('image_path', '')
        self.declare_parameter('rate_hz', 5.0)

        image_path = str(self.get_parameter('image_path').value)
        rate_hz = float(self.get_parameter('rate_hz').value or 5.0)

        self.frame = cv2.imread(image_path)
        if self.frame is None:
            raise RuntimeError(f'could not read image: {image_path!r}')

        self.bridge = CvBridge()
        self.publisher = self.create_publisher(Image, '/image', 10)
        self.timer = self.create_timer(1.0 / rate_hz, self.on_timer)
        self.get_logger().info(f'publishing {image_path} on /image at {rate_hz} Hz')

    def on_timer(self):
        msg = self.bridge.cv2_to_imgmsg(self.frame, encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera'
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = FileImagePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
