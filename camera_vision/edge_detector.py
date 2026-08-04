import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2


class EdgeDetector(Node):
    """Subscribes to a camera image topic, runs Canny edge detection,
    and publishes the annotated result on a new topic."""

    def __init__(self):
        super().__init__('edge_detector')
        # Input topic is a parameter so we can swap the camera source
        # (cam2image test images now, Raspberry Pi /image_raw later)
        # without touching the code.
        self.declare_parameter('input_topic', '/image')

        input_topic = str(self.get_parameter('input_topic').value)
        self.bridge = CvBridge()
        self.frame_count = 0

        self.subscription = self.create_subscription(
            Image, input_topic, self.on_image, 10)
        self.publisher = self.create_publisher(Image, '/image_edges', 10)

        self.get_logger().info(f'listening on {input_topic}, publishing /image_edges')

    def on_image(self, msg: Image):
        # ROS Image message -> OpenCV image (numpy array)
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        edges = cv2.Canny(gray, 100, 200)

        # OpenCV image -> ROS Image message, reuse the original timestamp
        out = self.bridge.cv2_to_imgmsg(edges, encoding='mono8')
        out.header = msg.header
        self.publisher.publish(out)

        self.frame_count += 1
        if self.frame_count % 30 == 0:
            self.get_logger().info(f'{self.frame_count} frames processed')


def main(args=None):
    rclpy.init(args=args)
    node = EdgeDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
