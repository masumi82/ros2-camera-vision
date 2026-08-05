import os

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Int32, String
from cv_bridge import CvBridge
import cv2


def find_cascade_file() -> str:
    """Locate the Haar cascade shipped with OpenCV (pip and apt layouts)."""
    candidates = []
    data_dir = getattr(cv2, 'data', None)
    if data_dir is not None:
        candidates.append(os.path.join(data_dir.haarcascades,
                                       'haarcascade_frontalface_default.xml'))
    candidates.append(
        '/usr/share/opencv4/haarcascades/haarcascade_frontalface_default.xml')
    for path in candidates:
        if os.path.exists(path):
            return path
    raise FileNotFoundError('haarcascade_frontalface_default.xml not found')


class FaceDetector(Node):
    """Subscribes to a camera image topic, detects faces with a Haar cascade,
    publishes the face count and an annotated image with bounding boxes."""

    def __init__(self):
        super().__init__('face_detector')
        self.declare_parameter('input_topic', '/image')
        self.declare_parameter('min_face_size', 30)
        input_topic = str(self.get_parameter('input_topic').value)
        self.min_face_size = int(self.get_parameter('min_face_size').value or 30)

        self.bridge = CvBridge()
        self.cascade = cv2.CascadeClassifier(find_cascade_file())
        self.frame_count = 0

        self.subscription = self.create_subscription(
            Image, input_topic, self.on_image, 10)
        self.annotated_pub = self.create_publisher(Image, '/image_annotated', 10)
        self.count_pub = self.create_publisher(Int32, '/face_count', 10)
        # Same summary format as object_detector, so detection_monitor can
        # watch this node too (watch_class:=face).
        self.summary_pub = self.create_publisher(String, '/detections', 10)

        self.get_logger().info(
            f'listening on {input_topic}, publishing /image_annotated and /face_count')

    def on_image(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        faces = self.cascade.detectMultiScale(
            gray, scaleFactor=1.1, minNeighbors=5,
            minSize=(self.min_face_size, self.min_face_size))

        for (x, y, w, h) in faces:
            cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
        cv2.putText(frame, f'faces: {len(faces)}', (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)

        out = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        out.header = msg.header
        self.annotated_pub.publish(out)

        count = Int32()
        count.data = len(faces)
        self.count_pub.publish(count)

        summary = String()
        summary.data = ', '.join(['face'] * len(faces))
        self.summary_pub.publish(summary)

        self.frame_count += 1
        if self.frame_count % 30 == 0:
            self.get_logger().info(
                f'{self.frame_count} frames processed, last count: {len(faces)}')


def main(args=None):
    rclpy.init(args=args)
    node = FaceDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
