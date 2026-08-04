import os

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
import cv2


class ObjectDetector(Node):
    """Subscribes to a camera image topic, runs YOLOv4-tiny (80 COCO classes)
    via OpenCV DNN, publishes an annotated image and a summary string of
    detections (e.g. "person:0.82, cup:0.55")."""

    def __init__(self):
        super().__init__('object_detector')
        self.declare_parameter('input_topic', '/image')
        self.declare_parameter('model_dir',
                               os.path.expanduser('~/ros2_ws/models'))
        self.declare_parameter('conf_threshold', 0.4)
        input_topic = str(self.get_parameter('input_topic').value)
        model_dir = str(self.get_parameter('model_dir').value)
        self.conf = float(self.get_parameter('conf_threshold').value or 0.4)

        net = cv2.dnn.readNetFromDarknet(
            os.path.join(model_dir, 'yolov4-tiny.cfg'),
            os.path.join(model_dir, 'yolov4-tiny.weights'))
        self.model = cv2.dnn_DetectionModel(net)
        self.model.setInputParams(size=(416, 416), scale=1 / 255.0, swapRB=True)
        with open(os.path.join(model_dir, 'coco.names')) as f:
            self.names = f.read().strip().split('\n')

        self.bridge = CvBridge()
        self.frame_count = 0
        self.subscription = self.create_subscription(
            Image, input_topic, self.on_image, 1)  # depth 1: always newest frame
        self.annotated_pub = self.create_publisher(Image, '/image_detections', 10)
        self.summary_pub = self.create_publisher(String, '/detections', 10)
        self.get_logger().info(
            f'listening on {input_topic}, publishing /image_detections and /detections')

    def on_image(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        classes, scores, boxes = self.model.detect(
            frame, confThreshold=self.conf, nmsThreshold=0.4)

        labels = []
        for c, s, (x, y, w, h) in zip(classes, scores, boxes):
            name = self.names[int(c)]
            labels.append(f'{name}:{float(s):.2f}')
            cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
            cv2.putText(frame, f'{name} {float(s):.2f}', (x, max(y - 6, 12)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)

        out = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        out.header = msg.header
        self.annotated_pub.publish(out)

        summary = String()
        summary.data = ', '.join(labels)
        self.summary_pub.publish(summary)

        self.frame_count += 1
        if self.frame_count % 30 == 0:
            self.get_logger().info(
                f'{self.frame_count} frames, last: [{summary.data or "none"}]')


def main(args=None):
    rclpy.init(args=args)
    node = ObjectDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
