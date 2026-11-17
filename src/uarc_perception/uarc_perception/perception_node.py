"""UARC perception node (shared by rover and drone).

  sub  <image_topic>          sensor_msgs/Image
  pub  /uarc/detections       uarc_interfaces/DetectionArray
       header.stamp = source image stamp, processing_ms = detector time
Parameters: image_topic, backend (color|yolo), yolo_weights, max_width, max_rate_hz, hfov
If YOLO cannot load (missing package/weights/GPU) it falls back to the color
backend and logs the reason; the robotics stack is never affected.
"""
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from uarc_interfaces.msg import Detection, DetectionArray
from uarc_perception.detectors import ColorTargetDetector, YoloDetector, bearing_from_pixel, timed


class PerceptionNode(Node):
    def __init__(self):
        super().__init__('uarc_perception')
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('backend', 'color')
        self.declare_parameter('yolo_weights', '')
        self.declare_parameter('target_label', 'red_target')
        self.declare_parameter('max_width', 640)
        self.declare_parameter('max_rate_hz', 10.0)
        self.declare_parameter('hfov', 1.047)
        gp = lambda k: self.get_parameter(k).value  # noqa: E731
        self.bridge = CvBridge()
        self.detector = ColorTargetDetector(gp('target_label'))
        if gp('backend') == 'yolo':
            try:
                self.detector = YoloDetector(gp('yolo_weights'))
                self.get_logger().info(f'YOLO backend on {self.detector.device}')
            except Exception as e:
                self.get_logger().warn(f'YOLO unavailable ({e}); falling back to color backend')
        self.pub = self.create_publisher(DetectionArray, '/uarc/detections', 10)
        self.create_subscription(Image, gp('image_topic'), self._on_image, qos_profile_sensor_data)
        self.min_period = 1.0 / max(0.1, gp('max_rate_hz'))
        self.last = 0.0
        self.get_logger().info(f'perception: backend={self.detector.name} topic={gp("image_topic")}')

    def _on_image(self, msg: Image):
        now = time.monotonic()
        if now - self.last < self.min_period:
            return
        self.last = now
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        mw = self.get_parameter('max_width').value
        if bgr.shape[1] > mw:
            s = mw / bgr.shape[1]
            bgr = cv2.resize(bgr, (mw, int(bgr.shape[0] * s)), interpolation=cv2.INTER_AREA)
        dets, ms = timed(self.detector.detect, bgr)
        out = DetectionArray()
        out.header = msg.header
        out.backend = self.detector.name
        out.processing_ms = float(ms)
        hfov = self.get_parameter('hfov').value
        for label, conf, x, y, w, h in dets:
            d = Detection(label=label, confidence=conf, x=x, y=y, width=w, height=h)
            d.bearing = float(bearing_from_pixel(x + w / 2.0, bgr.shape[1], hfov))
            out.detections.append(d)
        self.pub.publish(out)


def main():
    rclpy.init()
    n = PerceptionNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
