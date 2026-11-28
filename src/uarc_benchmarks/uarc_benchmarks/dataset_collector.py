"""Auto-labelled YOLO dataset from the rover simulation (SIMULATION).

The rover drives the same station-and-scan route as detection_accuracy, but over more stations.
Each camera frame is labelled from ground truth: the target cube's 8 corners are projected
through the pinhole camera model (hfov, image size) from the ground-truth rover pose.
  fully visible + not occluded  -> image + one box (class 0 = red_target)
  outside the FOV / occluded     -> image + empty label (negative), kept with `neg_ratio`
  FOV edge / partly occluded     -> skipped (ambiguous)
The colour detector runs alongside as a check: label/colour-box IoU is logged per frame
(results/dataset/<tag>_check.csv), so a wrong camera model shows up as low IoU.

ros2 run uarc_benchmarks dataset_collector --ros-args -p out:=~/uarc_ws/datasets/red_target
"""
import math
import os
import random

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from uarc_benchmarks.common import CsvLog, results_dir
from uarc_benchmarks.detection_accuracy import DetectionAccuracy, wrap

STATIONS = [0.0, 0.0, 3.5, 0.0, 3.5, 4.0, 5.5, 3.5, 0.0, 2.0, 5.0, 1.5, 6.0, 0.0, 2.0, 4.5, 4.5, 4.8]


def iou(a, b):
    ax0, ay0, ax1, ay1 = a
    bx0, by0, bx1, by1 = b
    iw, ih = max(0, min(ax1, bx1) - max(ax0, bx0)), max(0, min(ay1, by1) - max(ay0, by0))
    inter = iw * ih
    union = (ax1 - ax0) * (ay1 - ay0) + (bx1 - bx0) * (by1 - by0) - inter
    return inter / union if union > 0 else 0.0


class DatasetCollector(DetectionAccuracy):
    def __init__(self):
        super().__init__()
        self.declare_parameter('out', os.path.expanduser('~/uarc_ws/datasets/red_target'))
        self.declare_parameter('camera_height', 0.22)   # m above ground (checked by IoU)
        self.declare_parameter('neg_ratio', 0.25)        # keep this share of negative frames
        self.declare_parameter('every_n', 2)             # keep every n-th camera frame
        self.declare_parameter('target_z', 0.2)          # cube centre height (world sdf)
        self.set_parameters([rclpy.parameter.Parameter('stations', value=STATIONS)])
        out = os.path.expanduser(self.get_parameter('out').value)
        os.makedirs(f'{out}/images', exist_ok=True)
        os.makedirs(f'{out}/labels', exist_ok=True)
        self.out, self.n_img, self.n_pos, self.n_neg = out, 0, 0, 0
        self.check = CsvLog(f'{results_dir("dataset")}/{self.get_parameter("tag").value}_check.csv',
                            ['file', 'dist_m', 'label_box', 'color_box', 'iou'])
        self.create_subscription(Image, '/camera/image_raw', self._on_image, qos_profile_sensor_data)

    def _on_det(self, d):          # not scoring here
        pass

    def _project(self, s, W, H):
        """Bounding box (x0, y0, x1, y1) in pixels of the target cube, or None if behind."""
        gp = lambda k: self.get_parameter(k).value  # noqa: E731
        off, cz = gp('camera_offset'), gp('camera_height')
        yaw = self._yaw(s)
        cx, cy = s.position.x + off * math.cos(yaw), s.position.y + off * math.sin(yaw)
        tx, ty, half = self.target
        tz = gp('target_z')
        f = (W / 2.0) / math.tan(gp('hfov') / 2.0)
        us, vs = [], []
        for dx in (-half, half):
            for dy in (-half, half):
                for dz in (-half, half):
                    wx, wy, wz = tx + dx - cx, ty + dy - cy, tz + dz - cz
                    xc = wx * math.cos(yaw) + wy * math.sin(yaw)
                    yc = -wx * math.sin(yaw) + wy * math.cos(yaw)
                    if xc <= 0.05:
                        return None
                    us.append(W / 2.0 - f * yc / xc)
                    vs.append(H / 2.0 - f * wz / xc)
        return (max(0, min(us)), max(0, min(vs)), min(W, max(us)), min(H, max(vs)))

    def _on_image(self, m):
        if not self.scanning:
            return
        self.n_img += 1
        if self.n_img % int(self.get_parameter('every_n').value):
            return
        s = self._pose_at(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
        if s is None:
            return
        gt, why, dist, _ = self._ground_truth(s)
        if gt == 'ign' or (gt == 'neg' and random.random() > self.get_parameter('neg_ratio').value):
            return
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
        bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if m.encoding == 'rgb8' else img.copy()
        W, H = m.width, m.height
        name = f'{self.get_parameter("tag").value}_{self.station}_{self.n_img:06d}'
        label = ''
        if gt == 'pos':
            box = self._project(s, W, H)
            if box is None or box[2] - box[0] < 3 or box[3] - box[1] < 3:
                return
            x0, y0, x1, y1 = box
            label = f'0 {(x0 + x1) / 2 / W:.6f} {(y0 + y1) / 2 / H:.6f} {(x1 - x0) / W:.6f} {(y1 - y0) / H:.6f}\n'
            dets = self.colour.detect(bgr)
            if dets:
                _, _, x, y, w, h = max(dets, key=lambda d: d[4] * d[5])
                self.check.row(name, f'{dist:.2f}', f'{x0:.0f},{y0:.0f},{x1:.0f},{y1:.0f}',
                               f'{x},{y},{x + w},{y + h}', f'{iou(box, (x, y, x + w, y + h)):.3f}')
            self.n_pos += 1
        else:
            self.n_neg += 1
        cv2.imwrite(f'{self.out}/images/{name}.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, 92])
        with open(f'{self.out}/labels/{name}.txt', 'w') as f:
            f.write(label)

    def run(self):
        from uarc_perception.detectors import ColorTargetDetector
        self.colour = ColorTargetDetector()
        super().run()
        self.get_logger().info(f'dataset: {self.n_pos} positive + {self.n_neg} negative images -> {self.out}')


def main():
    rclpy.init()
    n = DatasetCollector()
    try:
        n.run()
    except KeyboardInterrupt:
        pass
    finally:
        n.scanning = False
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
