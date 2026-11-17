"""Perception timing: detector processing time (wall) and image->detection age (ROS clock).

Run with use_sim_time:=true in simulation so the age is measured on the sim clock.
ros2 run uarc_benchmarks perception_latency --ros-args -p use_sim_time:=true -p tag:=rover_color
CSV: results/perception/<tag>.csv
"""
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time

from uarc_benchmarks.common import CsvLog, results_dir, write_metadata
from uarc_interfaces.msg import DetectionArray


class PercLat(Node):
    def __init__(self):
        super().__init__('uarc_perception_latency')
        self.declare_parameter('tag', 'run')
        self.declare_parameter('samples', 300)
        tag = self.get_parameter('tag').value
        d = results_dir('perception')
        write_metadata(d, dict(tool='perception_latency', tag=tag))
        self.log = CsvLog(f'{d}/{tag}.csv', ['tag', 'seq', 'backend', 'processing_ms',
                                             'image_to_detection_ms', 'n_detections', 'wall_time'])
        self.n = 0
        self.create_subscription(DetectionArray, '/uarc/detections', self._cb, 10)

    def _cb(self, m):
        age = (self.get_clock().now() - Time.from_msg(m.header.stamp)).nanoseconds / 1e6
        self.log.row(self.get_parameter('tag').value, self.n, m.backend, f'{m.processing_ms:.3f}',
                     f'{age:.3f}', len(m.detections), f'{time.time():.3f}')
        self.n += 1
        if self.n >= self.get_parameter('samples').value:
            self.get_logger().info(f'done -> {self.log.path}')
            raise SystemExit


def main():
    rclpy.init()
    n = PercLat()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
