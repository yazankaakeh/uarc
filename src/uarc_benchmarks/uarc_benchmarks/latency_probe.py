"""ROS 2 message latency (round-trip / 2) for several payload sizes.

Terminal A:  ros2 run uarc_benchmarks latency_probe --ros-args -p role:=echo
Terminal B:  ros2 run uarc_benchmarks latency_probe --ros-args -p role:=ping -p count:=500
CSV: results/latency/ros2_latency.csv (one row per sample)
"""
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from uarc_benchmarks.common import CsvLog, results_dir, write_metadata

QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)


class Probe(Node):
    def __init__(self):
        super().__init__('uarc_latency_probe')
        self.declare_parameter('role', 'ping')
        self.declare_parameter('sizes', [64, 1024, 65536, 921600])  # 921600 = 640x480 RGB
        self.declare_parameter('count', 300)
        self.declare_parameter('rate_hz', 50.0)
        self.declare_parameter('tag', 'default')
        self.role = self.get_parameter('role').value
        if self.role == 'echo':
            self.pub = self.create_publisher(Image, '/uarc/bench/pong', QOS)
            self.create_subscription(Image, '/uarc/bench/ping', lambda m: self.pub.publish(m), QOS)
            self.get_logger().info('echo ready')
            return
        self.pub = self.create_publisher(Image, '/uarc/bench/ping', QOS)
        self.create_subscription(Image, '/uarc/bench/pong', self._on_pong, QOS)
        d = results_dir('latency')
        write_metadata(d, dict(tool='latency_probe', tag=self.get_parameter('tag').value))
        self.log = CsvLog(f'{d}/ros2_latency.csv',
                          ['tag', 'payload_bytes', 'seq', 'rtt_ms', 'one_way_est_ms'])
        self.sizes = list(self.get_parameter('sizes').value)
        self.count = self.get_parameter('count').value
        self.sent = {}
        self.size_i, self.seq, self.recv = 0, 0, 0
        self.create_timer(1.0 / self.get_parameter('rate_hz').value, self._tick)
        self.warmup = 20

    def _tick(self):
        if self.size_i >= len(self.sizes):
            return
        if self.seq >= self.count + self.warmup:
            if self.recv >= self.seq - 2 or self.seq >= self.count + self.warmup + 50:
                self.get_logger().info(f'size {self.sizes[self.size_i]} done ({self.recv} replies)')
                self.size_i += 1
                self.seq = self.recv = 0
                self.sent.clear()
                if self.size_i >= len(self.sizes):
                    self.get_logger().info(f'finished -> {self.log.path}')
                    raise SystemExit
            return
        n = self.sizes[self.size_i]
        m = Image()
        m.header.frame_id = str(self.seq)
        m.height, m.width, m.encoding, m.step = 1, n, 'mono8', n
        m.data = bytes(n)
        self.sent[self.seq] = time.perf_counter()
        self.seq += 1
        self.pub.publish(m)

    def _on_pong(self, m):
        t = time.perf_counter()
        s = int(m.header.frame_id)
        t0 = self.sent.pop(s, None)
        if t0 is None:
            return
        self.recv += 1
        if s >= self.warmup:
            rtt = (t - t0) * 1000.0
            self.log.row(self.get_parameter('tag').value, len(m.data), s, f'{rtt:.4f}', f'{rtt / 2:.4f}')


def main():
    rclpy.init()
    n = Probe()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
