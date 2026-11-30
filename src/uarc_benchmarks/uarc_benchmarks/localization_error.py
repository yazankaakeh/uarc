"""Localization error vs Gazebo ground truth (SIMULATION, rover).

Logs, at `rate_hz`, the position/heading error of each estimate against /ground_truth/odom:
  wheel  /odom       (DiffDrive wheel odometry, drifts)
  slam   /slam/odom  (slam_toolbox map pose, only when localization:=slam)
All three share the same origin (the rover spawns at the world origin with yaw 0).
Stops when /uarc/mission_status reports DONE/ABORTED for a mission it saw running (or after
`max_s`). CSV: results/localization/<tag>.csv

ros2 run uarc_benchmarks localization_error --ros-args -p tag:=slam_<ts>
"""
import json
import math
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from uarc_benchmarks.common import CsvLog, results_dir, write_metadata


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class LocalizationError(Node):
    def __init__(self):
        super().__init__('uarc_localization_error')
        self.declare_parameter('tag', 'run')
        self.declare_parameter('rate_hz', 5.0)
        self.declare_parameter('max_s', 300.0)
        self.declare_parameter('stop_on_mission', True)   # False: log until killed / max_s
        d = results_dir('localization')
        write_metadata(d, dict(tool='localization_error'))
        self.log = CsvLog(f'{d}/{self.get_parameter("tag").value}.csv',
                          ['t', 'source', 'gt_x', 'gt_y', 'est_x', 'est_y', 'pos_err_m', 'yaw_err_deg', 'dist_travelled_m'])
        self.last = {}
        self.dist, self.prev_gt = 0.0, None
        self.running_t_start, self.done = None, False
        for src, topic in (('gt', '/ground_truth/odom'), ('wheel', '/odom'), ('slam', '/slam/odom')):
            self.create_subscription(Odometry, topic, lambda m, s=src: self.last.__setitem__(s, m), 20)
        # drone: the adapter's own estimate (PX4 EKF2 local position) as source 'state'
        self.declare_parameter('state_source', False)
        if self.get_parameter('state_source').value:
            from uarc_interfaces.msg import RobotState
            self.create_subscription(RobotState, '/uarc/robot_state', self._on_state, 20)
        self.create_subscription(String, '/uarc/mission_status', self._on_mission,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(1.0 / self.get_parameter('rate_hz').value, self._tick)
        self.t0 = time.time()

    def _on_state(self, s):
        o = Odometry()
        o.pose.pose.position.x, o.pose.pose.position.y = s.position.x, s.position.y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(s.yaw / 2), math.cos(s.yaw / 2)
        self.last['state'] = o

    def _on_mission(self, m):
        r = json.loads(m.data)
        if r['state'] not in ('DONE', 'ABORTED'):
            if r['state'] != 'IDLE' and r.get('t_start') is not None:
                self.running_t_start = r['t_start']
        elif self.running_t_start is not None and r.get('t_start') == self.running_t_start:
            self.done = True

    def _tick(self):
        gt = self.last.get('gt')
        if gt is None:
            return
        g = gt.pose.pose
        if self.prev_gt is not None:
            self.dist += math.hypot(g.position.x - self.prev_gt[0], g.position.y - self.prev_gt[1])
        self.prev_gt = (g.position.x, g.position.y)
        for src in ('wheel', 'slam', 'state'):
            m = self.last.get(src)
            if m is None:
                continue
            e = m.pose.pose
            err = math.hypot(e.position.x - g.position.x, e.position.y - g.position.y)
            dy = math.degrees(math.atan2(math.sin(yaw_of(e.orientation) - yaw_of(g.orientation)),
                                         math.cos(yaw_of(e.orientation) - yaw_of(g.orientation))))
            self.log.row(f'{time.time() - self.t0:.2f}', src, f'{g.position.x:.3f}', f'{g.position.y:.3f}',
                         f'{e.position.x:.3f}', f'{e.position.y:.3f}', f'{err:.4f}', f'{abs(dy):.3f}', f'{self.dist:.3f}')
        if (self.done and self.get_parameter('stop_on_mission').value) or \
                time.time() - self.t0 > self.get_parameter('max_s').value:
            raise SystemExit


def main():
    rclpy.init()
    n = LocalizationError()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
