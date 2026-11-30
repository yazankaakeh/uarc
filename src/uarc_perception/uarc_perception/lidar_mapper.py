"""The robot's own map: occupancy grid built from the 2D lidar while it drives (shared perception).

Each scan is ray-cast from the robot's estimated pose (/uarc/robot_state, whatever localization is
running): cells a beam passes through become more likely FREE, the cell it ends in more likely
OCCUPIED (log-odds update, clamped). Cells never seen stay UNKNOWN. Published as
nav_msgs/OccupancyGrid on /uarc/map (frame 'map', -1 unknown, 0..100 occupancy).
With localization:=ground_truth this shows what the lidar has revealed; with wheel odometry the
map smears as the pose drifts; slam_toolbox publishes its own /map.
"""
import math

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from uarc_interfaces.msg import RobotState

L_FREE, L_OCC, L_MIN, L_MAX = -0.4, 0.85, -2.0, 3.5


class LidarMapper(Node):
    def __init__(self):
        super().__init__('uarc_lidar_mapper')
        dp = self.declare_parameter
        dp('resolution', 0.05)
        dp('origin_x', -2.5)
        dp('origin_y', -4.0)
        dp('size_x_m', 12.0)
        dp('size_y_m', 12.0)
        dp('lidar_offset', 0.10)
        dp('max_update_hz', 5.0)
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self.res, self.ox, self.oy = g('resolution'), g('origin_x'), g('origin_y')
        self.W, self.H = int(g('size_x_m') / self.res), int(g('size_y_m') / self.res)
        self.L = np.zeros((self.H, self.W), np.float32)
        self.seen = np.zeros((self.H, self.W), bool)
        self.state, self.last = None, 0.0
        self.pub = self.create_publisher(OccupancyGrid, '/uarc/map', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(RobotState, '/uarc/robot_state', lambda m: setattr(self, 'state', m), 10)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(String, '/uarc/map/reset', lambda m: self._reset(), 10)
        self.create_timer(1.0, self._publish)

    def _reset(self):
        self.L[:] = 0
        self.seen[:] = False

    def _on_scan(self, s):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.state is None or now - self.last < 1.0 / self.get_parameter('max_update_hz').value:
            return
        self.last = now
        st = self.state
        yaw = st.yaw
        lx = st.position.x + self.get_parameter('lidar_offset').value * math.cos(yaw)
        ly = st.position.y + self.get_parameter('lidar_offset').value * math.sin(yaw)
        r = np.asarray(s.ranges, np.float32)
        ang = yaw + s.angle_min + np.arange(len(r), dtype=np.float32) * s.angle_increment
        hit = np.isfinite(r) & (r > s.range_min) & (r < s.range_max * 0.98)
        r = np.where(np.isfinite(r), np.clip(r, 0, s.range_max), s.range_max)
        # free space: samples along every beam up to just before the return
        n = int(s.range_max / self.res) + 1
        t = (np.arange(n, dtype=np.float32) * self.res)[None, :]
        keep = t < (r[:, None] - self.res)
        fx = (lx + np.cos(ang)[:, None] * t)[keep]
        fy = (ly + np.sin(ang)[:, None] * t)[keep]
        self._update(fx, fy, L_FREE)
        # occupied: beam end points that are real returns
        self._update(lx + np.cos(ang[hit]) * r[hit], ly + np.sin(ang[hit]) * r[hit], L_OCC)

    def _update(self, x, y, delta):
        i = ((x - self.ox) / self.res).astype(np.int32)
        j = ((y - self.oy) / self.res).astype(np.int32)
        ok = (i >= 0) & (i < self.W) & (j >= 0) & (j < self.H)
        i, j = i[ok], j[ok]
        idx = np.unique(j * self.W + i)                 # one update per cell per scan
        jj, ii = idx // self.W, idx % self.W
        self.L[jj, ii] = np.clip(self.L[jj, ii] + delta, L_MIN, L_MAX)
        self.seen[jj, ii] = True

    def _publish(self):
        m = OccupancyGrid()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'map'
        m.info.resolution = float(self.res)
        m.info.width, m.info.height = self.W, self.H
        m.info.origin.position.x, m.info.origin.position.y = float(self.ox), float(self.oy)
        m.info.origin.orientation.w = 1.0
        p = (100.0 / (1.0 + np.exp(-self.L))).astype(np.int8)
        p[~self.seen] = -1
        m.data = p.ravel().tolist()
        self.pub.publish(m)


def main():
    rclpy.init()
    n = LidarMapper()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
