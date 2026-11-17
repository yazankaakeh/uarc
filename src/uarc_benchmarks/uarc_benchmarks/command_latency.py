"""High-level command response latency, platform-agnostic.

Sends GOTO goals 1.5 m away (alternating), measures wall-clock time from the
MotionGoal publish to (a) adapter acknowledgement (RobotState MOVING) and
(b) physical response (|velocity| > threshold). Then STOP/HOLD and repeat.
Drones: takes off first (TAKEOFF) if not airborne. Run WITHOUT a mission running.
ros2 run uarc_benchmarks command_latency --ros-args -p trials:=20 -p tag:=rover
CSV: results/command/<tag>.csv
"""
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy

from uarc_benchmarks.common import CsvLog, results_dir, write_metadata
from uarc_interfaces.msg import MotionGoal, RobotState, VehicleCapabilities


class CmdLatency(Node):
    def __init__(self):
        super().__init__('uarc_command_latency')
        self.declare_parameter('trials', 20)
        self.declare_parameter('tag', 'run')
        self.declare_parameter('distance', 1.5)
        self.declare_parameter('vel_threshold', 0.05)
        self.declare_parameter('altitude', 2.5)
        self.pub = self.create_publisher(MotionGoal, '/uarc/motion_goal', 10)
        self.create_subscription(RobotState, '/uarc/robot_state', self._on_state, 50)
        self.create_subscription(VehicleCapabilities, '/uarc/capabilities', self._on_caps,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        tag = self.get_parameter('tag').value
        d = results_dir('command')
        write_metadata(d, dict(tool='command_latency', tag=tag))
        self.log = CsvLog(f'{d}/{tag}.csv', ['tag', 'platform', 'trial', 'ack_ms', 'motion_ms'])
        self.caps, self.s = None, None
        self.phase, self.trial, self.t_goal, self.ack, self.mot = 'wait', 0, 0.0, None, None
        self.home = None
        self.yaw0 = 0.0
        self.gid = 1000
        self.create_timer(0.02, self._tick)

    def _on_caps(self, m):
        self.caps = m

    def _on_state(self, m):
        t = time.perf_counter()
        self.s = m
        if self.phase == 'measure':
            if self.ack is None and m.status == RobotState.STATUS_MOVING:
                self.ack = (t - self.t_goal) * 1000
            v = math.sqrt(m.velocity.x ** 2 + m.velocity.y ** 2)
            dyaw = abs(math.atan2(math.sin(m.yaw - self.yaw0), math.cos(m.yaw - self.yaw0)))
            if self.mot is None and (v > self.get_parameter('vel_threshold').value or dyaw > 0.02):
                self.mot = (t - self.t_goal) * 1000   # first translation OR rotation response

    def _send(self, cmd, x=0.0, y=0.0, z=0.0):
        self.gid += 1
        g = MotionGoal(command=cmd, goal_id=self.gid, max_speed=0.0)
        g.target.x, g.target.y, g.target.z = float(x), float(y), float(z)
        g.yaw = math.nan
        g.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(g)
        return time.perf_counter()

    def _tick(self):
        if self.caps is None or self.s is None:
            return
        now = time.perf_counter()
        alt = self.get_parameter('altitude').value
        if self.phase == 'wait':
            if self.caps.can_fly and not self.s.airborne:
                self._send(MotionGoal.CMD_TAKEOFF, z=alt)
                self.phase, self.t_phase = 'takeoff', now
            else:
                self.phase, self.t_phase = 'settle', now
            self.home = (self.s.position.x, self.s.position.y, alt if self.caps.can_fly else 0.0)
        elif self.phase == 'takeoff':
            if self.s.airborne and abs(self.s.position.z - alt) < 0.3:
                self.phase, self.t_phase = 'settle', now
            elif now - self.t_phase > 60:
                self.get_logger().error('takeoff timeout'); raise SystemExit
        elif self.phase == 'settle':
            v = math.sqrt(self.s.velocity.x ** 2 + self.s.velocity.y ** 2)
            if now - self.t_phase > 2.0 and v < 0.02:
                if self.trial >= self.get_parameter('trials').value:
                    self.get_logger().info(f'done -> {self.log.path}')
                    if self.caps.can_fly:
                        self._send(MotionGoal.CMD_LAND)
                    raise SystemExit
                sign = 1 if self.trial % 2 == 0 else -1
                hx, hy, hz = self.home
                yaw = self.s.yaw
                dist = self.get_parameter('distance').value
                self.ack = self.mot = None
                self.yaw0 = self.s.yaw
                self.t_goal = self._send(MotionGoal.CMD_GOTO, hx + sign * dist * math.cos(yaw) if sign > 0 else hx,
                                         hy + sign * dist * math.sin(yaw) if sign > 0 else hy, hz)
                self.phase, self.t_phase = 'measure', now
        elif self.phase == 'measure':
            if (self.ack is not None and self.mot is not None) or now - self.t_phase > 10:
                self.log.row(self.get_parameter('tag').value, self.caps.platform, self.trial,
                             f'{self.ack:.2f}' if self.ack else 'nan', f'{self.mot:.2f}' if self.mot else 'nan')
                self.trial += 1
                self.phase, self.t_phase = 'arrive', now
        elif self.phase == 'arrive':
            if self.s.status == RobotState.STATUS_HOLDING or now - self.t_phase > 15:
                self.phase, self.t_phase = 'settle', now


def main():
    rclpy.init()
    n = CmdLatency()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
