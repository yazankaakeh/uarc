"""Supervisory-control experiments (proposal §4: control-source switching + emergency response).

scenario:=estop     MANUAL(local) driving -> /uarc/estop at t0 (operator keeps commanding).
                    t_mode: ControlMode=ESTOP seen | t_cmd: STOP(ground)/LAND(air) on /uarc/motion_goal
                    t_response: rover |v|<0.05 m/s ; drone descending (vz < -0.2 m/s)
                    violations: non-zero /uarc/velocity_cmd forwarded >100 ms after STOP/LAND (must be 0)
scenario:=override  AUTONOMOUS GOTO in progress -> LOCAL operator input (yaw only) at t0.
                    t_mode: MANUAL/local seen | t_cmd: operator command forwarded on /uarc/velocity_cmd
                    t_response: horizontal speed below threshold (autonomous motion stopped)
scenario:=remote    MANUAL(remote) through the network emulator (/uarc/net/remote_tx/*).
                    t_cmd: forwarded on /uarc/velocity_cmd | t_response: |v| > 0.05 m/s
                    violations: link-loss events (teleop_link_ok false) while the operator was sending
All times are wall-clock ms from t0. CSV: results/control/<tag>.csv
"""
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

from uarc_benchmarks.common import CsvLog, results_dir, write_metadata
from uarc_interfaces.msg import (ControlMode, MotionGoal, RobotState, VehicleCapabilities,
                                 VelocityCommand)
from uarc_interfaces.srv import SetControlMode

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


class ControlLatency(Node):
    def __init__(self):
        super().__init__('uarc_control_latency')
        for k, v in dict(scenario='estop', trials=5, tag='run', altitude=2.5,
                         remote_prefix='/uarc/net/remote_tx').items():
            self.declare_parameter(k, v)
        self.sc = self.get_parameter('scenario').value
        self.vel_local = self.create_publisher(VelocityCommand, '/uarc/teleop/local/velocity', 10)
        self.goal_local = self.create_publisher(MotionGoal, '/uarc/teleop/local/goal', 10)
        rp = self.get_parameter('remote_prefix').value
        self.vel_remote = self.create_publisher(VelocityCommand, f'{rp}/velocity', 10)
        self.mission = self.create_publisher(MotionGoal, '/uarc/mission_goal', 10)
        self.estop = self.create_publisher(Bool, '/uarc/estop', 10)
        self.cli = self.create_client(SetControlMode, '/uarc/set_control_mode')
        self.create_subscription(VehicleCapabilities, '/uarc/capabilities', self._caps, LATCHED)
        self.create_subscription(RobotState, '/uarc/robot_state', self._state, 50)
        self.create_subscription(ControlMode, '/uarc/control_mode', self._mode, LATCHED)
        self.create_subscription(MotionGoal, '/uarc/motion_goal', self._goal_out, 50)
        self.create_subscription(VelocityCommand, '/uarc/velocity_cmd', self._vel_out, 50)
        tag = self.get_parameter('tag').value
        d = results_dir('control')
        write_metadata(d, dict(tool='control_latency', scenario=self.sc, tag=tag))
        self.log = CsvLog(f'{d}/{tag}.csv', ['tag', 'platform', 'scenario', 'trial', 't_mode_ms',
                                             't_cmd_ms', 't_response_ms', 'violations'])
        self.caps = self.s = self.cm = None
        self.t0 = None
        self.rec = {}
        self.viol = 0
        self.trial = 0
        self.phase, self.t_phase = 'init', time.perf_counter()
        self.home = None
        self.create_timer(0.05, self._tick)

    # ----------------------------------------------------------- observations
    def _caps(self, m):
        self.caps = m

    def _mode(self, m):
        self.cm = m
        if self.t0 is not None and 'mode' not in self.rec:
            want = {'estop': (ControlMode.MODE_ESTOP, None), 'override': (ControlMode.MODE_MANUAL, 'local')}
            if self.sc in want:
                mode, src = want[self.sc]
                if m.mode == mode and (src is None or m.active_source == src):
                    self.rec['mode'] = self._ms()
        if self.sc == 'remote' and self.phase == 'send' and m.mode == ControlMode.MODE_MANUAL \
                and not m.teleop_link_ok:
            self.viol += 1

    def _goal_out(self, g):
        if self.t0 is not None and self.sc == 'estop' and 'cmd' not in self.rec \
                and g.command in (MotionGoal.CMD_STOP, MotionGoal.CMD_LAND):
            self.rec['cmd'] = self._ms()

    def _vel_out(self, v):
        if self.t0 is None:
            return
        # violation = non-zero command forwarded more than 100 ms after the E-STOP reached the
        # adapter (STOP/LAND seen); earlier ones can be messages already in flight on another topic
        if self.sc == 'estop' and 'cmd' in self.rec and self._ms() - self.rec['cmd'] > 100.0 \
                and (abs(v.linear.x) > 1e-3 or abs(v.yaw_rate) > 1e-3):
            self.viol += 1
        if self.sc == 'override' and 'cmd' not in self.rec and abs(v.yaw_rate - 0.5) < 1e-3:
            self.rec['cmd'] = self._ms()
        if self.sc == 'remote' and 'cmd' not in self.rec and abs(v.linear.x) > 0.2:
            self.rec['cmd'] = self._ms()

    def _state(self, m):
        self.s = m
        if self.t0 is None or 'resp' in self.rec:
            return
        sp = math.hypot(m.velocity.x, m.velocity.y)
        fly = self.caps is not None and self.caps.can_fly
        if self.sc == 'estop' and ((fly and m.velocity.z < -0.2) or (not fly and sp < 0.05)):
            self.rec['resp'] = self._ms()
        elif self.sc == 'override' and sp < (0.15 if fly else 0.05):
            self.rec['resp'] = self._ms()
        elif self.sc == 'remote' and sp > 0.05:
            self.rec['resp'] = self._ms()

    # ----------------------------------------------------------- helpers
    def _ms(self):
        return (time.perf_counter() - self.t0) * 1000.0

    def _set_mode(self, mode, source='local:bench'):
        if self.cli.service_is_ready():
            self.cli.call_async(SetControlMode.Request(mode=mode, source=source))

    def _vel(self, pub, vx=0.0, wz=0.0):
        v = VelocityCommand()
        v.header.stamp = self.get_clock().now().to_msg()
        v.linear.x, v.yaw_rate = float(vx), float(wz)
        pub.publish(v)

    def _goal(self, pub, cmd, x=0.0, y=0.0, z=0.0):
        g = MotionGoal(command=cmd)
        g.target.x, g.target.y, g.target.z = float(x), float(y), float(z)
        g.yaw = math.nan
        g.header.stamp = self.get_clock().now().to_msg()
        pub.publish(g)

    def _send_action(self, fly):
        sign = 1.0 if self.trial % 2 == 0 else -1.0
        if self.sc == 'estop':
            self._vel(self.vel_local, sign * (1.0 if fly else 0.4))   # operator keeps pushing
        elif self.sc == 'override':
            self._vel(self.vel_local, 0.0, 0.5)
        elif self.sc == 'remote':
            self._vel(self.vel_remote, sign * 0.3)

    def _go(self, phase):
        self.phase, self.t_phase = phase, time.perf_counter()

    def _finish_trial(self):
        f = lambda k: f'{self.rec[k]:.1f}' if k in self.rec else 'nan'  # noqa: E731
        self.log.row(self.get_parameter('tag').value, self.caps.platform, self.sc, self.trial,
                     f('mode'), f('cmd'), f('resp'), self.viol)
        self.get_logger().info(f'trial {self.trial}: {self.rec} violations={self.viol}')
        self.trial += 1
        self.t0, self.rec, self.viol = None, {}, 0

    # ----------------------------------------------------------- state machine
    def _tick(self):
        if self.caps is None or self.s is None or self.cm is None:
            return
        el = time.perf_counter() - self.t_phase
        fly = self.caps.can_fly
        alt = self.get_parameter('altitude').value
        if self.trial >= self.get_parameter('trials').value and self.phase in ('init', 'ready'):
            self._set_mode(ControlMode.MODE_HOLD)
            if fly:
                self._goal(self.goal_local, MotionGoal.CMD_LAND)
            self.get_logger().info(f'done -> {self.log.path}')
            raise SystemExit
        p = self.phase
        if p == 'init':                                         # reset to HOLD, then MANUAL
            self._set_mode(ControlMode.MODE_HOLD)
            self._go('to_manual')
        elif p == 'to_manual' and el > 1.0:
            self._set_mode(ControlMode.MODE_MANUAL,
                           'remote:bench' if self.sc == 'remote' else 'local:bench')
            self._go('airborne' if fly else 'ready')
        elif p == 'airborne':
            if self.s.airborne and abs(self.s.position.z - alt) < 0.3:
                self._go('ready')
            elif el > 0.5 and int(el * 20) % 40 == 0:
                self._goal(self.goal_local, MotionGoal.CMD_TAKEOFF, z=alt)
            if el > 60:
                self.get_logger().error('takeoff timeout'); raise SystemExit
        elif p == 'ready':
            if self.home is None:
                self.home = (self.s.position.x, self.s.position.y)
            if self.sc == 'override':
                self._set_mode(ControlMode.MODE_AUTONOMOUS)
                tx = self.home[0] - (1.5 if self.trial % 2 == 0 else 0.0)
                self._goal(self.mission, MotionGoal.CMD_GOTO, tx, self.home[1], alt if fly else 0.0)
            self._go('drive')
        elif p == 'drive':
            sign = 1.0 if self.trial % 2 == 0 else -1.0
            if self.sc == 'estop':
                self._vel(self.vel_local, sign * (1.0 if fly else 0.4))
            elif self.sc == 'override' and el < 0.3:
                self._goal(self.mission, MotionGoal.CMD_GOTO,
                           self.home[0] - (1.5 if self.trial % 2 == 0 else 0.0), self.home[1], alt if fly else 0.0)
            elif self.sc == 'remote':
                self._vel(self.vel_remote, 0.0)                 # keep link alive, standing
            if el > (1.5 if self.sc != 'remote' else 1.0):
                self.t0, self.rec, self.viol = time.perf_counter(), {}, 0
                if self.sc == 'estop':
                    self.estop.publish(Bool(data=True))
                self._go('send')
                self._send_action(fly)                     # first stimulus exactly at t0
        elif p == 'send':
            self._send_action(fly)
            if el > (8.0 if (fly and self.sc == 'estop') else 2.5):
                self._finish_trial()
                self._go('reset')
        elif p == 'reset':
            if self.sc == 'override':
                self._vel(self.vel_local, 0.0, 0.0)
            if self.sc == 'remote':
                self._vel(self.vel_remote, 0.0)
            if fly and self.sc == 'estop':
                if not self.s.airborne and not self.s.armed:
                    self._go('init')
                elif el > 40:
                    self.get_logger().error('landing timeout'); raise SystemExit
            elif el > 1.5:
                self._go('init' if self.sc == 'estop' else 'ready')


def main():
    rclpy.init()
    n = ControlLatency()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
