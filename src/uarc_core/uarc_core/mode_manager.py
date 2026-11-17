"""UARC control-mode manager (shared by rover and drone).

Inputs (priority: ESTOP > local operator > remote operator > autonomous)
  /uarc/mission_goal                MotionGoal       from mission_manager (AI / autonomy)
  /uarc/teleop/local/velocity|goal  local operator (on-board / wired gamepad / local keyboard)
  /uarc/teleop/remote/velocity|goal remote operator (over the network, e.g. WiFi / emulated link)
  (legacy /uarc/teleop/velocity|goal are treated as local)
  /uarc/set_control_mode    SetControlMode   service (MANUAL / AUTONOMOUS / HOLD / ESTOP)
  /uarc/estop               std_msgs/Bool    hardware/remote e-stop button (true -> ESTOP)
Outputs (to the vehicle adapter)
  /uarc/motion_goal         MotionGoal
  /uarc/velocity_cmd        VelocityCommand
  /uarc/control_mode        ControlMode (transient local)
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

from uarc_core.mode_logic import ESTOP, HOLD, LOCAL, NAMES, REMOTE, ModeArbiter
from uarc_interfaces.msg import ControlMode, MotionGoal, VehicleCapabilities, VelocityCommand
from uarc_interfaces.srv import SetControlMode

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


class ModeManager(Node):
    def __init__(self):
        super().__init__('uarc_mode_manager')
        self.declare_parameter('initial_mode', 'HOLD')        # HOLD | MANUAL | AUTONOMOUS
        self.declare_parameter('teleop_timeout_s', 0.5)
        self.declare_parameter('local_override', True)     # local input overrides AUTONOMOUS
        self.declare_parameter('remote_override', False)   # remote input overrides AUTONOMOUS
        self.arb = None
        self.gid = 900000
        self.goal_pub = self.create_publisher(MotionGoal, '/uarc/motion_goal', 10)
        self.vel_pub = self.create_publisher(VelocityCommand, '/uarc/velocity_cmd', 10)
        self.mode_pub = self.create_publisher(ControlMode, '/uarc/control_mode', LATCHED)
        self.create_subscription(VehicleCapabilities, '/uarc/capabilities', self._on_caps, LATCHED)
        self.create_subscription(MotionGoal, '/uarc/mission_goal', self._on_mission, 10)
        for ch, prefix in ((LOCAL, '/uarc/teleop/local'), (REMOTE, '/uarc/teleop/remote'),
                           (LOCAL, '/uarc/teleop')):
            self.create_subscription(VelocityCommand, f'{prefix}/velocity',
                                     lambda m, c=ch: self._on_tvel(c, m), 10)
            self.create_subscription(MotionGoal, f'{prefix}/goal',
                                     lambda m, c=ch: self._on_tgoal(c, m), 10)
        self.create_subscription(Bool, '/uarc/estop', self._on_estop, 10)
        self.create_service(SetControlMode, '/uarc/set_control_mode', self._srv)
        self.create_timer(0.05, self._tick)
        self.create_timer(1.0, self._publish_mode)
        self.get_logger().info('mode manager up; waiting for /uarc/capabilities')

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_caps(self, m):
        if self.arb is None:
            gp = self.get_parameter
            self.arb = ModeArbiter(m.can_fly, gp('teleop_timeout_s').value,
                                   local_override=gp('local_override').value,
                                   remote_override=gp('remote_override').value)
            name = str(self.get_parameter('initial_mode').value).upper()
            mode = {v: k for k, v in NAMES.items()}.get(name, HOLD)
            self._apply(*self.arb.request(mode, 'launch', self._now()))

    # ---------------------------------------------------------------- inputs
    def _on_mission(self, g):
        if self.arb and self.arb.mission_goal(g) is not None:
            self.goal_pub.publish(g)

    def _on_tvel(self, ch, v):
        if self.arb:
            before = (self.arb.s.mode, self.arb.s.active)
            out = self.arb.teleop_velocity(ch, (v.linear.x, v.linear.y, v.linear.z, v.yaw_rate), self._now())
            self._emit(out, header=v.header)
            if (self.arb.s.mode, self.arb.s.active) != before:
                self.get_logger().info(f'control source -> {self.arb.s.active}: {self.arb.s.reason}')
                self._publish_mode()

    def _on_tgoal(self, ch, g):
        if self.arb:
            before = (self.arb.s.mode, self.arb.s.active)
            self._emit(self.arb.teleop_goal(ch, g, self._now()))
            if (self.arb.s.mode, self.arb.s.active) != before:
                self._publish_mode()

    def _on_estop(self, b):
        if self.arb and b.data and self.arb.s.mode != ESTOP:
            self._apply(*self.arb.request(ESTOP, 'estop_topic', self._now()))

    def _srv(self, req, resp):
        if self.arb is None:
            resp.accepted, resp.message = False, 'no vehicle capabilities yet'
            return resp
        ok, msg, out = self.arb.request(req.mode, req.source or 'service', self._now())
        self._apply(ok, msg, out)
        resp.accepted, resp.message = ok, msg
        return resp

    # ---------------------------------------------------------------- outputs
    def _apply(self, ok, msg, out):
        self.get_logger().info(f'mode request: {ok} {msg}' + (f' ({self.arb.s.source})' if ok else ''))
        self._emit(out)
        self._publish_mode()

    def _emit(self, out, header=None):
        for kind, val in out:
            if kind == 'fwd_goal':
                self.goal_pub.publish(val)
            elif kind == 'vel':
                v = VelocityCommand()
                if header is not None and any(val):
                    v.header = header                 # keep operator stamp (latency measurement)
                else:
                    v.header.stamp = self.get_clock().now().to_msg()
                v.linear.x, v.linear.y, v.linear.z, v.yaw_rate = [float(x) for x in val]
                self.vel_pub.publish(v)
            else:
                self.gid += 1
                g = MotionGoal(command=int(val), goal_id=self.gid)
                g.header.stamp = self.get_clock().now().to_msg()
                g.yaw = math.nan
                self.goal_pub.publish(g)

    def _tick(self):
        if self.arb:
            out = self.arb.tick(self._now())
            if out:
                self._emit(out)
                self._publish_mode()

    def _publish_mode(self):
        if self.arb is None:
            return
        m = ControlMode(mode=self.arb.s.mode, source=self.arb.s.source, active_source=self.arb.s.active,
                        teleop_link_ok=self.arb.s.link_ok, reason=self.arb.s.reason)
        m.header.stamp = self.get_clock().now().to_msg()
        self.mode_pub.publish(m)


def main():
    rclpy.init()
    n = ModeManager()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
