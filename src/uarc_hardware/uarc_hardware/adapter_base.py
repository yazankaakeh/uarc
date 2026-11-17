"""ROS 2 base class for every UARC vehicle adapter (Hardware Abstraction Layer).

Common contract (identical for rover and drone):
  sub  /uarc/motion_goal   uarc_interfaces/MotionGoal   (from the core)
  pub  /uarc/robot_state   uarc_interfaces/RobotState   (to the core)
  pub  /uarc/capabilities  uarc_interfaces/VehicleCapabilities (transient local)
Subclasses implement only the vehicle-specific translation.
"""
import math
import time

from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

from uarc_interfaces.msg import MotionGoal, RobotState, VehicleCapabilities, VelocityCommand
from uarc_hardware.capabilities import Capabilities, validate_goal


class VehicleAdapterBase(Node):

    def __init__(self, node_name: str, caps: Capabilities, control_rate_hz: float = 20.0):
        super().__init__(node_name)
        self.caps = caps
        self.state = RobotState()
        self.state.platform = caps.platform
        self.state.status = RobotState.STATUS_UNKNOWN
        self.state.min_obstacle_distance = math.inf
        self.active_goal = None          # (command, target(x,y,z), speed, goal_id)
        self.last_goal_rx = None         # monotonic time of last goal (for latency tools)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.caps_pub = self.create_publisher(VehicleCapabilities, '/uarc/capabilities', latched)
        self.state_pub = self.create_publisher(RobotState, '/uarc/robot_state', 10)
        self.create_subscription(MotionGoal, '/uarc/motion_goal', self._on_goal, 10)
        # >>> control-layer extension (not in proposal)
        self.create_subscription(VelocityCommand, '/uarc/velocity_cmd', self._on_velocity, 10)
        self.vel_cmd = None        # (vx, vy, vz, yaw_rate) body frame, clamped to capabilities
        self.vel_rx = 0.0          # monotonic time of last velocity command
        self.vel_timeout = 0.5     # defence in depth: stale manual command -> zero
        # <<< control-layer extension
        self._publish_caps()
        self.create_timer(1.0 / control_rate_hz, self._tick)
        self.create_timer(0.1, self._publish_state)

    # ---- vehicle specific hooks -------------------------------------------------
    def apply_goal(self, command: int, target, speed: float, goal_id: int) -> None:
        raise NotImplementedError

    def control_step(self) -> None:
        raise NotImplementedError

    # ---- common behaviour --------------------------------------------------------
    def _publish_caps(self):
        m = VehicleCapabilities()
        for k, v in self.caps.as_dict().items():
            setattr(m, k, v)
        self.caps_pub.publish(m)

    def _on_goal(self, msg: MotionGoal):
        self.last_goal_rx = time.monotonic()
        chk = validate_goal(msg.command, (msg.target.x, msg.target.y, msg.target.z),
                            msg.max_speed, self.caps, airborne=self.state.airborne)
        if not chk.accepted:
            self.get_logger().warn(f'goal {msg.goal_id} rejected: {chk.reason}')
            self.state.detail = f'rejected goal {msg.goal_id}: {chk.reason}'
            return
        self.get_logger().info(f'goal {msg.goal_id} cmd={msg.command} target={chk.target} '
                               f'speed={chk.speed:.2f} ({chk.reason})')
        self.apply_goal(msg.command, chk.target, chk.speed, msg.goal_id)

    # >>> control-layer extension (not in proposal)
    def _on_velocity(self, m: VelocityCommand):
        c = self.caps
        lim = lambda v, mx: max(-mx, min(mx, float(v)))  # noqa: E731
        vx, vy = lim(m.linear.x, c.max_linear_speed), lim(m.linear.y, c.max_linear_speed)
        if not c.holonomic:
            vy = 0.0                                  # ground diff-drive cannot strafe
        vz = lim(m.linear.z, c.max_vertical_speed) if c.can_fly else 0.0
        self.vel_cmd = (vx, vy, vz, lim(m.yaw_rate, c.max_yaw_rate))
        self.vel_rx = time.monotonic()
        self.apply_velocity(*self.vel_cmd)

    def velocity_active(self) -> bool:
        return self.vel_cmd is not None and (time.monotonic() - self.vel_rx) < self.vel_timeout \
            and any(abs(v) > 1e-3 for v in self.vel_cmd)

    def apply_velocity(self, vx, vy, vz, yaw_rate) -> None:
        """Optional hook (manual mode). Default: ignore."""
    # <<< control-layer extension
    def _tick(self):
        prev = self.state.status
        try:
            self.control_step()
            if self.state.status != prev:      # publish status changes immediately (latency tools)
                self._publish_state()
        except Exception as e:  # never let a control exception kill the node silently
            self.get_logger().error(f'control_step failed: {e!r}')
            self.state.status = RobotState.STATUS_FAULT
            self.state.detail = repr(e)

    def _publish_state(self):
        self.state.header.stamp = self.get_clock().now().to_msg()
        self.state_pub.publish(self.state)
