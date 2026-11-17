"""Gamepad teleop (sensor_msgs/Joy from `ros2 run joy joy_node`), wired USB or Bluetooth.

Dead-man switch: velocity is sent only while `deadman_button` is held, otherwise zero.
Default mapping (Xbox-style; change with parameters):
  left stick  : forward/back (axis 1), yaw (axis 0)
  right stick : up/down (axis 4), strafe (axis 3)       [drone]
  A=MANUAL  B=HOLD  X=AUTONOMOUS  Y=E-STOP  START=TAKEOFF  BACK=LAND   LB=dead-man
"""
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy

from uarc_interfaces.msg import ControlMode, MotionGoal, VelocityCommand
from uarc_interfaces.srv import SetControlMode


class JoyTeleop(Node):
    def __init__(self):
        super().__init__('uarc_joy_teleop')
        for k, v in dict(axis_x=1, axis_yaw=0, axis_z=4, axis_y=3, scale_linear=0.8, scale_z=0.5,
                         scale_yaw=1.0, deadman_button=4, btn_manual=0, btn_hold=1, btn_auto=2,
                         btn_estop=3, btn_takeoff=7, btn_land=6, takeoff_altitude=2.5,
                         channel='local').items():
            self.declare_parameter(k, v)
        ch = self.p('channel')
        self.vpub = self.create_publisher(VelocityCommand, f'/uarc/teleop/{ch}/velocity', 10)
        self.gpub = self.create_publisher(MotionGoal, f'/uarc/teleop/{ch}/goal', 10)
        self.cli = self.create_client(SetControlMode, '/uarc/set_control_mode')
        self.create_subscription(Joy, '/joy', self._on_joy, 10)
        self.prev = []

    def p(self, k):
        return self.get_parameter(k).value

    def _pressed(self, buttons, idx):
        return idx < len(buttons) and buttons[idx] and not (idx < len(self.prev) and self.prev[idx])

    def _on_joy(self, j: Joy):
        ax = lambda i: j.axes[i] if i < len(j.axes) else 0.0  # noqa: E731
        held = self.p('deadman_button') < len(j.buttons) and j.buttons[self.p('deadman_button')]
        v = VelocityCommand()
        v.header.stamp = self.get_clock().now().to_msg()
        if held:
            v.linear.x = self.p('scale_linear') * ax(self.p('axis_x'))
            v.linear.y = self.p('scale_linear') * ax(self.p('axis_y'))
            v.linear.z = self.p('scale_z') * ax(self.p('axis_z'))
            v.yaw_rate = self.p('scale_yaw') * ax(self.p('axis_yaw'))
        self.vpub.publish(v)   # heartbeat at the joy_node rate (set autorepeat_rate, e.g. 20 Hz)
        modes = {'btn_manual': ControlMode.MODE_MANUAL, 'btn_hold': ControlMode.MODE_HOLD,
                 'btn_auto': ControlMode.MODE_AUTONOMOUS, 'btn_estop': ControlMode.MODE_ESTOP}
        for key, mode in modes.items():
            if self._pressed(j.buttons, self.p(key)) and self.cli.service_is_ready():
                self.cli.call_async(SetControlMode.Request(mode=mode, source=f"{self.p('channel')}:gamepad"))
        for key, cmd in (('btn_takeoff', MotionGoal.CMD_TAKEOFF), ('btn_land', MotionGoal.CMD_LAND)):
            if self._pressed(j.buttons, self.p(key)):
                g = MotionGoal(command=cmd)
                g.target.z = float(self.p('takeoff_altitude'))
                g.yaw = math.nan
                self.gpub.publish(g)
        self.prev = list(j.buttons)


def main():
    rclpy.init()
    n = JoyTeleop()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
