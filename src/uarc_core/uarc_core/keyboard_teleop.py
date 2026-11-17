"""Keyboard teleop for any UARC platform (run in a terminal; works locally or over WiFi).

Publishes a 10 Hz heartbeat on /uarc/teleop/<channel>/velocity (body frame) so the mode manager's
link watchdog can detect a lost wireless connection.

  w / s : forward / backward (+/- 0.1 m/s)     a / d : yaw left / right (+/- 0.2 rad/s)
  arrows: up/down = drive 0.4 m/s fwd/back, left/right = turn 0.8 rad/s (tap again to stop turning)
  (Arabic keyboard layout accepted; keys are taps, not hold; space = stop)
  j / l : strafe left / right (drone only)    i / k : up / down (drone only)
  space : zero velocity                       t / g : TAKEOFF / LAND (drone)
  m : MANUAL   o : AUTONOMOUS   h : HOLD   x : E-STOP   Ctrl-C : quit
"""
import math
import select
import sys
import termios
import tty

import rclpy
from rclpy.node import Node

from uarc_interfaces.msg import ControlMode, MotionGoal, VelocityCommand
from uarc_interfaces.srv import SetControlMode

HELP = __doc__.split('\n\n', 1)[1]


class KeyboardTeleop(Node):
    def __init__(self):
        super().__init__('uarc_keyboard_teleop')
        self.declare_parameter('channel', 'local')       # local | remote
        self.declare_parameter('topic_prefix', '')       # override, e.g. /uarc/net/remote_tx (emulated link)
        self.declare_parameter('takeoff_altitude', 2.5)
        self.declare_parameter('max_linear', 1.0)
        self.declare_parameter('max_yaw_rate', 1.0)
        self.vel = [0.0, 0.0, 0.0, 0.0]
        ch = self.get_parameter('channel').value
        prefix = self.get_parameter('topic_prefix').value or f'/uarc/teleop/{ch}'
        self.source = f'{ch}:keyboard'
        self.vpub = self.create_publisher(VelocityCommand, f'{prefix}/velocity', 10)
        self.gpub = self.create_publisher(MotionGoal, f'{prefix}/goal', 10)
        self.get_logger().info(f'channel={ch} topics={prefix}/*')
        self.cli = self.create_client(SetControlMode, '/uarc/set_control_mode')
        self.create_timer(0.1, self._heartbeat)

    def _heartbeat(self):
        m = VelocityCommand()
        m.header.stamp = self.get_clock().now().to_msg()
        m.linear.x, m.linear.y, m.linear.z, m.yaw_rate = self.vel
        self.vpub.publish(m)

    def goal(self, cmd, z=0.0):
        g = MotionGoal(command=cmd)
        g.target.z = z
        g.yaw = math.nan
        g.header.stamp = self.get_clock().now().to_msg()
        self.gpub.publish(g)

    def mode(self, mode):
        if not self.cli.service_is_ready():
            print('\r[teleop] /uarc/set_control_mode not available', end='\r\n')
            return
        req = SetControlMode.Request(mode=mode, source=self.source)
        fut = self.cli.call_async(req)
        fut.add_done_callback(lambda f: print(f'\r[teleop] {f.result().message}', end='\r\n'))

    # same physical keys on an Arabic (101) layout, so the teleop works without switching layout
    ARABIC = {'ص': 'w', 'س': 's', 'ش': 'a', 'ي': 'd', 'ت': 'j', 'م': 'l', 'ه': 'i', 'ن': 'k',
              'ف': 't', 'ل': 'g', 'ة': 'm', 'خ': 'o', 'ا': 'h', 'ء': 'x'}
    # arrow keys SET a speed directly (responsive driving); w/s/a/d stay as fine +/- steps
    ARROWS = {'A': ('set', 0, +0.4), 'B': ('set', 0, -0.4), 'D': ('set', 3, +0.8), 'C': ('set', 3, -0.8)}

    def arrow(self, code):
        _, i, v = self.ARROWS[code]
        if i == 0:
            self.vel = [v, 0.0, self.vel[2], 0.0]       # forward/back: drive straight
        else:
            self.vel[3] = v if self.vel[3] != v else 0.0  # turn (tap again to stop turning)
        self._heartbeat()                               # send now, don't wait for the 10 Hz tick
        print(f'\rvx={self.vel[0]:+.2f} vy={self.vel[1]:+.2f} vz={self.vel[2]:+.2f} '
              f'wz={self.vel[3]:+.2f}   ', end='\r\n')

    def key(self, c):
        c = self.ARABIC.get(c, c).lower()
        lim, ylim = self.get_parameter('max_linear').value, self.get_parameter('max_yaw_rate').value
        clamp = lambda v, m: max(-m, min(m, round(v, 2)))  # noqa: E731
        steps = {'w': (0, 0.1), 's': (0, -0.1), 'j': (1, 0.1), 'l': (1, -0.1),
                 'i': (2, 0.1), 'k': (2, -0.1), 'a': (3, 0.2), 'd': (3, -0.2)}
        if c in steps:
            i, dv = steps[c]
            self.vel[i] = clamp(self.vel[i] + dv, ylim if i == 3 else lim)
        elif c == ' ':
            self.vel = [0.0, 0.0, 0.0, 0.0]
        elif c == 't':
            self.goal(MotionGoal.CMD_TAKEOFF, self.get_parameter('takeoff_altitude').value)
        elif c == 'g':
            self.vel = [0.0] * 4
            self.goal(MotionGoal.CMD_LAND)
        elif c in 'mohx':
            self.vel = [0.0] * 4
            self.mode({'m': ControlMode.MODE_MANUAL, 'o': ControlMode.MODE_AUTONOMOUS,
                       'h': ControlMode.MODE_HOLD, 'x': ControlMode.MODE_ESTOP}[c])
        else:
            if c not in ('\x1b', '[', '\n', '\r'):
                print(f'\r[teleop] unknown key {c!r} (check Caps Lock / keyboard layout)', end='\r\n')
            return
        self._heartbeat()                               # send now, don't wait for the 10 Hz tick
        print(f'\rvx={self.vel[0]:+.2f} vy={self.vel[1]:+.2f} vz={self.vel[2]:+.2f} '
              f'wz={self.vel[3]:+.2f}   ', end='\r\n')


def main():
    rclpy.init()
    n = KeyboardTeleop()
    if not sys.stdin.isatty():
        print('keyboard_teleop needs an interactive terminal')
        return
    old = termios.tcgetattr(sys.stdin)
    print(HELP.replace('\n', '\r\n'))
    try:
        tty.setcbreak(sys.stdin.fileno())
        esc = 0
        while rclpy.ok():
            rclpy.spin_once(n, timeout_sec=0.05)
            while select.select([sys.stdin], [], [], 0)[0]:
                c = sys.stdin.read(1)
                # arrow keys arrive as ESC '[' A/B/C/D, possibly split across reads (Windows Terminal)
                if esc == 1:
                    esc = 2 if c in '[O' else 0
                    continue
                if esc == 2:
                    esc = 0
                    if c in KeyboardTeleop.ARROWS:
                        n.arrow(c)
                    continue
                if c == '\x1b':
                    esc = 1
                    continue
                n.key(c)
    except KeyboardInterrupt:
        pass
    finally:
        n.vel = [0.0] * 4
        n._heartbeat()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
