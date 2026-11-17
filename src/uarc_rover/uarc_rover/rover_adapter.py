"""UARC Rover adapter: MotionGoal -> geometry_msgs/Twist for a differential-drive base.

Simulation wiring (via ros_gz_bridge): /cmd_vel, /odom, /scan.
Real hardware later: the same topics can be served by a motor-driver node.
"""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from uarc_hardware.adapter_base import VehicleAdapterBase
from uarc_hardware.capabilities import (CMD_GOTO, CMD_HOLD, CMD_LAND, CMD_STOP, CMD_TAKEOFF,
                                        ROVER_DEFAULT, Capabilities)
from uarc_interfaces.msg import RobotState
from uarc_navigation.geometry import Pose2D
from uarc_rover.diff_drive_controller import DiffDriveGotoController, DiffDriveParams


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RoverAdapter(VehicleAdapterBase):
    def __init__(self):
        caps = Capabilities(**ROVER_DEFAULT.as_dict())
        super().__init__('uarc_rover_adapter', caps, control_rate_hz=20.0)
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('odom_timeout_s', 0.5)
        gp = self.get_parameter
        self.ctrl = DiffDriveGotoController(DiffDriveParams(max_speed=caps.max_linear_speed,
                                                            max_yaw_rate=caps.max_yaw_rate))
        self.cmd_pub = self.create_publisher(Twist, gp('cmd_vel_topic').value, 10)
        self.create_subscription(Odometry, gp('odom_topic').value, self._on_odom, 20)
        self.create_subscription(LaserScan, gp('scan_topic').value, self._on_scan,
                                 qos_profile_sensor_data)
        self.pose = None
        self.scan = None
        self.last_odom = 0.0
        self.target = None
        self.speed = caps.max_linear_speed
        self._stop_msgs_left = 5   # after stopping, send a few zero commands then go silent
        self.state.armed = True   # ground vehicle: no arming concept in simulation
        self.state.airborne = False
        self.get_logger().info('rover adapter ready')

    def _on_odom(self, m: Odometry):
        p = m.pose.pose
        self.pose = Pose2D(p.position.x, p.position.y, yaw_from_quat(p.orientation))
        self.state.position.x, self.state.position.y, self.state.position.z = p.position.x, p.position.y, 0.0
        self.state.yaw = self.pose.yaw
        self.state.velocity.x = m.twist.twist.linear.x
        self.state.velocity.z = 0.0
        self.last_odom = time.monotonic()

    def _on_scan(self, m: LaserScan):
        self.scan = (m.ranges, m.angle_min, m.angle_increment, m.range_max)

    def apply_goal(self, command, target, speed, goal_id):
        if command == CMD_GOTO:
            self.target = (target[0], target[1])
            self.speed = speed
        elif command in (CMD_HOLD, CMD_STOP, CMD_LAND):
            self.target = None
        elif command == CMD_TAKEOFF:
            pass  # not applicable to ground vehicles (validated as no-op)
        # >>> control-layer extension (not in proposal)
        if command in (CMD_HOLD, CMD_STOP, CMD_LAND):
            self.vel_cmd = None
        # <<< control-layer extension

    def control_step(self):
        odom_ok = self.pose is not None and (time.monotonic() - self.last_odom) < \
            self.get_parameter('odom_timeout_s').value
        if not odom_ok:
            self.state.status = RobotState.STATUS_UNKNOWN if self.pose is None else RobotState.STATUS_FAULT
            self.state.detail = 'waiting for odometry' if self.pose is None else 'odometry timeout'
            self._stop()
            return
        # >>> control-layer extension (not in proposal)
        if self.velocity_active():                 # MANUAL teleop (via mode manager)
            self.target = None
            _, _, _, ahead = self.ctrl.compute(self.pose, None, self.scan)
            vx, _, _, wz = self.vel_cmd
            blocked = vx > 0.0 and ahead < 0.3      # collision guard stays active in manual mode
            if blocked:
                vx = 0.0
            self.state.min_obstacle_distance = float(ahead)
            self.state.status = RobotState.STATUS_MOVING
            self.state.detail = 'manual' + (' (blocked ahead: forward motion refused)' if blocked else '')
            self._stop_msgs_left = 5
            self._publish(vx, wz)
            return
        # <<< control-layer extension
        v, w, reached, front = self.ctrl.compute(self.pose, self.target, self.scan, self.speed)
        self.state.min_obstacle_distance = float(front)
        if self.target is None or reached:
            if reached and self.target is not None:
                self.get_logger().info(f'reached {self.target}')
                self.target = None
            self.state.status = RobotState.STATUS_HOLDING
            self.state.detail = 'holding'
            self._stop()   # silent after a few zeros -> manual teleop on /cmd_vel stays possible
            return
        self.state.status = RobotState.STATUS_MOVING
        self.state.detail = f'goto {self.target[0]:.2f},{self.target[1]:.2f}'
        self._stop_msgs_left = 5
        self._publish(v, w)

    def _stop(self):
        if self._stop_msgs_left > 0:
            self._stop_msgs_left -= 1
            self._publish(0.0, 0.0)

    def _publish(self, v, w):
        t = Twist()
        t.linear.x = float(v)
        t.angular.z = float(w)
        self.cmd_pub.publish(t)


def main():
    rclpy.init()
    n = RoverAdapter()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            n._publish(0.0, 0.0)
        except Exception:
            pass
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
