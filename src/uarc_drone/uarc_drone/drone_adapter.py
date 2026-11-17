"""UARC Drone adapter: MotionGoal -> PX4 offboard position setpoints over uXRCE-DDS.

PX4 keeps full responsibility for attitude/rate control and stabilisation; this
adapter only sends high-level position setpoints and mode/arm/land commands.
Frames: UARC core uses ENU; PX4 uses NED (converted with shared geometry helpers).
SIMULATION ONLY until a hardware safety review is done.
"""
import math

import rclpy
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleLandDetected, VehicleLocalPosition, VehicleStatus)

from uarc_hardware.adapter_base import VehicleAdapterBase
from uarc_hardware.capabilities import (CMD_GOTO, CMD_HOLD, CMD_LAND, CMD_STOP, CMD_TAKEOFF,
                                        DRONE_DEFAULT, Capabilities)
from uarc_interfaces.msg import RobotState
from uarc_navigation.geometry import (enu_to_ned, ned_to_enu, step_towards, yaw_ned_to_enu)

PX4_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST, depth=1)

MODE_IDLE, MODE_OFFBOARD, MODE_LANDING = 'idle', 'offboard', 'landing'


class DroneAdapter(VehicleAdapterBase):
    def __init__(self):
        caps = Capabilities(**DRONE_DEFAULT.as_dict())
        super().__init__('uarc_drone_adapter', caps, control_rate_hz=20.0)
        self.declare_parameter('px4_ns', '/fmu')
        self.declare_parameter('system_id', 1)
        ns = self.get_parameter('px4_ns').value
        self.sysid = int(self.get_parameter('system_id').value)

        self.pub_ocm = self.create_publisher(OffboardControlMode, f'{ns}/in/offboard_control_mode', PX4_QOS)
        self.pub_sp = self.create_publisher(TrajectorySetpoint, f'{ns}/in/trajectory_setpoint', PX4_QOS)
        self.pub_cmd = self.create_publisher(VehicleCommand, f'{ns}/in/vehicle_command', PX4_QOS)
        # PX4 >= 1.16 appends the message version to some topic names (e.g. *_v1).
        for suffix in ('', '_v1'):
            self.create_subscription(VehicleStatus, f'{ns}/out/vehicle_status{suffix}', self._on_status, PX4_QOS)
            self.create_subscription(VehicleLocalPosition, f'{ns}/out/vehicle_local_position{suffix}',
                                     self._on_lpos, PX4_QOS)
        self.create_subscription(VehicleLandDetected, f'{ns}/out/vehicle_land_detected', self._on_land, PX4_QOS)

        self.vs = None
        self.lpos = None
        self.landed = True
        self.mode = MODE_IDLE
        self.ned_target = None      # final target (NED)
        self.ned_sp = None          # current (rate-limited) setpoint (NED)
        self.yaw_sp = float('nan')
        self.speed = caps.max_linear_speed
        self.sp_counter = 0
        self.dt = 1.0 / 20.0
        self._was_vel = False
        self.get_logger().info(f'drone adapter ready (PX4 namespace {ns})')

    # ---------------- PX4 telemetry
    def _on_status(self, m):
        self.vs = m
        self.state.armed = m.arming_state == VehicleStatus.ARMING_STATE_ARMED

    def _on_lpos(self, m):
        self.lpos = m
        e, n, u = ned_to_enu(m.x, m.y, m.z)
        self.state.position.x, self.state.position.y, self.state.position.z = e, n, u
        ve, vn, vu = ned_to_enu(m.vx, m.vy, m.vz)
        self.state.velocity.x, self.state.velocity.y, self.state.velocity.z = ve, vn, vu
        self.state.yaw = yaw_ned_to_enu(m.heading)

    def _on_land(self, m):
        self.landed = m.landed
        self.state.airborne = not m.landed

    # ---------------- goals from UARC core
    def apply_goal(self, command, target, speed, goal_id):
        if self.lpos is None or self.vs is None:
            self.get_logger().warn('no PX4 telemetry yet: is MicroXRCEAgent running?')
            return
        cur = [self.lpos.x, self.lpos.y, self.lpos.z]
        if command == CMD_TAKEOFF:
            n, e, d = enu_to_ned(self.state.position.x, self.state.position.y, target[2])
            if self.mode == MODE_OFFBOARD:
                # repeated TAKEOFF (periodic re-send): only update altitude, never restart the
                # setpoint-streaming/arming sequence
                self.ned_target[2] = d
                return
            self.ned_target = [cur[0], cur[1], d]
            self.ned_sp = [cur[0], cur[1], cur[2]]
            self.speed = speed or self.caps.max_vertical_speed
            self.yaw_sp = self.lpos.heading
            self.mode = MODE_OFFBOARD
            self.sp_counter = 0
        elif command == CMD_GOTO:
            if self.mode != MODE_OFFBOARD:
                self.get_logger().warn('GOTO ignored: not in offboard (send TAKEOFF first)')
                return
            self.ned_target = list(enu_to_ned(*target))
            self.speed = speed
        elif command in (CMD_HOLD, CMD_STOP):
            self.vel_cmd = None
            if self.mode == MODE_OFFBOARD:
                self.ned_target = list(cur)
                self.ned_sp = list(cur)
        elif command == CMD_LAND:
            self.vel_cmd = None
            self._command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
            self.mode = MODE_LANDING

    # ---------------- 20 Hz loop
    def control_step(self):
        if self.vs is None or self.lpos is None:
            self.state.status = RobotState.STATUS_UNKNOWN
            self.state.detail = 'waiting for PX4 (/fmu/out/*)'
            return
        if self.mode == MODE_OFFBOARD:
            # >>> control-layer extension (not in proposal)
            vel = self.velocity_active() and not self.landed
            if vel:
                self._heartbeat_velocity()
                self._was_vel = True
            else:
                if self._was_vel:                 # manual input stopped -> hold where we are
                    cur = [self.lpos.x, self.lpos.y, self.lpos.z]
                    self.ned_target, self.ned_sp, self.yaw_sp = list(cur), list(cur), self.lpos.heading
                    self._was_vel = False
                # <<< control-layer extension
                self.ned_sp = step_towards(self.ned_sp, self.ned_target, self.speed * self.dt)
                self._heartbeat()
            if self.sp_counter == 20:   # ~1 s of setpoints before switching (PX4 requirement)
                self._command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)  # custom, OFFBOARD
                self._command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
                self.get_logger().info('requested OFFBOARD + ARM')
            self.sp_counter += 1
        if self.mode == MODE_LANDING and self.landed and not self.state.armed:
            self.mode = MODE_IDLE
        # platform-independent status
        if self.mode == MODE_LANDING:
            st, det = RobotState.STATUS_MOVING, 'landing'
        elif not self.state.armed:
            st = RobotState.STATUS_LANDED if self.landed else RobotState.STATUS_DISARMED
            det = 'disarmed, preflight ' + ('OK' if getattr(self.vs, 'pre_flight_checks_pass', True) else 'FAILING')
        elif self.mode == MODE_OFFBOARD and self.ned_target is not None:
            err = math.dist(self.ned_target, [self.lpos.x, self.lpos.y, self.lpos.z])
            st = RobotState.STATUS_MOVING if err > 0.3 else RobotState.STATUS_HOLDING
            det = f'offboard nav_state={self.vs.nav_state} err={err:.2f}m'
        else:
            st, det = RobotState.STATUS_READY, f'nav_state={self.vs.nav_state}'
        self.state.status, self.state.detail = st, det

    # ---------------- PX4 helpers
    def _ts(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def _heartbeat(self):
        m = OffboardControlMode()
        m.position, m.velocity, m.acceleration, m.attitude, m.body_rate = True, False, False, False, False
        m.timestamp = self._ts()
        self.pub_ocm.publish(m)
        sp = TrajectorySetpoint()
        sp.position = [float(v) for v in self.ned_sp]
        sp.velocity = [math.nan] * 3
        sp.acceleration = [math.nan] * 3
        sp.yaw = float(self.yaw_sp)
        sp.timestamp = self._ts()
        self.pub_sp.publish(sp)

    # >>> control-layer extension (not in proposal)
    def _heartbeat_velocity(self):
        """Manual mode: body-frame (FLU) velocity -> NED velocity setpoint; PX4 still stabilises."""
        vx, vy, vz, wz = self.vel_cmd
        psi = self.lpos.heading
        m = OffboardControlMode()
        m.position, m.velocity, m.acceleration, m.attitude, m.body_rate = False, True, False, False, False
        m.timestamp = self._ts()
        self.pub_ocm.publish(m)
        sp = TrajectorySetpoint()
        sp.position = [math.nan] * 3
        sp.velocity = [vx * math.cos(psi) + vy * math.sin(psi),
                       vx * math.sin(psi) - vy * math.cos(psi), -vz]
        sp.acceleration = [math.nan] * 3
        sp.yaw = math.nan
        sp.yawspeed = -wz
        sp.timestamp = self._ts()
        self.pub_sp.publish(sp)
        self.state.detail = f'manual velocity v=({vx:.1f},{vy:.1f},{vz:.1f}) wz={wz:.1f}'

    def apply_velocity(self, vx, vy, vz, yaw_rate):
        if self.mode != MODE_OFFBOARD:
            self.get_logger().warn('manual velocity ignored: not flying in offboard (TAKEOFF first)',
                                   throttle_duration_sec=2.0)
    # <<< control-layer extension
    def _command(self, command, p1=0.0, p2=0.0, p7=0.0):
        m = VehicleCommand()
        m.command = command
        m.param1, m.param2, m.param7 = float(p1), float(p2), float(p7)
        m.target_system, m.target_component = self.sysid, 1
        m.source_system, m.source_component = 1, 1
        m.from_external = True
        m.timestamp = self._ts()
        self.pub_cmd.publish(m)


def main():
    rclpy.init()
    n = DroneAdapter()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
