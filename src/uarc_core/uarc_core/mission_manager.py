"""UARC mission manager node: wraps the shared MissionStateMachine for ROS 2.

Identical node for rover and drone; behaviour adapts to /uarc/capabilities.
  sub /uarc/robot_state, /uarc/capabilities, /uarc/detections, /uarc/control_mode
  pub /uarc/mission_goal (forwarded by the mode manager only in AUTONOMOUS), /uarc/mission_status (std_msgs/String, JSON)
  srv /uarc/set_mission (uarc_interfaces/SetMission), /uarc/abort (std_srvs/Trigger)
Parameters:
  auto_start (bool), waypoints (flat list x0,y0,z0,x1,y1,z1,...), target_label,
  cruise_altitude, max_speed, timeout_s, tolerance
"""
import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from uarc_interfaces.msg import (ControlMode, DetectionArray, MotionGoal, RobotState,
                                 VehicleCapabilities)
from uarc_interfaces.srv import SetMission
from uarc_core.mission_logic import MissionStateMachine, VehicleView, IDLE


class MissionManager(Node):
    def __init__(self):
        super().__init__('uarc_mission_manager')
        self.declare_parameter('auto_start', False)
        self.declare_parameter('waypoints', [0.0])
        self.declare_parameter('target_label', '')
        self.declare_parameter('cruise_altitude', 2.5)
        self.declare_parameter('max_speed', 0.0)
        self.declare_parameter('timeout_s', 300.0)
        self.declare_parameter('tolerance', 0.35)

        self.caps = None
        self.sm = None
        self.view = VehicleView()
        self.have_state = False
        self.goal_id = 0
        self._auto_done = False

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(VehicleCapabilities, '/uarc/capabilities', self._on_caps, latched)
        self.create_subscription(RobotState, '/uarc/robot_state', self._on_state, 10)
        self.create_subscription(DetectionArray, '/uarc/detections', self._on_det, 10)
        # goals go through the mode manager, which forwards them only in AUTONOMOUS mode
        self.goal_pub = self.create_publisher(MotionGoal, '/uarc/mission_goal', 10)
        self.mode = None
        self.create_subscription(ControlMode, '/uarc/control_mode',
                                 lambda m: setattr(self, 'mode', m.mode), latched)
        self.status_pub = self.create_publisher(String, '/uarc/mission_status', latched)
        self.create_service(SetMission, '/uarc/set_mission', self._srv_set_mission)
        self.create_service(Trigger, '/uarc/abort', self._srv_abort)
        self.create_timer(0.1, self._step)
        self.create_timer(1.0, self._publish_status)
        self.get_logger().info('mission manager up; waiting for /uarc/capabilities')

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_caps(self, m: VehicleCapabilities):
        if self.caps is None:
            self.get_logger().info(f'vehicle: {m.platform} can_fly={m.can_fly}')
        self.caps = m
        if self.sm is None:
            p = self.get_parameter
            self.sm = MissionStateMachine(can_fly=m.can_fly,
                                          tolerance=p('tolerance').value,
                                          timeout_s=p('timeout_s').value)

    def _on_state(self, s: RobotState):
        self.have_state = True
        self.view = VehicleView(x=s.position.x, y=s.position.y, z=s.position.z,
                                armed=s.armed, airborne=s.airborne,
                                ready=s.status in (RobotState.STATUS_READY, RobotState.STATUS_HOLDING,
                                                   RobotState.STATUS_MOVING),
                                fault=s.status == RobotState.STATUS_FAULT,
                                speed=math.hypot(s.velocity.x, s.velocity.y))

    def _on_det(self, m: DetectionArray):
        if self.sm:
            for d in m.detections:
                self.sm.on_detection(d.label, d.confidence, self._now())

    def _start(self, wps, label, alt, hold_at_end=False):
        ok, msg = self.sm.start(wps, self._now(), label, alt, self.get_parameter('max_speed').value,
                                hold_at_end=hold_at_end)
        self.get_logger().info(f'start mission: {ok} {msg}')
        return ok, msg

    def _srv_set_mission(self, req, resp):
        if self.sm is None:
            resp.accepted, resp.message = False, 'no vehicle capabilities received yet'
            return resp
        wps = [(p.x, p.y, p.z) for p in req.waypoints]
        resp.accepted, resp.message = self._start(wps, req.target_label, req.cruise_altitude or 2.5,
                                                  req.hold_at_end)
        return resp

    def _srv_abort(self, req, resp):
        if self.sm:
            self.sm.abort(self._now(), 'abort service')
        resp.success, resp.message = True, 'abort requested'
        return resp

    def _step(self):
        if self.sm is None or not self.have_state:
            return
        # >>> control-layer extension (not in proposal)
        if self.mode != ControlMode.MODE_AUTONOMOUS:
            return   # paused: human or safety mode has authority (mission state is kept)
        # <<< control-layer extension
        if (self.get_parameter('auto_start').value and not self._auto_done
                and self.sm.state == IDLE):
            flat = list(self.get_parameter('waypoints').value)
            if len(flat) >= 3 and len(flat) % 3 == 0:
                wps = [tuple(flat[i:i + 3]) for i in range(0, len(flat), 3)]
                self._start(wps, self.get_parameter('target_label').value,
                            self.get_parameter('cruise_altitude').value)
            else:
                self.get_logger().error('auto_start: waypoints must be a flat list of x,y,z triples')
            self._auto_done = True
        g = self.sm.step(self.view, self._now())
        if g is not None:
            self.goal_id += 1
            m = MotionGoal()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = 'map'
            m.command = g.command
            m.target.x, m.target.y, m.target.z = g.target
            m.yaw = math.nan
            m.max_speed = float(g.max_speed)
            m.goal_id = self.goal_id
            self.goal_pub.publish(m)

    def _publish_status(self):
        if self.sm is None:
            return
        r = self.sm.result
        d = dict(platform=self.caps.platform if self.caps else '', state=r.state, success=r.success,
                 t_start=r.t_start, t_end=r.t_end, duration=r.duration,
                 waypoints_total=r.waypoints_total, waypoints_reached=r.waypoints_reached,
                 target_label=r.target_label, target_found=r.target_found, t_target=r.t_target,
                 reason=r.reason, events=r.events[-10:])
        self.status_pub.publish(String(data=json.dumps(d)))


def main():
    rclpy.init()
    n = MissionManager()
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
