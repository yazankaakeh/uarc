"""Detection accuracy vs Gazebo ground truth (SIMULATION, rover).

The rover visits a few stations at different distances from the target and turns on the spot.
For every perception frame the expected answer is computed from the ground-truth pose, the camera
field of view and line of sight through the world's static boxes:
  positive  target fully inside the FOV and not occluded
  negative  target outside the FOV, or fully occluded
  ignored   target on the FOV edge or partly occluded (ambiguous, not scored)
Scoring (frame level): TP = positive frame with a target detection within `bearing_tol_deg`
of the expected bearing; FN = positive frame without one; FP = target detection on a negative
frame (or at a wrong bearing); TN = negative frame without detections.

ros2 run uarc_benchmarks detection_accuracy --ros-args -p tag:=color_<ts>
Needs: run_rover_sim.sh headless:=true running (ground-truth localization).
CSV: results/detection/<tag>.csv  (one row per frame)
"""
import bisect
import json
import math
import os
import time
import xml.etree.ElementTree as ET

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from uarc_benchmarks.common import CsvLog, results_dir, write_metadata
from uarc_interfaces.msg import ControlMode, DetectionArray, RobotState, VelocityCommand
from uarc_interfaces.srv import SetControlMode, SetMission

WORLD = os.path.expanduser('~/uarc_ws/src/uarc_simulation/worlds/uarc_rover_world.sdf')


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def load_world(path, target):
    """Static box models -> (target (x, y, half_size), [obstacle AABBs (xmin, ymin, xmax, ymax)])."""
    root = ET.parse(path).getroot()
    tgt, boxes = None, []
    for m in root.iter('model'):
        pose, size = m.find('pose'), m.find('.//collision//box/size')
        if pose is None or size is None:
            continue
        x, y = [float(v) for v in pose.text.split()[:2]]
        sx, sy = [float(v) for v in size.text.split()[:2]]
        if m.get('name') == target:
            tgt = (x, y, max(sx, sy) / 2.0)
        else:
            boxes.append((x - sx / 2, y - sy / 2, x + sx / 2, y + sy / 2))
    return tgt, boxes


def seg_hits_box(p, q, b):
    """Liang-Barsky: does segment p->q intersect axis-aligned box b?"""
    (x0, y0), (x1, y1) = p, q
    dx, dy = x1 - x0, y1 - y0
    t0, t1 = 0.0, 1.0
    for pp, qq in ((-dx, x0 - b[0]), (dx, b[2] - x0), (-dy, y0 - b[1]), (dy, b[3] - y0)):
        if pp == 0:
            if qq < 0:
                return False
        else:
            t = qq / pp
            if pp < 0:
                t0 = max(t0, t)
            else:
                t1 = min(t1, t)
            if t0 > t1:
                return False
    return True


class DetectionAccuracy(Node):
    def __init__(self):
        super().__init__('uarc_detection_accuracy')
        self.declare_parameter('tag', 'run')
        self.declare_parameter('world', WORLD)
        self.declare_parameter('target_label', 'red_target')
        self.declare_parameter('hfov', 1.047)
        self.declare_parameter('camera_offset', 0.29)          # m ahead of the base (model.sdf)
        self.declare_parameter('stations', [0.0, 0.0, 3.5, 0.0, 3.5, 4.0, 5.5, 3.5, 0.0, 2.0])  # x,y pairs
        self.declare_parameter('turns', 2.0)
        self.declare_parameter('yaw_rate', 0.5)                 # rad/s while scanning
        self.declare_parameter('bearing_tol_deg', 5.0)
        # the pose matched to a frame is ~70 ms older than the image (measured: labels lagged the
        # colour boxes by 10-16 px at 0.35 rad/s); advance yaw by yaw_rate * lag while scanning
        self.declare_parameter('pose_lag_s', 0.07)
        gp = lambda k: self.get_parameter(k).value  # noqa: E731
        self.label = gp('target_label')
        self.target, self.boxes = load_world(gp('world'), self.label)
        if self.target is None:
            raise RuntimeError(f'{self.label} not found in {gp("world")}')
        d = results_dir('detection')
        write_metadata(d, dict(tool='detection_accuracy', world=gp('world'), target=self.target,
                               stations=gp('stations'), turns=gp('turns'), yaw_rate=gp('yaw_rate'),
                               bearing_tol_deg=gp('bearing_tol_deg')))
        self.log = CsvLog(f'{d}/{gp("tag")}.csv',
                          ['t', 'backend', 'station', 'x', 'y', 'yaw_deg', 'dist_m', 'exp_bearing_deg',
                           'gt', 'gt_reason', 'n_target_dets', 'det_bearing_deg', 'err_deg', 'outcome'])
        self.states = []          # (stamp_s, RobotState), short history for stamp matching
        self.mission_state = None
        self.scanning = False
        self.station = -1
        self.counts = dict(TP=0, FP=0, FN=0, TN=0, IGN=0)
        self.vpub = self.create_publisher(VelocityCommand, '/uarc/teleop/local/velocity', 10)
        self.mode_cli = self.create_client(SetControlMode, '/uarc/set_control_mode')
        self.mission_cli = self.create_client(SetMission, '/uarc/set_mission')
        self.create_subscription(RobotState, '/uarc/robot_state', self._on_state, 10)
        self.create_subscription(DetectionArray, '/uarc/detections', self._on_det, 10)
        self.create_subscription(String, '/uarc/mission_status', self._on_mission,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(0.1, self._heartbeat)

    # ------------------------------------------------------------------ inputs
    def _on_state(self, s):
        t = s.header.stamp.sec + s.header.stamp.nanosec * 1e-9
        self.states.append((t, s))
        if len(self.states) > 200:
            self.states = self.states[-200:]

    def _on_mission(self, m):
        try:
            self.mission_state = json.loads(m.data)
        except ValueError:
            pass

    def _pose_at(self, t):
        if not self.states:
            return None
        ts = [x[0] for x in self.states]
        i = bisect.bisect_left(ts, t)
        best = min((j for j in (i - 1, i) if 0 <= j < len(ts)), key=lambda j: abs(ts[j] - t))
        # different clocks (sim vs wall) -> fall back to the newest pose
        return self.states[best][1] if abs(ts[best] - t) < 0.5 else self.states[-1][1]

    def _yaw(self, s):
        if not self.scanning:
            return s.yaw
        return s.yaw + self.get_parameter('yaw_rate').value * self.get_parameter('pose_lag_s').value

    def _ground_truth(self, s):
        yaw = self._yaw(s)
        off = self.get_parameter('camera_offset').value
        cx, cy = s.position.x + off * math.cos(yaw), s.position.y + off * math.sin(yaw)
        tx, ty, half = self.target
        dist = math.hypot(tx - cx, ty - cy)
        bearing = wrap(math.atan2(ty - cy, tx - cx) - yaw)
        aw = math.atan2(half * math.sqrt(2), max(dist, 1e-3))     # worst-case angular half-width
        hf = self.get_parameter('hfov').value / 2.0
        if abs(bearing) - aw > hf:
            return 'neg', 'outside_fov', dist, bearing
        if abs(bearing) + aw > hf:
            return 'ign', 'fov_edge', dist, bearing
        ux, uy = (tx - cx) / dist, (ty - cy) / dist                 # sight line to the centre and edges
        pts = [(tx, ty), (tx - uy * half, ty + ux * half), (tx + uy * half, ty - ux * half)]
        blocked = [any(seg_hits_box((cx, cy), p, b) for b in self.boxes) for p in pts]
        if all(blocked):
            return 'neg', 'occluded', dist, bearing
        if any(blocked):
            return 'ign', 'partly_occluded', dist, bearing
        return 'pos', 'visible', dist, bearing

    def _on_det(self, d):
        if not self.scanning:
            return
        s = self._pose_at(d.header.stamp.sec + d.header.stamp.nanosec * 1e-9)
        if s is None:
            return
        gt, why, dist, exp = self._ground_truth(s)
        bs = [x.bearing for x in d.detections if x.label == self.label]
        tol = math.radians(self.get_parameter('bearing_tol_deg').value)
        best = min(bs, key=lambda b: abs(wrap(b - exp))) if bs else None
        err = abs(wrap(best - exp)) if best is not None else None
        if gt == 'ign':
            out = 'IGN'
        elif gt == 'pos':
            out = 'TP' if err is not None and err <= tol else ('FN+FP' if bs else 'FN')
        else:
            out = 'FP' if bs else 'TN'
        for k in out.split('+'):
            self.counts[k] += 1
        deg = math.degrees
        self.log.row(f'{time.time():.3f}', d.backend, self.station, f'{s.position.x:.3f}', f'{s.position.y:.3f}',
                     f'{deg(s.yaw):.2f}', f'{dist:.3f}', f'{deg(exp):.2f}', gt, why, len(bs),
                     f'{deg(best):.2f}' if best is not None else '', f'{deg(err):.2f}' if err is not None else '', out)

    # ------------------------------------------------------------------ motion
    def _heartbeat(self):
        if self.scanning:
            m = VelocityCommand()
            m.header.stamp = self.get_clock().now().to_msg()
            m.yaw_rate = float(self.get_parameter('yaw_rate').value)
            self.vpub.publish(m)

    def _call(self, cli, req, timeout=5.0):
        if not cli.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'service {cli.srv_name} not available')
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        return fut.result()

    def _mode(self, mode):
        r = self._call(self.mode_cli, SetControlMode.Request(mode=mode, source='local:benchmark'))
        if not r or not r.accepted:
            raise RuntimeError(f'mode {mode} refused: {r.message if r else "timeout"}')

    def _spin_for(self, seconds, until=None):
        t0 = time.time()
        while time.time() - t0 < seconds and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if until and until():
                return True
        return False

    def run(self):
        self._spin_for(30.0, until=lambda: bool(self.states))
        if not self.states:
            raise RuntimeError('no /uarc/robot_state: start run_rover_sim.sh first')
        flat = list(self.get_parameter('stations').value)
        stations = [(flat[i], flat[i + 1]) for i in range(0, len(flat) - 1, 2)]
        scan_s = self.get_parameter('turns').value * 2 * math.pi / self.get_parameter('yaw_rate').value
        for i, (x, y) in enumerate(stations):
            self.station = i
            s = self.states[-1][1]
            if math.hypot(s.position.x - x, s.position.y - y) > 0.4:      # drive there autonomously
                prev = (self.mission_state or {}).get('t_start')
                self._mode(ControlMode.MODE_AUTONOMOUS)
                r = self._call(self.mission_cli, SetMission.Request(waypoints=[Point(x=x, y=y)], target_label=''))
                if not r or not r.accepted:
                    self.get_logger().warn(f'station {i}: mission refused ({r.message if r else "timeout"}), skipped')
                    continue
                ok = self._spin_for(120.0, until=lambda: self.mission_state and
                                    self.mission_state.get('state') in ('DONE', 'ABORTED')
                                    and self.mission_state.get('t_start') not in (None, prev))
                if not ok or not self.mission_state.get('success'):
                    self.get_logger().warn(f'station {i} ({x}, {y}) not reached, skipped')
                    continue
            self._mode(ControlMode.MODE_HOLD)
            self._spin_for(1.0)
            self._mode(ControlMode.MODE_MANUAL)
            self.get_logger().info(f'station {i} ({x}, {y}): scanning {scan_s:.0f} s')
            self.scanning = True
            self._spin_for(scan_s)
            self.scanning = False
            self._mode(ControlMode.MODE_HOLD)
            self._spin_for(1.0)
        c = self.counts
        p = c['TP'] / (c['TP'] + c['FP']) if c['TP'] + c['FP'] else float('nan')
        r = c['TP'] / (c['TP'] + c['FN']) if c['TP'] + c['FN'] else float('nan')
        self.get_logger().info(f'done {c}  precision={p:.3f} recall={r:.3f} -> {self.log.path}')


def main():
    rclpy.init()
    n = DetectionAccuracy()
    try:
        n.run()
    except KeyboardInterrupt:
        pass
    finally:
        n.scanning = False
        try:
            n._mode(ControlMode.MODE_HOLD)
        except Exception:
            pass
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
