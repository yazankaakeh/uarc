"""Multi-target scenes (SIMULATION, rover): auto-labelled dataset OR detection benchmark.

For every seed a random world is spawned (scenario engine), the rover drives to each station
and spins on the spot. Ground truth comes from the scenario list (uarc_benchmarks.gt).
  mode:=dataset  save camera frames + YOLO labels for every fully visible target
                 (class 0 cube, 1 cylinder, 2 sphere); frames with an ambiguous target are
                 skipped; negatives kept with probability neg_ratio
  mode:=detect   score /uarc/detections per frame and per target:
                 TP  visible target matched by a detection within bearing_tol (class-compatible)
                 FN  visible target not matched;  FP  detection matching no visible/ambiguous target
                 class_ok: the detection's class equals the true shape (YOLO); colour = n/a
CSV/images: results/scene/<tag>.csv | datasets/<name>/{images,labels}

ros2 run uarc_benchmarks scene_eval --ros-args -p mode:=detect -p seeds:=[1,2,3] -p tag:=yolo_x
"""
import json
import math
import os
import random
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from uarc_benchmarks import gt
from uarc_benchmarks.common import CsvLog, results_dir, write_metadata
from uarc_interfaces.msg import ControlMode, DetectionArray, RobotState, VelocityCommand
from uarc_interfaces.srv import SetControlMode, SetMission
from uarc_simulation import scenario as scen

STATIONS = [3.0, -1.2, 5.8, -1.0, 6.2, 2.4, 3.2, 2.6, 1.2, 1.4]


class SceneEval(Node):
    def __init__(self):
        super().__init__('uarc_scene_eval')
        dp = self.declare_parameter
        dp('mode', 'detect')
        dp('tag', 'run')
        dp('seeds', [1, 2, 3])
        dp('obstacles', 4)
        dp('targets', 4)
        dp('stations', STATIONS)
        dp('turns', 1.0)
        dp('yaw_rate', 0.3)
        dp('hfov', 1.047)
        dp('camera_offset', 0.29)
        dp('camera_height', 0.22)
        dp('pose_lag_s', 0.07)
        dp('bearing_tol_deg', 5.0)
        dp('out', os.path.expanduser('~/uarc_ws/datasets/shapes'))
        # rig360: 4 cameras on a mast at the base origin (model uarc_rover_360), 90 deg each
        dp('rig360', False)
        dp('neg_ratio', 0.15)
        dp('every_n', 2)
        gp = lambda k: self.get_parameter(k).value  # noqa: E731
        self.mode = gp('mode')
        self.states, self.mission_state, self.scanning = [], None, False
        self.seed, self.station, self.n_img, self.counts = None, -1, 0, {}
        self.objs = []
        if self.mode == 'dataset':
            out = gp('out')
            os.makedirs(f'{out}/images', exist_ok=True)
            os.makedirs(f'{out}/labels', exist_ok=True)
            if gp('rig360'):
                # mast pose from models/uarc_rover_360/model.sdf: base_link (0.18, 0, 0.16) + sensor
                # z 0.30 -> 0.18 m ahead of the model origin, 0.46 m high (v1 guessed 0.0 / 0.32)
                self.set_parameters([rclpy.parameter.Parameter('hfov', value=1.5708),
                                     rclpy.parameter.Parameter('camera_offset', value=0.18),
                                     rclpy.parameter.Parameter('camera_height', value=0.46),
                                     rclpy.parameter.Parameter('every_n', value=1)])
                rig = (('/camera/image_raw', 0.0), ('/cam360/left/image_raw', 1.5708),
                       ('/cam360/back/image_raw', 3.1416), ('/cam360/right/image_raw', -1.5708))
            else:
                rig = (('/camera/image_raw', 0.0),)
            for topic, off in rig:
                self.create_subscription(Image, topic, lambda m, o=off, t=topic: self._on_image(m, o, t),
                                         qos_profile_sensor_data)
        else:
            d = results_dir('scene')
            write_metadata(d, dict(tool='scene_eval', seeds=gp('seeds'), obstacles=gp('obstacles'), targets=gp('targets')))
            self.log = CsvLog(f'{d}/{gp("tag")}.csv', ['seed', 'station', 'backend', 'target', 'kind', 'dist_m',
                                                       'exp_bearing_deg', 'gt', 'det_label', 'err_deg', 'outcome', 'class_ok'])
            self.create_subscription(DetectionArray, '/uarc/detections', self._on_det, 10)
        self.vpub = self.create_publisher(VelocityCommand, '/uarc/teleop/local/velocity', 10)
        self.mode_cli = self.create_client(SetControlMode, '/uarc/set_control_mode')
        self.mission_cli = self.create_client(SetMission, '/uarc/set_mission')
        self.create_subscription(RobotState, '/uarc/robot_state', self._on_state, 10)
        self.create_subscription(String, '/uarc/mission_status', self._on_mission,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(0.1, self._heartbeat)

    # ---------------------------------------------------------------- helpers
    def _on_state(self, s):
        self.states.append((s.header.stamp.sec + s.header.stamp.nanosec * 1e-9, s))
        self.states = self.states[-200:]

    def _on_mission(self, m):
        try:
            self.mission_state = json.loads(m.data)
        except ValueError:
            pass

    def _pose_at(self, t):
        if not self.states:
            return None
        best = min(self.states, key=lambda p: abs(p[0] - t))
        return best[1] if abs(best[0] - t) < 0.5 else self.states[-1][1]

    def _yaw(self, s):
        g = self.get_parameter
        return s.yaw + (g('yaw_rate').value * g('pose_lag_s').value if self.scanning else 0.0)

    def _heartbeat(self):
        if self.scanning:
            m = VelocityCommand()
            m.header.stamp = self.get_clock().now().to_msg()
            m.yaw_rate = float(self.get_parameter('yaw_rate').value)
            self.vpub.publish(m)

    def _call(self, cli, req, timeout=5.0):
        if not cli.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'{cli.srv_name} not available')
        f = cli.call_async(req)
        rclpy.spin_until_future_complete(self, f, timeout_sec=timeout)
        return f.result()

    def _mode(self, mode):
        r = self._call(self.mode_cli, SetControlMode.Request(mode=mode, source='local:benchmark'))
        if not r or not r.accepted:
            raise RuntimeError(f'mode {mode} refused')

    def _spin_for(self, sec, until=None):
        t0 = time.time()
        while time.time() - t0 < sec and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if until and until():
                return True
        return False

    def _goto(self, x, y):
        prev = (self.mission_state or {}).get('t_start')
        self._mode(ControlMode.MODE_AUTONOMOUS)
        r = self._call(self.mission_cli, SetMission.Request(waypoints=[Point(x=float(x), y=float(y))], target_label=''))
        if not r or not r.accepted:
            return False
        ok = self._spin_for(90.0, until=lambda: self.mission_state and self.mission_state.get('t_start') not in (None, prev)
                            and self.mission_state.get('state') in ('DONE', 'ABORTED'))
        self._mode(ControlMode.MODE_HOLD)
        return ok and bool(self.mission_state.get('success'))

    def _scene(self, s, cam_yaw=0.0):
        """Visibility of every target from pose s: list of (target, status, reason, dist, bearing)."""
        g = self.get_parameter
        # the camera sits camera_offset ahead of the base along the ROBOT heading (the 360 rig's
        # mast carries all four cameras at one point) and looks along robot yaw + cam_yaw
        cam = gt.camera(s.position.x, s.position.y, self._yaw(s), g('camera_offset').value)
        yaw = self._yaw(s) + cam_yaw
        walls = [gt.footprint(o) for o in self.objs if o['kind'] in ('obstacle', 'wall')]
        tg = [o for o in self.objs if o['kind'] in gt.CLASSES]
        out = []
        for t in tg:
            occ = walls + [gt.footprint(o, shrink=0.02) for o in tg if o is not t]
            out.append((t,) + gt.visibility(t, cam, yaw, g('hfov').value, occ))
        return cam, yaw, out

    # ---------------------------------------------------------------- dataset
    def _on_image(self, m, cam_yaw=0.0, topic=''):
        if not self.scanning:
            return
        self.n_img += 1
        if self.n_img % int(self.get_parameter('every_n').value):
            return
        s = self._pose_at(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
        if s is None:
            return
        cam, yaw, vis = self._scene(s, cam_yaw)
        if any(v[1] == 'ign' for v in vis):
            return
        pos = [v for v in vis if v[1] == 'pos']
        if not pos and random.random() > self.get_parameter('neg_ratio').value:
            return
        W, H = m.width, m.height
        lines = []
        for t, *_ in pos:
            b = gt.project_box(t, cam, yaw, self.get_parameter('camera_height').value, self.get_parameter('hfov').value, W, H)
            if b is None or b[2] - b[0] < 3 or b[3] - b[1] < 3:
                return
            lines.append(f'{gt.CLASSES.index(t["kind"])} {(b[0] + b[2]) / 2 / W:.6f} {(b[1] + b[3]) / 2 / H:.6f} '
                         f'{(b[2] - b[0]) / W:.6f} {(b[3] - b[1]) / H:.6f}')
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :W * 3].reshape(H, W, 3)
        bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if m.encoding == 'rgb8' else img.copy()
        cid = {'/camera/image_raw': 'f', '/cam360/left/image_raw': 'l', '/cam360/back/image_raw': 'b',
               '/cam360/right/image_raw': 'r'}.get(topic, 'f')
        name = f'{self.get_parameter("tag").value}_s{self.seed}_{self.station}_{self.n_img:06d}{cid}'
        out = self.get_parameter('out').value
        cv2.imwrite(f'{out}/images/{name}.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, 92])
        with open(f'{out}/labels/{name}.txt', 'w') as f:
            f.write('\n'.join(lines) + ('\n' if lines else ''))
        for t, *_ in pos:
            self.counts[t['kind']] = self.counts.get(t['kind'], 0) + 1
        self.counts['images'] = self.counts.get('images', 0) + 1

    # ---------------------------------------------------------------- detection scoring
    def _on_det(self, d):
        if not self.scanning:
            return
        s = self._pose_at(d.header.stamp.sec + d.header.stamp.nanosec * 1e-9)
        if s is None:
            return
        _, _, vis = self._scene(s)
        tol = math.radians(self.get_parameter('bearing_tol_deg').value)
        dets = [x for x in d.detections if x.label in gt.CLASSES or x.label == 'red_target']
        used = set()
        for t, st, why, dist, bearing in sorted(vis, key=lambda v: v[3]):
            cand = [(abs(gt.wrap(x.bearing - bearing)), i) for i, x in enumerate(dets) if i not in used]
            cand = [c for c in cand if c[0] <= tol]
            if st == 'ign':
                for _, i in cand:
                    used.add(i)
                self._row(d, t, dist, bearing, st, '', None, 'IGN', '')
            elif st == 'pos':
                if cand:
                    e, i = min(cand)
                    used.add(i)
                    lab = dets[i].label
                    ok = '' if lab == 'red_target' else str(lab == t['kind'])
                    self._row(d, t, dist, bearing, st, lab, e, 'TP', ok)
                else:
                    self._row(d, t, dist, bearing, st, '', None, 'FN', '')
        for i, x in enumerate(dets):
            if i not in used:
                self.log.row(self.seed, self.station, d.backend, '', '', '', f'{math.degrees(x.bearing):.2f}', '',
                             x.label, '', 'FP', '')
                self.counts['FP'] = self.counts.get('FP', 0) + 1

    def _row(self, d, t, dist, bearing, st, lab, err, out, ok):
        self.log.row(self.seed, self.station, d.backend, t['name'], t['kind'], f'{dist:.2f}', f'{math.degrees(bearing):.2f}',
                     st, lab, f'{math.degrees(err):.2f}' if err is not None else '', out, ok)
        self.counts[out] = self.counts.get(out, 0) + 1

    # ---------------------------------------------------------------- run
    def run(self):
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self._spin_for(30.0, until=lambda: bool(self.states))
        if not self.states:
            raise RuntimeError('no /uarc/robot_state')
        flat = list(g('stations'))
        stations = list(zip(flat[0::2], flat[1::2]))
        scan_s = g('turns') * 2 * math.pi / g('yaw_rate')
        for seed in g('seeds'):
            self.seed = int(seed)
            s = self.states[-1][1]
            avoid = stations + [(s.position.x, s.position.y), (0.0, 0.0)]
            scen.random_scenario(self.seed, int(g('obstacles')), int(g('targets')), avoid=avoid)
            self.objs = scen.load()['objects']
            self._spin_for(2.0)
            for i, (x, y) in enumerate(stations):
                self.station = i
                s = self.states[-1][1]
                if math.hypot(s.position.x - x, s.position.y - y) > 0.4 and not self._goto(x, y):
                    self.get_logger().warn(f'seed {seed}: station {i} not reached, skipped')
                    continue
                self._mode(ControlMode.MODE_MANUAL)
                self.scanning = True
                self._spin_for(scan_s)
                self.scanning = False
                self._mode(ControlMode.MODE_HOLD)
                self._spin_for(0.8)
            self.get_logger().info(f'seed {seed} done: {self.counts}')
        self.get_logger().info(f'finished: {self.counts}')


def main():
    rclpy.init()
    n = SceneEval()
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
