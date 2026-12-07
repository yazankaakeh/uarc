#!/usr/bin/env python3
"""UARC Control Center - a browser UI to launch, drive and measure UARC (SIMULATION).

Start:   bash ~/uarc_ws/scripts/run_gui.sh        then open  http://localhost:8080
         (or double-click UARC.bat on Windows)

One ROS 2 node (uarc_gui) talks to the running stack through the SAME interfaces as the keyboard
teleop, so the mode arbiter, priorities and watchdog are unchanged:
  /uarc/set_control_mode (srv, source "local:gui")   /uarc/estop (Bool)
  /uarc/teleop/local/velocity|goal (10 Hz heartbeat only while the browser is alive)
  /uarc/set_mission (srv)   /uarc/abort (srv)
Simulations and benchmarks are started with the existing scripts/run_*.sh, logs in ~/uarc_ws/log/gui/.
No extra Python packages: standard library + rclpy.
"""
import csv
import json
import math
import os
import signal
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import xml.etree.ElementTree as ET

import cv2
import numpy as np

import rclpy
from geometry_msgs.msg import Point
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from uarc_interfaces.msg import ControlMode, DetectionArray, MotionGoal, RobotState, VelocityCommand
from uarc_interfaces.srv import SetControlMode, SetMission
from uarc_simulation import scenario as scen

WS = Path.home() / 'uarc_ws'
SCRIPTS = WS / 'scripts'
LOGDIR = WS / 'log' / 'gui'
PORT = int(os.environ.get('UARC_GUI_PORT', '8080'))
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
MODES = {'HOLD': ControlMode.MODE_HOLD, 'MANUAL': ControlMode.MODE_MANUAL,
         'AUTONOMOUS': ControlMode.MODE_AUTONOMOUS, 'ESTOP': ControlMode.MODE_ESTOP}
MODE_NAMES = {v: k for k, v in MODES.items()}
STATUS = ['UNKNOWN', 'DISARMED', 'READY', 'MOVING', 'HOLDING', 'LANDED', 'FAULT']
BROWSER_TIMEOUT_S = 0.5   # stop teleop heartbeat if the page stops talking (tab closed, Wi-Fi lost)


# --------------------------------------------------------------------------- ROS side
CAM360 = ('/cam360/left/image_raw', '/cam360/back/image_raw', '/cam360/right/image_raw')


def _img_bgr(m):
    """sensor_msgs/Image -> BGR array."""
    buf = np.frombuffer(m.data, np.uint8)
    ch = 4 if m.encoding in ('rgba8', 'bgra8') else (1 if m.encoding in ('mono8', '8UC1') else 3)
    img = buf.reshape(m.height, m.step // 1)[:, :m.width * ch].reshape(m.height, m.width, ch)
    code = {'rgb8': cv2.COLOR_RGB2BGR, 'rgba8': cv2.COLOR_RGBA2BGR, 'bgra8': cv2.COLOR_BGRA2BGR,
            'mono8': cv2.COLOR_GRAY2BGR, '8UC1': cv2.COLOR_GRAY2BGR}.get(m.encoding)
    return cv2.cvtColor(img, code) if code is not None else img.copy()


def _draw_boxes(bgr, boxes, sc):
    for b in boxes:
        x, y, w, h = [int(v * sc) for v in b[1:5]]
        cv2.rectangle(bgr, (x, y), (x + w, y + h), (60, 220, 90), 2)
        val = {'cube': 10, 'cylinder': 20, 'sphere': 50}.get(b[0])
        cv2.putText(bgr, f'{b[0]}{" " + str(val) + "pt" if val else ""} {b[5]:.2f}', (x, max(14, y - 6)), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (60, 220, 90), 1, cv2.LINE_AA)


class GuiNode(Node):
    def __init__(self):
        super().__init__('uarc_gui')
        self.lock = threading.Lock()
        self.mode, self.state, self.mission, self.det = None, None, None, None
        self.det_times = []
        self.vel = [0.0, 0.0, 0.0, 0.0]
        self.teleop_until = 0.0
        self.vpub = self.create_publisher(VelocityCommand, '/uarc/teleop/local/velocity', 10)
        self.gpub = self.create_publisher(MotionGoal, '/uarc/teleop/local/goal', 10)
        self.epub = self.create_publisher(Bool, '/uarc/estop', 10)
        self.mode_cli = self.create_client(SetControlMode, '/uarc/set_control_mode')
        self.mission_cli = self.create_client(SetMission, '/uarc/set_mission')
        self.abort_cli = self.create_client(Trigger, '/uarc/abort')
        self.create_subscription(ControlMode, '/uarc/control_mode', self._on_mode, LATCHED)
        self.create_subscription(RobotState, '/uarc/robot_state', self._on_state, 10)
        self.create_subscription(String, '/uarc/mission_status', self._on_mission, LATCHED)
        self.create_subscription(DetectionArray, '/uarc/detections', self._on_det, 10)
        self.img, self.img_seq, self.img_topic = None, 0, ''
        self.imgs, self.dets = {}, {}     # topic -> (image, time); image frame_id -> (boxes, time)
        for topic in ('/camera/image_raw', '/drone/camera/image_raw') + CAM360:
            self.create_subscription(Image, topic, lambda m, t=topic: self._on_img(t, m),
                                     qos_profile_sensor_data)
        self.targets, self.vm = [], None
        self.cands, self.discoveries = [], {}   # id -> {label, reward, x, y, t, err}
        self.create_subscription(String, '/uarc/targets/candidates', lambda m: setattr(self, 'cands', json.loads(m.data)), 10)
        self.grids = {}          # source -> OccupancyGrid ('uarc': lidar mapper, 'slam': slam_toolbox)
        self.create_subscription(OccupancyGrid, '/uarc/map', lambda m: self.grids.__setitem__('uarc', (m, time.time())), LATCHED)
        self.create_subscription(OccupancyGrid, '/map', lambda m: self.grids.__setitem__('slam', (m, time.time())),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.map_reset = self.create_publisher(String, '/uarc/map/reset', 10)
        self.tgt_reset = self.create_publisher(String, '/uarc/targets/reset', 10)
        self.create_subscription(String, '/uarc/targets', self._on_targets, LATCHED)
        self.create_subscription(String, '/uarc/value_mission/status', lambda m: setattr(self, 'vm', json.loads(m.data)), LATCHED)
        self.create_timer(0.1, self._heartbeat)

    def _on_img(self, topic, m):
        with self.lock:
            self.imgs[topic] = (m, time.time())
            if topic not in CAM360:       # the rig's side and back cameras only appear in the mosaic
                self.img, self.img_topic, self.img_t = m, topic, time.time()
            self.img_seq += 1

    def frame_jpeg(self):
        """Latest camera frame as JPEG with detection boxes, or a placeholder."""
        with self.lock:
            m, seq, det = self.img, self.img_seq, self.det
            fresh = m is not None and time.time() - self.img_t < 2.0
        if not fresh:
            bgr = np.full((360, 640, 3), 22, np.uint8)
            cv2.putText(bgr, 'no camera image', (205, 185), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (140, 150, 160), 2)
            return -1, cv2.imencode('.jpg', bgr)[1].tobytes()
        now = time.time()
        with self.lock:
            imgs, dets = dict(self.imgs), dict(self.dets)
        if any(t in imgs and now - imgs[t][1] < 2.0 for t in CAM360):
            # 360-degree rig: LEFT | FRONT | RIGHT side by side as the robot sees them (one continuous
            # view of 270 degrees), BACK below the front camera; each camera with its own detections
            tiles = {}
            for name, topic in (('FRONT', '/camera/image_raw'), ('BACK', CAM360[1]), ('LEFT', CAM360[0]), ('RIGHT', CAM360[2])):
                e = imgs.get(topic)
                if e and now - e[1] < 2.0:
                    t = _img_bgr(e[0])
                    b = dets.get(e[0].header.frame_id)
                    if b and now - b[1] < 0.6:
                        _draw_boxes(t, b[0], t.shape[1] / 640.0 if t.shape[1] > 640 else 1.0)
                    t = cv2.resize(t, (320, 240))
                else:
                    t = np.full((240, 320, 3), 22, np.uint8)
                cv2.rectangle(t, (0, 0), (319, 239), (40, 46, 54), 1)
                cv2.putText(t, name, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2, cv2.LINE_AA)
                tiles[name] = t
            blank = np.full((240, 320, 3), 22, np.uint8)
            bgr = np.vstack([np.hstack([tiles['LEFT'], tiles['FRONT'], tiles['RIGHT']]),
                             np.hstack([blank, tiles['BACK'], blank])])
            return seq, cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, 75])[1].tobytes()
        bgr = _img_bgr(m)
        if det and time.time() - det['t'] < 0.6:
            _draw_boxes(bgr, det.get('boxes', []), bgr.shape[1] / 640.0 if bgr.shape[1] > 640 else 1.0)   # perception works at <= 640 px
        return seq, cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, 75])[1].tobytes()

    def _on_targets(self, m):
        self.targets = json.loads(m.data)
        if not self.targets:
            self.discoveries = {}                # mapper was reset (new mission / world)
        truth = [o for o in scen.load()['objects'] if o.get('reward', 0) > 0]
        for t in self.targets:
            best = min(truth, key=lambda o: math.hypot(o['x'] - t['x'], o['y'] - t['y']), default=None)
            err = math.hypot(best['x'] - t['x'], best['y'] - t['y']) if best else None
            real = best if err is not None and err <= 0.6 else None
            d = self.discoveries.get(t['id'])
            if d is None:
                d = self.discoveries[t['id']] = dict(id=t['id'], t=time.time(), first_seen=t.get('t_first'))
            d.update(label=t['label'], reward=t.get('reward'), x=t['x'], y=t['y'], hits=t['hits'], views=t.get('views'),
                     err_m=round(err, 3) if real else None, true_kind=real['kind'] if real else None,
                     true_reward=real['reward'] if real else None, real=bool(real))

    def grid_png(self, src):
        """Robot map as RGBA PNG (unknown transparent, free dark, occupied light) + its geometry."""
        g = self.grids.get(src) or (self.grids.get('slam') if src == 'auto' else None) or self.grids.get('uarc')
        if src == 'auto':
            # the lidar mapper's map first: it is drawn with whatever localization is running and
            # it can be cleared when the world changes (slam_toolbox's own map cannot: resetting it
            # restarts the map frame at the robot, so removed objects would stay on screen)
            g = self.grids.get('uarc') or self.grids.get('slam')
        if not g:
            return None, None
        m = g[0]
        a = np.asarray(m.data, np.int16).reshape(m.info.height, m.info.width)
        img = np.zeros((m.info.height, m.info.width, 4), np.uint8)
        free, occ = (a >= 0) & (a < 35), a >= 65
        unsure = (a >= 35) & (a < 65)
        k3 = np.ones((3, 3), np.uint8)
        # beams 1 deg apart leave gaps further out: close small holes in the free space (display only)
        free = cv2.morphologyEx(free.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8)).astype(bool)
        occ = cv2.dilate(occ.astype(np.uint8), k3).astype(bool)
        free &= ~occ
        img[free] = (95, 175, 120, 190)                # BGRA: green = seen and free
        img[unsure & ~free] = (90, 120, 150, 150)
        img[occ] = (250, 250, 255, 255)                # white = wall / obstacle
        img = img[::-1]                                 # row 0 = top (max y)
        info = dict(source='slam' if g is self.grids.get('slam') else 'uarc', res=m.info.resolution,
                    x0=m.info.origin.position.x, y0=m.info.origin.position.y, w=m.info.width, h=m.info.height,
                    known=round(float((a >= 0).mean()) * 100, 1), age=round(time.time() - g[1], 1))
        return cv2.imencode('.png', img)[1].tobytes(), info

    # inputs ------------------------------------------------------------------
    def _on_mode(self, m):
        with self.lock:
            self.mode = {'mode': MODE_NAMES.get(m.mode, str(m.mode)), 'source': m.source,
                         'active': m.active_source, 'link_ok': m.teleop_link_ok,
                         'reason': m.reason, 't': time.time()}

    def _on_state(self, s):
        with self.lock:
            self.state = {'platform': s.platform,
                          'status': STATUS[s.status] if s.status < len(STATUS) else str(s.status),
                          'armed': s.armed, 'airborne': s.airborne,
                          'x': s.position.x, 'y': s.position.y, 'z': s.position.z,
                          'yaw_deg': math.degrees(s.yaw),
                          'speed': math.sqrt(s.velocity.x ** 2 + s.velocity.y ** 2 + s.velocity.z ** 2),
                          'obstacle': None if math.isinf(s.min_obstacle_distance) else s.min_obstacle_distance,
                          'detail': s.detail, 't': time.time()}

    def _on_mission(self, msg):
        with self.lock:
            try:
                self.mission = json.loads(msg.data)
            except ValueError:
                self.mission = {'raw': msg.data}

    def _on_det(self, d):
        now = time.time()
        with self.lock:
            self.det_times = [t for t in self.det_times if now - t < 2.0] + [now]
            self.det = {'backend': d.backend, 'processing_ms': d.processing_ms,
                        'items': [{'label': x.label, 'conf': round(x.confidence, 2),
                                   'bearing_deg': round(math.degrees(x.bearing), 1)} for x in d.detections],
                        'boxes': [(x.label, x.x, x.y, x.width, x.height, x.confidence) for x in d.detections],
                        't': now}
            self.dets[d.header.frame_id] = (self.det['boxes'], now)   # per camera (360-degree rig)

    # teleop ----------------------------------------------------------------
    def set_velocity(self, v):
        with self.lock:
            self.vel = [float(x) for x in v][:4]
            self.teleop_until = time.time() + BROWSER_TIMEOUT_S

    def keepalive(self):
        with self.lock:
            self.teleop_until = time.time() + BROWSER_TIMEOUT_S

    def stop_teleop(self):
        with self.lock:
            self.vel = [0.0] * 4
            self.teleop_until = 0.0
        self._publish_vel([0.0] * 4)

    def _heartbeat(self):
        with self.lock:
            alive = time.time() < self.teleop_until
            v = list(self.vel)
        if alive:
            self._publish_vel(v)
        # when the page goes silent we simply stop sending: the mode manager's 0.5 s link
        # watchdog then drops MANUAL to HOLD exactly as it does for a lost wireless keyboard.

    def _publish_vel(self, v):
        m = VelocityCommand()
        m.header.stamp = self.get_clock().now().to_msg()
        m.linear.x, m.linear.y, m.linear.z, m.yaw_rate = v
        self.vpub.publish(m)

    def goal(self, cmd, z=0.0):
        g = MotionGoal(command=cmd)
        g.target.z = float(z)
        g.yaw = math.nan
        g.header.stamp = self.get_clock().now().to_msg()
        self.gpub.publish(g)

    def estop(self):
        self.stop_teleop()
        self.epub.publish(Bool(data=True))
        return self.set_mode('ESTOP')

    # services (called from HTTP threads; the executor thread completes the futures) ----
    @staticmethod
    def _wait(cli, req, timeout=3.0):
        if not cli.wait_for_service(timeout_sec=1.0):
            return None
        fut = cli.call_async(req)
        t0 = time.time()
        while not fut.done() and time.time() - t0 < timeout:
            time.sleep(0.01)
        return fut.result() if fut.done() else None

    def set_mode(self, name):
        if name != 'MANUAL':
            self.stop_teleop()
        r = self._wait(self.mode_cli, SetControlMode.Request(mode=MODES[name], source='local:gui'))
        return (r.accepted, r.message) if r else (False, 'mode manager not running')

    def set_mission(self, wps, label, alt):
        req = SetMission.Request(waypoints=[Point(x=float(x), y=float(y), z=0.0) for x, y in wps],
                                 target_label=label, cruise_altitude=float(alt))
        r = self._wait(self.mission_cli, req)
        return (r.accepted, r.message) if r else (False, 'mission manager not running')

    def abort(self):
        r = self._wait(self.abort_cli, Trigger.Request())
        return (r.success, r.message) if r else (False, 'mission manager not running')

    def world_changed(self):
        """A new world: forget what the robot knew about the old one (map, targets, last mission)."""
        self.map_reset.publish(String(data='reset'))
        self.tgt_reset.publish(String(data='reset'))
        self.vm, self.cands, self.discoveries = None, [], {}

    def forget(self):
        """The simulation was (re)started or stopped: drop everything shown from the previous one."""
        self.targets, self.vm, self.cands, self.discoveries, self.grids = [], None, [], {}, {}

    def snapshot(self):
        now = time.time()
        with self.lock:
            fresh = lambda d, s=2.0: d if d and now - d['t'] < s else None  # noqa: E731
            det = fresh(self.det)
            if det:
                det = dict(det, rate_hz=round(len(self.det_times) / 2.0, 1))
                det.pop('boxes', None)
            return {'targets': self.targets, 'vm': self.vm, 'cands': self.cands,
                    'discoveries': sorted(self.discoveries.values(), key=lambda d: d['t']),
                    'mode': self.mode, 'state': fresh(self.state), 'mission': self.mission,
                    'det': det, 'teleop': now < self.teleop_until, 'vel': self.vel}


# --------------------------------------------------------------------------- processes
class Procs:
    """Simulation + benchmark processes started from the UI (one of each at a time)."""

    def __init__(self):
        LOGDIR.mkdir(parents=True, exist_ok=True)
        self.p = {}       # slot -> (Popen, label, logfile, start)
        self.ready = {}   # slot -> seconds until the robot answered
        self.lock = threading.Lock()

    def start(self, slot, label, argv):
        with self.lock:
            cur = self.p.get(slot)
            if cur and cur[0].poll() is None:
                return False, f'{cur[1]} is already running - stop it first'
            log = LOGDIR / f'{slot}_{time.strftime("%Y%m%d_%H%M%S")}.log'
            f = open(log, 'w')
            f.write(f'$ {" ".join(argv)}\n')
            f.flush()
            proc = subprocess.Popen(argv, stdout=f, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                    cwd=str(WS), start_new_session=True)
            self.p[slot] = (proc, label, log, time.time())
            self.ready.pop(slot, None)
            return True, f'started {label}'

    def stop(self, slot):
        with self.lock:
            cur = self.p.get(slot)
        if cur and cur[0].poll() is None:
            try:
                os.killpg(cur[0].pid, signal.SIGINT)
                cur[0].wait(timeout=8)
            except (ProcessLookupError, subprocess.TimeoutExpired):
                try:
                    os.killpg(cur[0].pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass

    def stop_sim(self):
        self.stop('sim')
        subprocess.run(['bash', str(SCRIPTS / 'stop_all.sh')], cwd=str(WS),
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=30)
        return True, 'all simulation processes stopped'

    def status(self):
        out = {}
        with self.lock:
            for slot, (proc, label, log, t0) in self.p.items():
                if slot == 'sim' and proc.poll() is None and slot not in self.ready:
                    if NODE.snapshot()['state'] is not None:
                        self.ready[slot] = round(time.time() - t0)

                rc = proc.poll()
                out[slot] = {'label': label, 'running': rc is None, 'rc': rc, 'ready_s': self.ready.get(slot),
                             'uptime_s': round(time.time() - t0), 'log': log.name}
        return out

    def tail(self, slot, n=80):
        with self.lock:
            cur = self.p.get(slot)
        if not cur:
            return ''
        try:
            with open(cur[2], 'rb') as f:
                f.seek(0, 2)
                f.seek(max(0, f.tell() - 24000))
                lines = f.read().decode('utf-8', 'replace').splitlines()[-n:]
            return '\n'.join(lines)
        except OSError:
            return ''


def sim_argv(o):
    if o.get('platform') == 'drone':
        cam = {True: 'front', False: 'none'}.get(o.get('camera'), o.get('camera'))
        vehicle = {'down': 'gz_x500_mono_cam_down', 'front': 'gz_x500_mono_cam'}.get(cam, 'gz_x500')
        env = ['env', f'UARC_BACKEND={"yolo" if o.get("backend") == "yolo" else "color"}']
        if o.get('backend') == 'yolo':
            # downward camera: the aerial 3-shape model (trained on auto-labelled drone views)
            for w in (('shapes_down_yolo11n.pt',) if cam == 'down' else ()) + ('shapes_yolo11n.pt',):
                if (WS / 'models' / w).exists():
                    env.append(f'UARC_YOLO={WS / "models" / w}')
                    break
        # the scenario engine (map, add/remove, random worlds) follows the simulation's world
        scen.WORLD = 'default' if cam == 'down' else 'uarc_rover_world'
        return env + ['bash', str(SCRIPTS / 'run_drone_sim.sh'),
                      'headless' if o.get('headless') else 'gui',
                      'mission' if o.get('mission') else 'nomission', vehicle]
    scen.WORLD = 'uarc_rover_world'
    argv = ['bash', str(SCRIPTS / 'run_rover_sim.sh'),
            f'headless:={"true" if o.get("headless") else "false"}',
            f'mission:={"true" if o.get("mission") else "false"}',
            f'backend:={"yolo" if o.get("backend") == "yolo" else "color"}',
            f'localization:={o.get("localization") if o.get("localization") in ("slam", "wheel_odom") else "ground_truth"}',
            f'cameras:={"4" if str(o.get("cameras")) == "4" else "1"}']
    if o.get('backend') == 'yolo':
        # the 3-shape model (cube / cylinder / sphere -> rewards); 360 rig has its own model
        for w in (('shapes360_yolo11n.pt',) if str(o.get('cameras')) == '4' else ()) + ('shapes_yolo11n.pt', 'red_target_yolo11n.pt'):
            if (WS / 'models' / w).exists():
                argv.append(f'yolo_weights:={WS / "models" / w}')
                break
    return argv


BENCH = {'latency', 'rover', 'drone', 'control', 'remote', 'mission', 'reuse', 'detection',
         'trials:rover-mission', 'trials:drone-mission', 'trials:drone-control', 'trials:detection', 'trials:all', 'trials:rover-mission-slam', 'trials:rover-mission-wheel', 'trials:yolo-all'}


def bench_argv(kind, trials):
    if kind.startswith('trials:'):   # self-contained: starts/stops its own simulations
        return ['bash', str(SCRIPTS / 'run_trials.sh'), kind.split(':', 1)[1], str(int(trials))]
    script = (f'bash {SCRIPTS}/run_benchmarks.sh {kind} {int(trials)} && '
              f'python3 {SCRIPTS}/summarize_results.py')
    return ['bash', '-c', script]


def read_results():
    path = WS / 'results' / 'summary.csv'
    if not path.exists():
        return {'rows': [], 'mtime': None}
    with open(path, newline='') as f:
        rows = list(csv.DictReader(f))
    return {'rows': rows, 'mtime': time.strftime('%Y-%m-%d %H:%M', time.localtime(path.stat().st_mtime))}


def read_world_sdf():
    """Static boxes of the rover world, for the top-down map."""
    path = WS / 'src' / 'uarc_simulation' / 'worlds' / 'uarc_rover_world.sdf'
    out = []
    try:
        for m in ET.parse(path).getroot().iter('model'):
            pose, size = m.find('pose'), m.find('.//collision//box/size')
            if pose is None or size is None:
                continue
            x, y = [float(v) for v in pose.text.split()[:2]]
            sx, sy = [float(v) for v in size.text.split()[:2]]
            out.append({'name': m.get('name'), 'x': x, 'y': y, 'sx': sx, 'sy': sy})
    except (OSError, ET.ParseError):
        pass
    return {'boxes': out}


def read_world():
    """Current scenario (static world + objects added at run time)."""
    st = scen.load()
    return {'objects': st['objects'], 'seed': st.get('seed'),
            'boxes': [dict(o, name=o['name']) for o in st['objects']]}


# --------------------------------------------------------------------------- HTTP
NODE: GuiNode = None
PROCS = Procs()


class Handler(BaseHTTPRequestHandler):
    def _mjpeg(self):
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        last = None
        try:
            while True:
                seq, jpg = NODE.frame_jpeg()
                if seq != last or seq == -1:
                    last = seq
                    self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                     + str(len(jpg)).encode() + b'\r\n\r\n' + jpg + b'\r\n')
                time.sleep(0.07 if seq != -1 else 1.0)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def log_message(self, *a):  # keep the terminal quiet
        pass

    def _send(self, code, body, ctype='application/json'):
        data = body if isinstance(body, bytes) else json.dumps(body).encode()
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _ok(self, ok, msg):
        self._send(200, {'ok': bool(ok), 'msg': msg})

    def do_GET(self):
        if self.path in ('/', '/index.html'):
            self._send(200, PAGE.encode(), 'text/html; charset=utf-8')
        elif self.path == '/api/status':
            self._send(200, {'ros': NODE.snapshot(), 'procs': PROCS.status()})
        elif self.path.startswith('/api/log/'):
            self._send(200, {'text': PROCS.tail(self.path.rsplit('/', 1)[-1])})
        elif self.path.startswith('/api/camera.jpg'):
            seq, jpg = NODE.frame_jpeg()
            self.send_response(200)
            self.send_header('Content-Type', 'image/jpeg')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Frame-Seq', str(seq))
            self.send_header('Content-Length', str(len(jpg)))
            self.end_headers()
            self.wfile.write(jpg)
        elif self.path.startswith('/api/camera.mjpg'):
            self._mjpeg()
        elif self.path.startswith('/api/robotmap.png'):
            png, _ = NODE.grid_png('auto')
            self._send(200, png, 'image/png') if png else self._send(404, {'ok': False})
        elif self.path == '/api/robotmap':
            _, info = NODE.grid_png('auto')
            self._send(200, info or {})
        elif self.path == '/api/world':
            self._send(200, read_world())
        elif self.path == '/api/results':
            self._send(200, read_results())
        else:
            self._send(404, {'ok': False, 'msg': 'not found'})

    def do_POST(self):
        n = int(self.headers.get('Content-Length') or 0)
        try:
            body = json.loads(self.rfile.read(n) or b'{}')
        except ValueError:
            return self._ok(False, 'bad json')
        p = self.path
        try:
            if p == '/api/sim/start':
                plat = 'drone' if body.get('platform') == 'drone' else 'rover'
                PROCS.stop('task')
                NODE.forget()
                self._ok(*PROCS.start('sim', f'{plat} simulation', sim_argv(body)))
            elif p == '/api/sim/stop':
                NODE.stop_teleop()
                PROCS.stop('task')
                r = PROCS.stop_sim()
                NODE.forget()
                self._ok(*r)
            elif p == '/api/mode':
                name = str(body.get('mode', '')).upper()
                if name == 'ESTOP':
                    self._ok(*NODE.estop())
                elif name in MODES:
                    self._ok(*NODE.set_mode(name))
                else:
                    self._ok(False, f'unknown mode {name}')
            elif p == '/api/vel':
                NODE.set_velocity(body.get('v', [0, 0, 0, 0]))
                self._ok(True, 'ok')
            elif p == '/api/keepalive':
                NODE.keepalive()
                self._ok(True, 'ok')
            elif p == '/api/teleop/stop':
                NODE.stop_teleop()
                self._ok(True, 'teleop stopped')
            elif p == '/api/goal':
                cmd = {'TAKEOFF': MotionGoal.CMD_TAKEOFF, 'LAND': MotionGoal.CMD_LAND,
                       'STOP': MotionGoal.CMD_STOP}.get(str(body.get('cmd')).upper())
                if cmd is None:
                    return self._ok(False, 'unknown goal')
                NODE.goal(cmd, body.get('z', 2.5))
                self._ok(True, f'{body.get("cmd")} sent')
            elif p == '/api/mission':
                wps = [(float(a), float(b)) for a, b in body.get('waypoints', [])]
                if not wps:
                    return self._ok(False, 'add at least one waypoint')
                self._ok(*NODE.set_mission(wps, body.get('target', ''), body.get('alt', 2.5)))
            elif p == '/api/value':
                if NODE.snapshot()['state'] is None:
                    return self._ok(False, 'no robot yet: start a simulation and wait for HOLD first')
                plat = NODE.snapshot()['state'].get('platform')
                if plat == 'drone' and scen.WORLD != 'default':
                    return self._ok(False, 'drone value missions need the downward camera (Camera: downward)')
                pl = body.get('planner') if body.get('planner') in ('nearest', 'expected') else 'value'
                b = float(body.get('budget', 180))
                # adaptive: survey points from the robot's own map + a closer look at unconfirmed
                # sightings (rover); off = the fixed procedure used by the recorded benchmarks
                ad = 'true' if body.get('adaptive', True) and plat != 'drone' else 'false'
                NODE.vm = None
                self._ok(*PROCS.start('task', f'{plat} value mission ({pl})', ['ros2', 'run', 'uarc_core', 'value_mission',
                    '--ros-args', '-p', f'planner:={pl}', '-p', f'budget_s:={b}', '-p', f'platform:={plat}',
                    '-p', f'adaptive:={ad}',
                    '-p', f'tag:=gui_{plat}_{pl}_{int(time.time())}']))
            elif p == '/api/value/stop':
                PROCS.stop('task')
                NODE.set_mode('HOLD')
                self._ok(True, 'value mission stopped')
            elif p.startswith('/api/scenario/') and NODE.snapshot()['state'] is None:
                self._ok(False, 'start the rover simulation first')
            elif p == '/api/scenario/add':
                o = scen.add(body['kind'], round(float(body['x']), 2), round(float(body['y']), 2))
                self._ok(True, f"added {o['name']} ({o['kind']}, reward {o['reward']})")
            elif p == '/api/scenario/remove':
                n = scen.remove_near(float(body['x']), float(body['y']))
                self._ok(bool(n), f'removed {n}' if n else 'nothing there')
            elif p == '/api/scenario/random':
                st = NODE.snapshot()['state']
                avoid = [(st['x'], st['y'])] if st else []      # never spawn on top of the robot
                task = PROCS.p.get('task')
                if task and task[0].poll() is None:
                    return self._ok(False, 'a value mission is running: press Stop next to it, then build the new world')
                seed, no, nt = int(body.get('seed', 0)), int(body.get('obstacles', 5)), int(body.get('targets', 3))
                objs = scen.random_scenario(seed, no, nt, avoid=avoid)
                NODE.world_changed()                             # new world -> the robot's knowledge starts over
                po = sum(o['kind'] == 'obstacle' for o in objs)
                pt = len(objs) - po
                self._ok(True, f'new world (seed {seed}): {po} obstacles, {pt} targets'
                         + ('' if (po, pt) == (no, nt) else f' (asked for {no} and {nt}: no free room for the rest)'))
            elif p == '/api/scenario/clear':
                scen.clear()
                NODE.world_changed()
                self._ok(True, 'cleared (walls kept)')
            elif p == '/api/robotmap/reset':
                NODE.map_reset.publish(String(data='reset'))
                self._ok(True, 'robot map cleared')
            elif p == '/api/abort':
                self._ok(*NODE.abort())
            elif p == '/api/bench/start':
                kind = str(body.get('kind'))
                if kind not in BENCH:
                    return self._ok(False, 'unknown benchmark')
                self._ok(*PROCS.start('bench', f'benchmark: {kind}', bench_argv(kind, body.get('trials', 10))))
            elif p == '/api/bench/stop':
                PROCS.stop('bench')
                self._ok(True, 'benchmark stopped')
            else:
                self._send(404, {'ok': False, 'msg': 'not found'})
        except Exception as e:  # report, never crash the UI
            self._ok(False, f'{type(e).__name__}: {e}')


def main():
    global NODE
    rclpy.init()
    NODE = GuiNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(NODE)
    threading.Thread(target=ex.spin, daemon=True).start()
    srv = ThreadingHTTPServer(('0.0.0.0', PORT), Handler)
    srv.daemon_threads = True
    print(f'[UARC] Control Center on http://localhost:{PORT}  (Ctrl-C to quit)', flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        NODE.stop_teleop()
        srv.server_close()
        ex.shutdown()
        NODE.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


# --------------------------------------------------------------------------- page
PAGE = r'''<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>UARC Control Center</title>
<style>
:root{--bg:#0e1116;--panel:#161b22;--line:#262d36;--txt:#e6edf3;--mut:#8b96a3;--acc:#4ea1ff;
--ok:#3fb950;--warn:#d29922;--bad:#f85149;--r:10px}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--txt);font:14px/1.45 system-ui,Segoe UI,Roboto,sans-serif}
header{display:flex;align-items:center;gap:14px;padding:12px 20px;border-bottom:1px solid var(--line);position:sticky;top:0;background:var(--bg);z-index:5}
header h1{font-size:16px;margin:0;letter-spacing:.3px}header .tag{color:var(--mut);font-size:12px}
.pill{padding:3px 10px;border-radius:99px;font-size:12px;font-weight:600;border:1px solid var(--line)}
.HOLD{background:#2d333b}.MANUAL{background:#1f3d63}.AUTONOMOUS{background:#1d4428}.ESTOP{background:#5c1a1a;color:#ffb3ad}
nav{margin-left:auto;display:flex;gap:4px}nav button{background:none;border:0;color:var(--mut);padding:7px 12px;border-radius:8px;cursor:pointer;font:inherit}
nav button.on{background:var(--panel);color:var(--txt)}
main{padding:18px 20px;display:grid;gap:16px;grid-template-columns:repeat(12,1fr);max-width:1400px;margin:auto}
.card{background:var(--panel);border:1px solid var(--line);border-radius:var(--r);padding:14px 16px}
.card h2{font-size:13px;text-transform:uppercase;letter-spacing:.6px;color:var(--mut);margin:0 0 10px}
.c4{grid-column:span 4}.c5{grid-column:span 5}.c6{grid-column:span 6}.c7{grid-column:span 7}.c8{grid-column:span 8}.c12{grid-column:span 12}
@media(max-width:1000px){.c4,.c5,.c6,.c7,.c8{grid-column:span 12}}
button.b{background:#21262d;color:var(--txt);border:1px solid var(--line);border-radius:8px;padding:8px 12px;cursor:pointer;font:inherit}
button.b:hover{border-color:var(--acc)}button.p{background:var(--acc);border-color:var(--acc);color:#04121f;font-weight:600}
button.d{background:#3a1d1d;border-color:#6e2b2b}
.row{display:flex;gap:8px;flex-wrap:wrap;align-items:center;margin:6px 0}
label{color:var(--mut);font-size:13px}input,select{background:#0d1117;color:var(--txt);border:1px solid var(--line);border-radius:7px;padding:6px 8px;font:inherit}
.seg{display:inline-flex;border:1px solid var(--line);border-radius:8px;overflow:hidden}.seg button{border:0;border-radius:0;background:#0d1117;color:var(--mut);padding:7px 14px;cursor:pointer;font:inherit}
.seg button.on{background:#21262d;color:var(--txt)}
.estop{width:100%;padding:16px;font-size:18px;font-weight:800;letter-spacing:1px;background:#b62324;color:#fff;border:0;border-radius:10px;cursor:pointer;box-shadow:0 0 0 3px #4a1010 inset}
.estop:active{transform:translateY(1px)}
.modes{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-bottom:10px}
.kv{display:grid;grid-template-columns:auto 1fr;gap:4px 14px}.kv div:nth-child(odd){color:var(--mut)}
.mono{font-family:ui-monospace,Consolas,monospace;font-size:12.5px}
pre{background:#0d1117;border:1px solid var(--line);border-radius:8px;padding:10px;height:260px;overflow:auto;margin:0;white-space:pre-wrap}
.pad{display:grid;grid-template-columns:repeat(3,56px);gap:6px;justify-content:center}.pad button{height:48px;font-size:18px}
.hint{color:var(--mut);font-size:12px}.dot{display:inline-block;width:8px;height:8px;border-radius:50%;margin-right:6px;background:var(--mut)}
.dot.ok{background:var(--ok)}.dot.bad{background:var(--bad)}.dot.warn{background:var(--warn)}
#toast{position:fixed;bottom:18px;left:50%;transform:translateX(-50%);background:#21262d;border:1px solid var(--line);padding:9px 14px;border-radius:9px;opacity:0;transition:.2s;pointer-events:none}
#toast.show{opacity:1}#toast.err{border-color:var(--bad)}
table{width:100%;border-collapse:collapse}th,td{text-align:left;padding:6px 8px;border-bottom:1px solid var(--line)}th{color:var(--mut);font-weight:500;font-size:12px}
td.n{text-align:right;font-variant-numeric:tabular-nums}
.kpis{display:grid;grid-template-columns:repeat(6,1fr);gap:12px}@media(max-width:1000px){.kpis{grid-template-columns:repeat(2,1fr)}}
.kpi{background:#0d1117;border:1px solid var(--line);border-radius:10px;padding:12px}.kpi .v{font-size:22px;font-weight:700}.kpi .l{color:var(--mut);font-size:12px}
.wp{display:flex;gap:6px;align-items:center;margin:4px 0}.wp input{width:80px}
.hide{display:none!important}
button.b:disabled{opacity:.6;cursor:wait}
.legend{display:flex;flex-wrap:wrap;gap:6px 14px;margin-top:8px;font-size:12px;color:var(--mut)}
.legend i{display:inline-block;width:12px;height:12px;margin-right:5px;vertical-align:-2px;border-radius:2px}
.steps{display:flex;gap:6px;flex-wrap:wrap;margin:8px 0 4px}
.steps span{padding:4px 11px;border-radius:99px;border:1px solid var(--line);color:var(--mut);font-size:12px}
.steps span.on{background:#1f3d63;color:var(--txt);border-color:var(--acc);font-weight:600}.steps span.ok{color:var(--ok);border-color:#1d4428}
#guide{grid-column:span 12;background:#132235;border:1px solid #1f3d63;border-radius:var(--r);padding:10px 14px;display:flex;gap:12px;align-items:baseline}
#guide>b{color:var(--acc);white-space:nowrap}
#tip{position:fixed;background:#0d1117;border:1px solid var(--acc);border-radius:8px;padding:7px 10px;font-size:12px;max-width:290px;pointer-events:none;display:none;z-index:9;line-height:1.45}
</style></head><body>
<header><h1>UARC Control Center</h1><span class="tag">simulation</span>
<span id="modePill" class="pill">no stack</span><span id="platPill" class="pill">—</span>
<nav><button class="on" data-tab="ops">Operate</button><button data-tab="bench">Measure</button><button data-tab="res">Results</button></nav></header>

<main id="ops">
 <div id="guide"><b>Next step</b><span id="guideTxt">…</span></div>
 <section class="card c4"><h2>Simulation</h2>
  <div class="row"><span class="seg" id="plat"><button class="on" data-v="rover">Rover</button><button data-v="drone">Drone (PX4)</button></span></div>
  <div class="row"><label title="not needed: camera and maps are in this page; headless starts faster"><input type="checkbox" id="gui"> Gazebo window (slower)</label>
   <label><input type="checkbox" id="mission"> auto-start demo mission</label></div>
  <div class="row"><label>Detector</label><select id="backend"><option value="color">colour (fast, cannot tell shapes: no values)</option><option value="yolo">YOLO11n (trained: cube / cylinder / sphere)</option></select></div>
  <div class="row rover-only"><label>Localization</label><select id="loc"><option value="ground_truth">ground truth (Gazebo)</option><option value="slam">SLAM (lidar, slam_toolbox)</option><option value="wheel_odom">wheel odometry</option></select></div>
  <div class="row rover-only"><label>Cameras</label><select id="cams"><option value="1">1 front (640x480, 60 deg)</option><option value="4">4 = 360 deg (320x240 each, 90 deg)</option></select></div>
  <div class="row drone-only hide"><label>Camera</label><select id="dcam"><option value="down">downward + rover arena (targets, value mission)</option><option value="front">front + red target</option><option value="none">none</option></select></div>
  <div class="row"><button class="b p" onclick="startSim()">Start</button><button class="b d" onclick="post('/api/sim/stop')">Stop all</button></div>
  <div class="row hint"><span class="dot" id="simDot"></span><span id="simTxt">not running</span></div>
 </section>

 <section class="card c4"><h2>Supervisory control</h2>
  <div class="modes"><button class="b" onclick="mode('HOLD')">HOLD</button><button class="b" onclick="mode('MANUAL')">MANUAL</button><button class="b" onclick="mode('AUTONOMOUS')">AUTONOMOUS</button></div>
  <button class="estop" onclick="mode('ESTOP')">E-STOP</button>
  <div class="hint" style="margin-top:8px">Priority: E-STOP &gt; local &gt; remote &gt; AI. Leave E-STOP via HOLD. Hotkey: <b>X</b> = E-STOP.</div>
  <div class="kv" style="margin-top:10px"><div>active source</div><div id="mActive">—</div><div>requested by</div><div id="mSrc">—</div><div>reason</div><div id="mReason">—</div></div>
 </section>

 <section class="card c4"><h2>Manual drive</h2>
  <div class="row"><label><input type="checkbox" id="teleOn" onchange="teleToggle()"> enable keyboard / pad</label></div>
  <div class="pad"><span></span><button class="b" data-k="up">▲</button><span></span><button class="b" data-k="left">◀</button><button class="b" data-k="stop">■</button><button class="b" data-k="right">▶</button><span></span><button class="b" data-k="down">▼</button><span></span></div>
  <div class="row drone-only hide" style="justify-content:center"><button class="b" data-k="ascend">Up</button><button class="b" data-k="descend">Down</button>
   <button class="b" onclick="goal('TAKEOFF')">Take off</button><button class="b" onclick="goal('LAND')">Land</button></div>
  <div class="row"><label>speed</label><input type="range" id="spd" min="0.1" max="1.0" step="0.1" value="0.4"><span id="spdV" class="mono">0.4 m/s</span></div>
  <div class="hint">Arrows / WASD drive, Space stops. Switch to MANUAL first. If this page closes, the 0.5 s link watchdog drops the robot to HOLD.</div>
  <div class="hint mono" id="velTxt"></div>
 </section>

 <section class="card c6"><h2>Camera <span class="hint" id="camHint"></span></h2>
  <div style="background:#0d1117;border:1px solid var(--line);border-radius:8px;overflow:hidden;aspect-ratio:4/3">
   <img id="cam" src="/api/camera.jpg" style="width:100%;height:100%;object-fit:contain;display:block" alt="camera"></div>
  <div class="hint" style="margin-top:6px">Live robot camera. Green boxes are the perception detections. With the 360-degree rig: left, front and right side by side as the robot sees them, back below.</div></section>
 <section class="card c6"><h2>Map (top view) <button class="b" style="float:right;padding:3px 9px;font-size:12px" onclick="trail=[]">clear trail</button><span class="seg" id="mview" style="float:right;margin-right:8px"><button data-v="truth">Truth</button><button data-v="robot">Robot's map</button><button class="on" data-v="both">Both</button></span><button class="b" style="float:right;padding:3px 9px;font-size:12px;margin-right:8px" onclick="post('/api/robotmap/reset')">reset map</button></h2>
  <canvas id="map" style="width:100%;aspect-ratio:4/3;background:#0d1117;border:1px solid var(--line);border-radius:8px;display:block"></canvas>
  <div class="legend"><span><i style="background:#e5484d"></i>real target (number = its value)</span><span><i style="background:#f2c14e"></i>target confirmed by the robot</span><span><i style="background:#3fb950"></i>collected</span>
   <span><i style="border:2px dashed #b8520a;border-radius:50%"></i>possible sighting: not confirmed, the robot ignores it</span><span><i style="background:#3a4350"></i>obstacle</span>
   <span><i style="border:1.5px solid #4ea1ff;border-radius:50%"></i>place the robot looked around from</span><span><i style="background:#3fb950;height:3px;vertical-align:3px"></i>path driven</span></div>
  <div class="hint" style="margin-top:6px">Hover over anything on the map for an explanation. Grid = 1 m. <b>Truth</b> = the real world (the robot does not know it). <b>Robot's map</b> = only what its lidar has seen (green free, white walls / obstacles, dark = never seen). <span id="rmInfo" class="mono"></span></div></section>
 <section class="card c12"><h2>Scenario <span class="hint">pick a tool, then click on the map</span></h2>
  <div class="row"><span class="seg" id="tool"><button class="on" data-v="">none</button><button data-v="obstacle">Obstacle</button><button data-v="cube">Cube · 10</button><button data-v="cylinder">Cylinder · 20</button><button data-v="sphere">Sphere · 50</button><button data-v="erase">Erase</button></span>
   <label>seed</label><input id="seed" value="1" style="width:56px"><label>obstacles</label><input id="nobs" value="5" style="width:44px"><label>targets</label><input id="ntgt" value="3" style="width:44px">
   <button class="b" id="rwBtn" onclick="buildWorld()">Random world</button><button class="b d" onclick="post('/api/scenario/clear').then(newWorld)">Clear all</button><span class="hint" id="scenInfo"></span></div>
  <div class="hint" id="rwHint" style="color:var(--warn)"></div>
  <div class="row"><b style="font-size:13px">Value mission</b><label>planner</label><select id="planner"><option value="value">value-aware</option><option value="expected">expected value (reward x confidence)</option><option value="nearest">nearest-first (baseline)</option></select><label>time budget (s)</label><input id="budget" value="180" style="width:60px"><label title="The robot chooses where to look from its own map and takes a closer look at unconfirmed sightings. Turn off for the fixed procedure used in the recorded benchmarks."><input type="checkbox" id="adaptive" checked> adaptive (for random worlds)</label><button class="b p" onclick="startValue()">Start</button><button class="b d" onclick="post('/api/value/stop')">Stop</button></div>
  <div class="steps" id="vmSteps"></div><div class="hint" id="vmInfo"></div><div class="hint" id="vmWarn" style="color:var(--warn)"></div></section>
 <section class="card c12"><h2>Discoveries <span class="hint">targets the robot found and located (gold on the map). Error = distance to the real object.</span></h2>
  <table id="disc"><tr><td class="hint">nothing found yet: start a value mission or drive the rover around</td></tr></table></section>
 <section class="card c5"><h2>Robot state</h2><div class="kv mono" id="state"><div>—</div><div>no /uarc/robot_state</div></div></section>

 <section class="card c7"><h2>Mission</h2>
  <div id="wps"></div>
  <div class="row"><button class="b" onclick="addWp()">+ waypoint</button><button class="b" onclick="presetWps()">demo route</button>
   <label>target</label><input id="target" value="red_target" style="width:120px"><label>altitude</label><input id="alt" value="2.5" style="width:60px"></div>
  <div class="row"><button class="b p" onclick="sendMission()">Send mission</button><button class="b d" onclick="post('/api/abort')">Abort</button>
   <span class="hint">Mission goals only move the robot in AUTONOMOUS.</span></div>
  <div class="kv mono" id="mission" style="margin-top:6px"></div>
 </section>

 <section class="card c5"><h2>Perception</h2><div class="kv mono" id="det"><div>—</div><div>no detections</div></div></section>
 <section class="card c7"><h2>Simulation log</h2><pre class="mono" id="simLog"></pre></section>
</main>

<main id="bench" class="hide">
 <section class="card c5"><h2>Run a measurement</h2>
  <div class="row"><select id="bkind">
   <option value="latency">ROS 2 latency (no simulator)</option>
   <option value="rover">Rover: command + perception + resources</option>
   <option value="drone">Drone: command + perception + resources</option>
   <option value="control">Safety: E-STOP + override + remote link</option>
   <option value="remote">Remote link sweep only</option>
   <option value="mission">One mission trial (logged)</option>
   <option value="reuse">Software reuse (SLOC)</option>
   <option value="detection">AI: detection accuracy (rover sim running)</option>
   <optgroup label="Repeated trials (restarts the simulation itself)">
   <option value="trials:detection">AI detection accuracy (fresh rover sim)</option>
   <option value="trials:rover-mission">Rover missions x N</option>
   <option value="trials:drone-mission">Drone missions x N</option>
   <option value="trials:drone-control">Drone E-STOP + override x N</option>
   <option value="trials:rover-mission-slam">Rover missions with SLAM x N</option>
   <option value="trials:rover-mission-wheel">Rover missions with wheel odometry x N</option>
   <option value="trials:yolo-all">Train YOLO on red target (dataset + training + accuracy)</option>
   <option value="trials:all">All of the above (about 1 hour)</option></optgroup></select>
   <label>trials</label><input id="btrials" value="20" style="width:60px"></div>
  <div class="row"><button class="b p" onclick="startBench()">Run</button><button class="b d" onclick="post('/api/bench/stop')">Stop</button></div>
  <div class="hint">Rover/drone/control need the matching simulation running (start it headless in Operate). Results are summarised automatically into results/summary.csv.</div>
  <div class="row hint"><span class="dot" id="benchDot"></span><span id="benchTxt">idle</span></div>
 </section>
 <section class="card c7"><h2>Benchmark log</h2><pre class="mono" id="benchLog"></pre></section>
</main>

<main id="res" class="hide">
 <section class="card c12"><h2>Headline results <span class="hint" id="resTime"></span></h2><div class="kpis" id="kpis"></div></section>
 <section class="card c12" id="resGroups"></section>
</main>
<div id="toast"></div><div id="tip"></div>

<script>
const $=s=>document.querySelector(s), $$=s=>[...document.querySelectorAll(s)];
let platform='rover', tele=false, vel=[0,0,0,0], hb=null;
function toast(m,err){const t=$('#toast');t.textContent=m;t.className='show'+(err?' err':'');clearTimeout(t._h);t._h=setTimeout(()=>t.className='',2600)}
async function post(url,body){try{const r=await fetch(url,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body||{})});const j=await r.json();if(url!=='/api/vel'&&url!=='/api/keepalive')toast(j.msg,!j.ok);return j}catch(e){toast('UI server not reachable',true)}}
$$('nav button').forEach(b=>b.onclick=()=>{$$('nav button').forEach(x=>x.classList.toggle('on',x===b));['ops','bench','res'].forEach(id=>$('#'+id).classList.toggle('hide',id!==b.dataset.tab));if(b.dataset.tab==='res')loadResults()});
$$('#plat button').forEach(b=>b.onclick=()=>{platform=b.dataset.v;$$('#plat button').forEach(x=>x.classList.toggle('on',x===b));showPlat(platform)});
function showPlat(p){$$('.drone-only').forEach(e=>e.classList.toggle('hide',p!=='drone'));$$('.rover-only').forEach(e=>e.classList.toggle('hide',p!=='rover'))}
function startSim(){trail=[];lastPos=null;SEEN=new Set();post('/api/sim/start',{platform,headless:!$('#gui').checked,mission:$('#mission').checked,backend:$('#backend').value,localization:$('#loc').value,cameras:$('#cams').value,camera:$('#dcam').value})}
function mode(m){if(m!=='MANUAL'){setVel([0,0,0,0])}post('/api/mode',{mode:m})}
function goal(c){post('/api/goal',{cmd:c,z:parseFloat($('#alt').value)||2.5})}
// ---- teleop
$('#spd').oninput=()=>$('#spdV').textContent=$('#spd').value+' m/s';
function teleToggle(){tele=$('#teleOn').checked;if(tele){hb=setInterval(()=>post('/api/vel',{v:vel}),200)}else{clearInterval(hb);vel=[0,0,0,0];post('/api/teleop/stop')}showVel()}
function setVel(v){vel=v;if(tele)post('/api/vel',{v:vel});showVel()}
function showVel(){$('#velTxt').textContent=tele?`vx ${vel[0].toFixed(2)}  vy ${vel[1].toFixed(2)}  vz ${vel[2].toFixed(2)}  wz ${vel[3].toFixed(2)}`:''}
function act(k){const s=parseFloat($('#spd').value),w=Math.min(1,s*2);
 const v={up:[s,0,vel[2],0],down:[-s,0,vel[2],0],left:[vel[0],0,vel[2],w],right:[vel[0],0,vel[2],-w],stop:[0,0,0,0],ascend:[vel[0],0,0.5,vel[3]],descend:[vel[0],0,-0.5,vel[3]]}[k];
 if(k==='left'||k==='right'){if(Math.abs(vel[3]-v[3])<1e-6)v[3]=0}if(v)setVel(v)}
$$('[data-k]').forEach(b=>b.addEventListener('click',()=>{if(!tele){toast('enable Manual drive first',true);return}act(b.dataset.k)}));
document.addEventListener('keydown',e=>{if(e.target.tagName==='INPUT'||e.target.tagName==='SELECT')return;
 if(e.key==='x'||e.key==='X'||e.key==='ء'){mode('ESTOP');return}
 if(!tele)return;const m={ArrowUp:'up',w:'up',ArrowDown:'down',s:'down',ArrowLeft:'left',a:'left',ArrowRight:'right',d:'right',' ':'stop',i:'ascend',k:'descend'}[e.key];
 if(m){e.preventDefault();act(m)}});
// ---- mission
function wpRow(x,y){const d=document.createElement('div');d.className='wp';d.innerHTML=`<label>x</label><input value="${x}"><label>y</label><input value="${y}"><button class="b" onclick="this.parentNode.remove()">✕</button>`;$('#wps').appendChild(d)}
function addWp(){wpRow(0,0)}function presetWps(){$('#wps').innerHTML='';platform==='drone'?(wpRow(3.5,0),wpRow(6.5,4.5)):(wpRow(3.5,0),wpRow(5.5,3.5))}
function sendMission(){const w=$$('#wps .wp').map(r=>[...r.querySelectorAll('input')].map(i=>parseFloat(i.value)));post('/api/mission',{waypoints:w,target:$('#target').value,alt:parseFloat($('#alt').value)||2.5})}
presetWps();
// ---- bench
function startBench(){post('/api/bench/start',{kind:$('#bkind').value,trials:parseInt($('#btrials').value)||10})}
// ---- polling
const f=(v,d=2)=>v==null?'—':(typeof v==='number'?v.toFixed(d):v);
function kv(el,pairs){el.innerHTML=pairs.map(([k,v])=>`<div>${k}</div><div>${v}</div>`).join('')}
async function poll(){let j;try{j=await (await fetch('/api/status')).json()}catch(e){$('#modePill').textContent='UI offline';return}
 const r=j.ros,m=r.mode,s=r.state;guide(j);
 $('#modePill').textContent=m?m.mode:'no stack';$('#modePill').className='pill '+(m?m.mode:'');
 $('#platPill').textContent=s?s.platform:'—';
 if(m){$('#mActive').textContent=m.active+(m.mode==='MANUAL'?(m.link_ok?'  (link ok)':'  (link lost)'):'');$('#mSrc').textContent=m.source;$('#mReason').textContent=m.reason||'—'}
 if(s)kv($('#state'),[['status',s.status],['armed / airborne',`${s.armed} / ${s.airborne}`],['position (m)',`${f(s.x)}, ${f(s.y)}, ${f(s.z)}`],['yaw',f(s.yaw_deg,1)+'°'],['speed',f(s.speed)+' m/s'],['nearest obstacle',s.obstacle==null?'—':f(s.obstacle)+' m'],['detail',s.detail||'—']]);
 else kv($('#state'),[['—','no /uarc/robot_state']]);
 const ms=r.mission;kv($('#mission'),ms?Object.entries(ms).slice(0,8).map(([k,v])=>[k,typeof v==='object'?JSON.stringify(v):v]):[]);
 const d=r.det;kv($('#det'),d?[['backend',d.backend],['processing',f(d.processing_ms)+' ms'],['rate',d.rate_hz+' Hz'],['objects',d.items.length?d.items.map(i=>`${i.label} ${i.conf} @ ${i.bearing_deg}°`).join('<br>'):'none']]:[['—','no detections']]);
 const sim=j.procs.sim,b=j.procs.bench;
 $('#simDot').className='dot '+(sim?(sim.running?'ok':(sim.rc?'bad':'')):'');$('#simTxt').textContent=sim?(sim.running?(sim.ready_s!=null?`${sim.label} ready (started in ${sim.ready_s}s) · up ${sim.uptime_s}s`:`starting ${sim.label}… ${sim.uptime_s}s (Gazebo, bridge, then the robot stack)`):`${sim.label} exited (code ${sim.rc})`):'not running';
 $('#benchDot').className='dot '+(b?(b.running?'warn':(b.rc?'bad':'ok')):'');$('#benchTxt').textContent=b?(b.running?`${b.label} running · ${b.uptime_s}s`:`${b.label} finished (code ${b.rc})`):'idle';
 if(!$('#ops').classList.contains('hide')){const t=(await (await fetch('/api/log/sim')).json()).text;const p=$('#simLog'),bot=p.scrollTop+p.clientHeight>=p.scrollHeight-20;p.textContent=t;if(bot)p.scrollTop=p.scrollHeight}
 if(!$('#bench').classList.contains('hide')){const t=(await (await fetch('/api/log/bench')).json()).text;const p=$('#benchLog');p.textContent=t;p.scrollTop=p.scrollHeight}}
function guide(j){const s=j.ros.state,sim=j.procs.sim,task=j.procs.task,vm=j.ros.vm,m=j.ros.mode;let t;
 if(!s)t=sim&&sim.running?'The simulation is starting… wait until the robot answers (about a minute).':'Press <b>Start</b> in Simulation. For value missions choose Detector = YOLO: it knows cube / cylinder / sphere, so targets get their real values.';
 else if(m&&m.mode==='ESTOP')t='E-STOP is active. Press <b>HOLD</b> to release it.';
 else if(task&&task.running)t='Value mission running: follow the steps under Scenario. <b>Stop</b> there or <b>E-STOP</b> interrupts it.';
 else if(!(world.objects||[]).some(o=>o.reward>0))t='This world has no targets. Press <b>Random world</b>, or pick a shape under Scenario and click on the map.';
 else if(vm&&vm.phase==='done')t='Mission finished: the summary is under Scenario, details in Discoveries. For a new test change the seed, press <b>Random world</b>, then <b>Start</b> the value mission again.';
 else t='Ready. Optional: <b>Random world</b> builds a new arena. Then press <b>Start</b> next to Value mission and watch the map.';
 $('#guideTxt').innerHTML=t}
function startValue(){if(!MAPST||!MAPST.state){toast('start a simulation first and wait until the robot answers',true);return}
 post('/api/value',{planner:$('#planner').value,budget:+$('#budget').value,adaptive:$('#adaptive').checked})}
function renderVm(j){const vm=j.ros.vm,task=j.procs.task,run=task&&task.running,cands=(j.ros.cands||[]).filter(c=>c.hits>=3&&!(j.ros.targets||[]).some(t=>Math.hypot(t.x-c.x,t.y-c.y)<0.6)).length,det=j.ros.det;
 $('#vmWarn').textContent=det&&det.backend==='color'?'Colour detector: it sees "something red" but not the shape, so targets show "value ?" and each counts as 10 pts. Start the simulation with Detector = YOLO to get 10 / 20 / 50.':'';
 if(!vm){$('#vmSteps').innerHTML='';$('#vmInfo').textContent=run?'starting…':'';return}
 const ph=['explore','investigate','collect','done'],names={explore:'1 Explore',investigate:'2 Check sightings',collect:vm.adaptive?'3 Collect':'2 Collect',done:'Done'},k=ph.indexOf(vm.phase);
 $('#vmSteps').innerHTML=ph.filter(p=>p!=='investigate'||vm.adaptive).map(p=>`<span class="${p===vm.phase?'on':(ph.indexOf(p)<k?'ok':'')}">${names[p]}</span>`).join('');
 const nf=(vm.targets||[]).length,got=(vm.collected||[]).length,tot=(world.objects||[]).filter(o=>o.reward>0),sum=tot.reduce((a,o)=>a+o.reward,0),pl=n=>n===1?'':'s';
 let why={explore:`Driving to survey points and turning around to look. ${nf} target${pl(nf)} confirmed so far, ${cands} possible sighting${pl(cands)}.`,
  investigate:`Taking a closer look at a possible sighting, to confirm it or drop it. ${nf} confirmed, ${cands} still unsure.`,
  collect:`Driving to the confirmed targets: ${got} of ${(vm.plan||[]).length} planned collected. Unconfirmed sightings are not visited.`,
  done:`Finished in ${vm.time_s}s: collected ${got} of ${nf} confirmed target${pl(nf)}`+(vm.reward_collected!=null?` = ${vm.reward_collected} pts`:'')+(tot.length?`. This world has ${tot.length} real target${pl(tot.length)} worth ${sum} pts`+(nf<tot.length?`; ${tot.length-nf} never confirmed (seen too few times, or not at all).`:'.'):'.')}[vm.phase]||vm.phase;
 if(!run&&vm.phase!=='done')why='Stopped before finishing.';
 $('#vmInfo').textContent=`${vm.planner} planner · ${Math.round(vm.elapsed)} of ${vm.budget} s used · `+why}
setInterval(poll,500);poll();
// ---- results
const CATS=[['Code reusability',g=>g.startsWith('Software reuse')],['Latency',g=>g.startsWith('ROS 2 latency')||g.startsWith('Command response')],
 ['CPU & RAM',g=>g.startsWith('Resources')],['Task success',g=>g.startsWith('Missions')],['Safety evaluation',g=>g.startsWith('Supervisory control')],
 ['AI performance',g=>g.startsWith('Perception')||g.startsWith('Detection')],['Localization (SLAM vs wheel odometry)',g=>g.startsWith('Localization')]];
function num(v){const x=parseFloat(v);return isNaN(x)?'':(Math.abs(x)>=100?x.toFixed(0):Math.abs(x)>=10?x.toFixed(1):x.toFixed(3))}
async function loadResults(){const j=await (await fetch('/api/results')).json(),rows=j.rows;$('#resTime').textContent=j.mtime?'· summary.csv updated '+j.mtime:'· no summary.csv yet';
 const pick=(g,m)=>rows.find(r=>r.group.startsWith(g)&&r.metric.startsWith(m));
 const k=[['reuse rover / drone',()=>{const a=pick('Software reuse (SLOC) [with','rover'),b=pick('Software reuse (SLOC) [with','drone');return a&&b?`${(a.mean*100).toFixed(1)}% / ${(b.mean*100).toFixed(1)}%`:'—'}],
  ['ROS 2 latency 64 B p95',()=>{const a=pick('ROS 2 latency','64 B');return a?num(a.p95)+' ms':'—'}],
  ['E-STOP → rover stop',()=>{const a=rows.find(r=>r.group.includes('[rover] estop')&&r.metric.includes('vehicle response'));return a?num(a.mean)+' ms':'—'}],
  ['mission success',()=>{const a=rows.filter(r=>r.group.startsWith('Missions')&&r.metric==='success rate');return a.length?a.map(r=>`${r.group.match(/\((.*)\)/)[1]} ${Math.round(r.mean*100)}%`).join(' · '):'—'}],
  ['safety violations',()=>{const a=rows.filter(r=>r.metric.startsWith('violations'));return a.length?a.reduce((s,r)=>s+parseFloat(r.mean)*parseFloat(r.n),0)+' / '+a.reduce((s,r)=>s+parseInt(r.n),0)+' trials':'—'}],
  ['YOLO GPU-320 / colour',()=>{const a=rows.find(r=>r.group.includes('cuda:0/320')&&r.metric==='detector processing'),b=rows.find(r=>r.group.includes('[color]')&&r.metric==='detector processing');return a&&b?`${num(a.mean)} / ${num(b.mean)} ms`:'—'}]];
 $('#kpis').innerHTML=k.map(([l,fn])=>`<div class="kpi"><div class="v">${fn()}</div><div class="l">${l}</div></div>`).join('');
 $('#resGroups').innerHTML=CATS.map(([name,test])=>{const rs=rows.filter(r=>test(r.group));if(!rs.length)return`<h2>${name}</h2><p class="hint">not measured yet</p>`;
  return `<h2 style="margin-top:14px">${name}</h2><table><tr><th>group</th><th>metric</th><th>unit</th><th class="n">n</th><th class="n">mean</th><th class="n">p95</th><th class="n">max</th></tr>`+
   rs.map(r=>`<tr><td>${r.group}</td><td>${r.metric}</td><td>${r.unit}</td><td class="n">${r.n}</td><td class="n">${num(r.mean)}</td><td class="n">${num(r.p95)}</td><td class="n">${num(r.max)}</td></tr>`).join('')+'</table>'}).join('')}
// ---- map
let world={objects:[]},trail=[],lastPos=null,MAPT=null,tool='';
function newWorld(){trail=[];lastPos=null;SEEN=new Set();return loadWorld()}
let REQ=null,DIRTY=false;const rwIn=()=>({seed:+$('#seed').value,o:+$('#nobs').value,t:+$('#ntgt').value});
async function buildWorld(){const b=$('#rwBtn');if(b.disabled)return;b.disabled=true;b.textContent='Building…';const t0=Date.now(),iv=setInterval(()=>{b.textContent=`Building… ${Math.round((Date.now()-t0)/1000)} s`},500);
 try{const j=await post('/api/scenario/random',{seed:rwIn().seed,obstacles:rwIn().o,targets:rwIn().t});if(j&&j.ok){REQ=rwIn();DIRTY=false}await newWorld()}finally{clearInterval(iv);b.disabled=false;b.textContent='Random world';pend()}}
function pend(){const t=(world.objects||[]),cur=REQ||{seed:world.seed,o:t.filter(o=>o.kind==='obstacle').length,t:t.filter(o=>o.reward>0).length},i=rwIn(),d=DIRTY&&(i.seed!==cur.seed||i.o!==cur.o||i.t!==cur.t),b=$('#rwBtn');
 if(b.disabled)return;b.classList.toggle('p',d);$('#rwHint').textContent=d?'These numbers are not applied yet: press Random world to build this world (Start only runs the mission in the world shown on the map).':''}
['#seed','#nobs','#ntgt'].forEach(q=>$(q).addEventListener('input',()=>{DIRTY=true;pend()}));
function loadWorld(){return fetch('/api/world').then(r=>r.json()).then(w=>{world=w;const t=w.objects.filter(o=>o.reward>0);$('#scenInfo').textContent=`${w.objects.filter(o=>o.kind==='obstacle').length} obstacles · ${t.length} targets · total reward ${t.reduce((a,o)=>a+o.reward,0)}`+(w.seed!=null?` · seed ${w.seed}`:'');pend()})}
loadWorld();setInterval(loadWorld,3000);
$$('#tool button').forEach(b=>b.onclick=()=>{tool=b.dataset.v;$$('#tool button').forEach(x=>x.classList.toggle('on',x===b));$('#map').style.cursor=tool?'crosshair':''});
$('#map').addEventListener('click',e=>{if(!tool||!MAPT)return;const r=$('#map').getBoundingClientRect();const[x,y]=MAPT(e.clientX-r.left,e.clientY-r.top);
 (tool==='erase'?post('/api/scenario/remove',{x,y}):post('/api/scenario/add',{kind:tool,x,y})).then(loadWorld)});
function drawMap(st){const c=$('#map');if(!c||c.offsetParent===null)return;const W=c.clientWidth,H=c.clientHeight,dpr=window.devicePixelRatio||1;
 if(c.width!==W*dpr){c.width=W*dpr;c.height=H*dpr}const g=c.getContext('2d');g.setTransform(dpr,0,0,dpr,0,0);g.clearRect(0,0,W,H);
 const plat=st?st.platform:platform, X0=-1.5,X1=9,Y0=-3.8,Y1=7;const s=Math.min(W/(X1-X0),H/(Y1-Y0)),ox=(W-(X1-X0)*s)/2,oy=(H-(Y1-Y0)*s)/2;
 const P=(x,y)=>[ox+(x-X0)*s,H-oy-(y-Y0)*s];MAPT=(u,v)=>[X0+(u-ox)/s,Y0+(H-oy-v)/s];
 g.strokeStyle='#1b222b';g.lineWidth=1;for(let x=Math.ceil(X0);x<=X1;x++){const[a,b]=P(x,Y0),[,d]=P(x,Y1);g.beginPath();g.moveTo(a,b);g.lineTo(a,d);g.stroke()}
 for(let y=Math.ceil(Y0);y<=Y1;y++){const[a,b]=P(X0,y),[e]=P(X1,y);g.beginPath();g.moveTo(a,b);g.lineTo(e,b);g.stroke()}
 g.strokeStyle='#33404d';g.beginPath();let[a,b]=P(0,Y0),[,d]=P(0,Y1);g.moveTo(a,b);g.lineTo(a,d);[a,b]=P(X0,0);let[e]=P(X1,0);g.moveTo(a,b);g.lineTo(e,b);g.stroke();
 if(RMIMG&&RMINFO&&MVIEW!=='truth'){const[a1,b1]=P(RMINFO.x0,RMINFO.y0+RMINFO.h*RMINFO.res),[a2,b2]=P(RMINFO.x0+RMINFO.w*RMINFO.res,RMINFO.y0);
  g.imageSmoothingEnabled=false;g.drawImage(RMIMG,a1,b1,a2-a1,b2-b1)}
 for(const o of (MVIEW==='robot'?[]:(world.objects||[]))){const tgt=o.reward>0;if(plat==='drone'&&!tgt)continue;const[cx,cy]=P(o.x,o.y);
  if(!tgt){const[x1,y1]=P(o.x-o.sx/2,o.y+o.sy/2);g.fillStyle=o.kind==='wall'?'#2a323c':'#3a4350';g.fillRect(x1,y1,o.sx*s,o.sy*s);continue}
  const r=Math.max(4,o.sx/2*s);g.fillStyle='#e5484d';g.strokeStyle='#ffb3ad';g.lineWidth=2;
  if(o.kind==='cube'){g.fillRect(cx-r,cy-r,2*r,2*r)}else if(o.kind==='cylinder'){g.beginPath();g.arc(cx,cy,r,0,7);g.fill();g.beginPath();g.arc(cx,cy,r*0.55,0,7);g.stroke()}
  else{g.beginPath();g.arc(cx,cy,r,0,7);g.fill();g.fillStyle='#ffe08a';g.beginPath();g.arc(cx-r*0.35,cy-r*0.35,r*0.25,0,7);g.fill()}
  g.lineWidth=1;g.fillStyle='#e6edf3';g.font='bold 11px system-ui';g.fillText(o.reward,cx+r+3,cy-r)}
 const wps=$$('#wps .wp').map(r=>[...r.querySelectorAll('input')].map(i=>parseFloat(i.value)));
 g.strokeStyle='#4ea1ff';g.setLineDash([4,4]);g.beginPath();wps.forEach(([x,y],i)=>{const[u,v]=P(x,y);i?g.lineTo(u,v):g.moveTo(u,v)});g.stroke();g.setLineDash([]);
 wps.forEach(([x,y],i)=>{const[u,v]=P(x,y);g.fillStyle='#4ea1ff';g.beginPath();g.arc(u,v,5,0,7);g.fill();g.fillStyle='#04121f';g.font='bold 9px system-ui';g.fillText(i+1,u-2.5,v+3)});
 const est=(MAPST&&MAPST.targets)||[];const vm=MAPST&&MAPST.vm;
 if(vm&&vm.plan&&vm.found&&st){g.strokeStyle='#d29922';g.setLineDash([2,4]);g.beginPath();let[u0,v0]=P(st.x,st.y);g.moveTo(u0,v0);vm.plan.forEach(id=>{const t=vm.found.find(f=>f.id===id);if(t){const[u,v]=P(t.x,t.y);g.lineTo(u,v)}});g.stroke();g.setLineDash([])}
 HOT=[];const chk=vm&&vm.phase==='investigate'&&vm.checking;
 for(const o of (MVIEW==='robot'?[]:(world.objects||[]))){if(o.kind==='wall'||(plat==='drone'&&!(o.reward>0)))continue;const[u,v]=P(o.x,o.y);
  HOT.push([u,v,Math.max(10,o.sx/2*s),o.reward>0?`<b>Real ${o.kind}, worth ${o.reward} pts</b> (ground truth)<br>The robot does not know it is here until its camera has confirmed it.`:'<b>Obstacle</b> (ground truth)'])}
 for(const p of ((vm&&vm.views)||[])){const[u,v]=P(p[0],p[1]);g.strokeStyle='#4ea1ff';g.lineWidth=1.5;g.beginPath();g.arc(u,v,5,0,7);g.stroke();g.lineWidth=1;
  HOT.push([u,v,9,'<b>Survey point</b><br>The robot stopped here and turned around to look for targets.'])}
 for(const c of ((MAPST&&MAPST.cands)||[])){if(c.hits<3||est.some(t=>Math.hypot(t.x-c.x,t.y-c.y)<0.6))continue;const[u,v]=P(c.x,c.y),hot=chk&&chk.id===c.id;g.strokeStyle=hot?'#f2c14e':'#8a3c00';g.lineWidth=2;g.setLineDash([4,3]);g.beginPath();g.arc(u,v,hot?11:7,0,7);g.stroke();g.setLineDash([]);g.lineWidth=1;
  HOT.push([u,v,10,`<b>Possible sighting, not a target</b><br>The camera saw something red here ${c.hits}× from ${c.views} place${c.views>1?'s':''}. It only counts after ${NEED_HITS}× from ${NEED_VIEWS} places, so the robot does not drive to it.<br>`+(hot?'The robot is taking a closer look right now.':'Far or half-hidden objects are often placed wrongly: the lidar measures a wall or an obstacle instead of the object.')])}
 for(const t of est){const[u,v]=P(t.x,t.y);const got=vm&&vm.collected&&vm.collected.includes(t.id);const col=got?'#3fb950':'#f2c14e';const r=9;
  g.fillStyle=col;g.strokeStyle='#1b1400';g.lineWidth=1.5;
  if(t.label==='cube'){g.fillRect(u-r,v-r,2*r,2*r);g.strokeRect(u-r,v-r,2*r,2*r)}else if(t.label==='cylinder'){g.beginPath();g.arc(u,v,r,0,7);g.fill();g.stroke();g.beginPath();g.arc(u,v,r*.5,0,7);g.stroke()}
  else if(t.label==='sphere'){g.beginPath();g.arc(u,v,r,0,7);g.fill();g.stroke();g.fillStyle='#fff8';g.beginPath();g.arc(u-3,v-3,2.5,0,7);g.fill()}
  else{g.beginPath();g.moveTo(u,v-r);g.lineTo(u+r,v);g.lineTo(u,v+r);g.lineTo(u-r,v);g.closePath();g.fill();g.stroke()}
  const tag=got?'✓ collected'+(t.reward!=null?' +'+t.reward:''):(t.reward!=null?t.reward+' pts':'target · value ?');
  HOT.push([u,v,13,`<b>Target confirmed by the robot</b> (${t.label==='red_target'?'red object, shape unknown':t.label})<br>seen ${t.hits}× from ${t.views||1} places · `+(t.reward!=null?`worth ${t.reward} pts`:'value unknown: the colour detector cannot tell the shape, so the planner counts it as 10 pts')+(got?'<br>✓ collected':'')]);g.font='bold 11px system-ui';const w=g.measureText(tag).width+8;
  g.fillStyle='#000a';g.fillRect(u+r+3,v-8,w,16);g.fillStyle=col;g.fillText(tag,u+r+7,v+4)}
 if(trail.length>1){g.strokeStyle='#3fb950';g.lineWidth=2;g.beginPath();trail.forEach(([x,y],i)=>{const[u,v]=P(x,y);i?g.lineTo(u,v):g.moveTo(u,v)});g.stroke();g.lineWidth=1}
 if(st){const[u,v]=P(st.x,st.y),yw=st.yaw_deg*Math.PI/180,f=0.5236,R=2.2*s;
  g.fillStyle='rgba(78,161,255,.13)';g.beginPath();g.moveTo(u,v);g.arc(u,v,R,-yw-f,-yw+f);g.closePath();g.fill();
  g.save();g.translate(u,v);g.rotate(-yw);g.fillStyle=st.airborne?'#d29922':'#e6edf3';g.beginPath();g.moveTo(12,0);g.lineTo(-8,7);g.lineTo(-4,0);g.lineTo(-8,-7);g.closePath();g.fill();g.restore();
  g.fillStyle='#8b96a3';g.font='11px ui-monospace,Consolas';g.fillText(`${st.x.toFixed(2)}, ${st.y.toFixed(2)}${plat==='drone'?'  z '+st.z.toFixed(1)+' m':''}`,u+12,v-10)}}
let MAPST=null,MVIEW='both',RMIMG=null,RMINFO=null,SEEN=new Set(),HOT=[];const NEED_HITS=20,NEED_VIEWS=2;   // target_mapper min_hits / min_views
$('#map').addEventListener('mousemove',e=>{const r=$('#map').getBoundingClientRect(),x=e.clientX-r.left,y=e.clientY-r.top,t=$('#tip');let best=null,bd=1;
 for(const h of HOT){const d=Math.hypot(h[0]-x,h[1]-y)/h[2];if(d<=bd){bd=d;best=h}}
 if(best&&!tool){t.innerHTML=best[3];t.style.display='block';t.style.left=Math.min(window.innerWidth-305,e.clientX+14)+'px';t.style.top=(e.clientY+16)+'px'}else t.style.display='none'});
$('#map').addEventListener('mouseleave',()=>{$('#tip').style.display='none'});
function renderDisc(ds){if(!ds||!ds.length){return}
 const name={cube:'cube',cylinder:'cylinder',sphere:'sphere',red_target:'red object (shape unknown)'};
 $('#disc').innerHTML='<tr><th>#</th><th>found at</th><th>what</th><th class="n">value</th><th>where (m)</th><th class="n">seen</th><th>check vs truth</th></tr>'+
  ds.map((d,i)=>`<tr><td>${i+1}</td><td>${new Date(d.t*1000).toLocaleTimeString()}</td><td>${name[d.label]||d.label}</td><td class="n">${d.reward!=null?d.reward:'?'}</td>`+
  `<td class="mono">${d.x.toFixed(2)}, ${d.y.toFixed(2)}</td><td class="n">${d.hits}× / ${d.views||1} places</td>`+
  `<td>${d.real?`<span style="color:var(--ok)">real ${d.true_kind}${d.true_kind===d.label?'':' (class wrong!)'} · ${Math.round(d.err_m*100)} cm off</span>`:'<span style="color:var(--bad)">no real object here (false target)</span>'}</td></tr>`).join('');
 for(const d of ds){if(!SEEN.has(d.id)){SEEN.add(d.id);toast(`🎯 found ${name[d.label]||d.label}${d.reward!=null?' · '+d.reward+' pts':''}`)}}}
$$('#mview button').forEach(b=>b.onclick=()=>{MVIEW=b.dataset.v;$$('#mview button').forEach(x=>x.classList.toggle('on',x===b))});
async function loadRobotMap(){try{const i=await (await fetch('/api/robotmap')).json();if(!i||!i.w){RMINFO=null;$('#rmInfo').textContent='';return}
 const im=new Image();im.onload=()=>{RMIMG=im;RMINFO=i};im.src='/api/robotmap.png?'+Date.now();
 $('#rmInfo').textContent=` · robot map: ${i.source==='slam'?'SLAM (slam_toolbox)':'lidar mapper'}, ${i.known}% of the area explored`}catch(e){}}
setInterval(loadRobotMap,1000);async function mapTick(){try{const j=await (await fetch('/api/status')).json();const st=j.ros.state;MAPST=j.ros;
 renderDisc(j.ros.discoveries);if(j.ros.discoveries&&!j.ros.discoveries.length){SEEN=new Set()}
 renderVm(j);
 if(st){if(lastPos&&Math.hypot(st.x-lastPos[0],st.y-lastPos[1])>2.5)trail=[];if(!lastPos||Math.hypot(st.x-lastPos[0],st.y-lastPos[1])>0.03){trail.push([st.x,st.y]);if(trail.length>3000)trail.shift();lastPos=[st.x,st.y]}}
 drawMap(st)}catch(e){}}
setInterval(mapTick,200);window.addEventListener('resize',()=>drawMap(null));
// camera: fetch one frame at a time (recovers by itself after a server restart or a sim restart)
let camN=0,camT0=performance.now(),camLast=-2,camSame=0;
async function camLoop(){try{const r=await fetch('/api/camera.jpg?'+Date.now(),{cache:'no-store'});const seq=+r.headers.get('X-Frame-Seq');
 const b=await r.blob();const u=URL.createObjectURL(b);const im=$('#cam');const old=im.src;im.src=u;if(old.startsWith('blob:'))URL.revokeObjectURL(old);
 if(seq===camLast&&seq!==-1)camSame++;else{camSame=0;if(seq!==-1)camN++}camLast=seq;
 const dt=(performance.now()-camT0)/1000;if(dt>2){$('#camHint').textContent=seq===-1?'· no camera (simulation not running)':camSame>15?'· frozen: no new frames':`· live ${(camN/dt).toFixed(1)} fps`;camN=0;camT0=performance.now()}
 setTimeout(camLoop,seq===-1?1000:70)}catch(e){$('#camHint').textContent='· UI server not reachable, retrying';setTimeout(camLoop,1500)}}
camLoop();
</script></body></html>'''

if __name__ == '__main__':
    main()
