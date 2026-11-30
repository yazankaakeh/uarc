"""Auto-labelled aerial dataset (SIMULATION, drone with downward camera x500_mono_cam_down).

Same idea as scene_eval mode:=dataset for the rover, other camera geometry: for every seed a random
world is spawned (scenario engine, PX4 'default' world), the drone hovers over a grid of stations at
several altitudes and saves frames while it is still (no tilt). Labels come from projecting each
target's surface points through the downward pinhole camera (image up = vehicle forward):
    u = W/2 - f * left / depth,   v = H/2 - f * forward / depth,   depth = cam_z - point_z
Frames with a target cut by the border or partly hidden by an obstacle are skipped (ambiguous).
Classes: 0 cube, 1 cylinder, 2 sphere. Output: datasets/<name>/{images,labels} (640x480 jpg).

ros2 run uarc_benchmarks aerial_dataset --ros-args -p seeds:=[1,2,3] -p tag:=air
"""
import math
import os
import random
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from uarc_benchmarks import gt
from uarc_interfaces.msg import ControlMode, RobotState
from uarc_interfaces.srv import SetControlMode, SetMission
from uarc_simulation import scenario as scen

STATIONS = [2.0, -1.0, 5.0, -1.5, 6.5, 1.5, 5.0, 4.5, 2.0, 3.5, 3.5, 1.5]
ALTS = [3.0, 4.0, 5.0]


class AerialDataset(Node):
    def __init__(self):
        super().__init__('uarc_aerial_dataset')
        dp = self.declare_parameter
        dp('tag', 'air')
        dp('seeds', [1, 2, 3])
        dp('obstacles', 4)
        dp('targets', 6)
        dp('stations', STATIONS)
        dp('altitudes', ALTS)
        dp('hover_s', 3.0)
        dp('every_s', 0.3)
        dp('hfov', 1.74)
        dp('cam_z', 0.10)
        dp('max_speed', 0.15)
        dp('image_topic', '/drone/camera/image_raw')
        dp('out', os.path.expanduser('~/uarc_ws/datasets/shapes_down'))
        gp = lambda k: self.get_parameter(k).value  # noqa: E731
        os.makedirs(f'{gp("out")}/images', exist_ok=True)
        os.makedirs(f'{gp("out")}/labels', exist_ok=True)
        self.bridge = CvBridge()
        self.state, self.mstat, self.recording, self.last_save = None, None, False, 0.0
        self.seed, self.station, self.n, self.counts, self.objs = None, '', 0, {}, []
        self.create_subscription(RobotState, '/uarc/robot_state', lambda m: setattr(self, 'state', m), 10)
        self.create_subscription(String, '/uarc/mission_status', self._on_mstat,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Image, gp('image_topic'), self._on_image, qos_profile_sensor_data)
        self.mode_cli = self.create_client(SetControlMode, '/uarc/set_control_mode')
        self.mission_cli = self.create_client(SetMission, '/uarc/set_mission')

    def _on_mstat(self, m):
        import json
        try:
            self.mstat = json.loads(m.data)
        except ValueError:
            pass

    def _call(self, cli, req, timeout=5.0):
        if not cli.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'{cli.srv_name} not available')
        f = cli.call_async(req)
        rclpy.spin_until_future_complete(self, f, timeout_sec=timeout)
        return f.result()

    def _spin(self, sec, until=None):
        t0 = time.time()
        while time.time() - t0 < sec and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if until and until():
                return True
        return False

    def _goto(self, x, y, alt):
        self._spin(2.0, until=lambda: self.mstat is not None)   # latched DONE of an old mission
        prev = (self.mstat or {}).get('t_start')
        self._call(self.mode_cli, SetControlMode.Request(mode=ControlMode.MODE_AUTONOMOUS, source='local:benchmark'))
        r = self._call(self.mission_cli, SetMission.Request(waypoints=[Point(x=float(x), y=float(y))],
                                                            cruise_altitude=float(alt), hold_at_end=True))
        if not r or not r.accepted:
            self.get_logger().warn(f'mission refused: {r.message if r else "timeout"}')
            return False
        ok = self._spin(90.0, until=lambda: self.mstat and self.mstat.get('t_start') not in (None, prev)
                        and self.mstat.get('state') in ('DONE', 'ABORTED'))
        return ok and bool(self.mstat.get('success'))

    def _on_image(self, m):
        s, g = self.state, lambda k: self.get_parameter(k).value  # noqa: E731
        if not self.recording or s is None or time.time() - self.last_save < g('every_s'):
            return
        if math.hypot(s.velocity.x, s.velocity.y) > g('max_speed') or abs(s.velocity.z) > g('max_speed'):
            return
        bgr = self.bridge.imgmsg_to_cv2(m, desired_encoding='bgr8')
        bgr = cv2.resize(bgr, (640, 480), interpolation=cv2.INTER_AREA)
        W, H = 640, 480
        cam = (s.position.x, s.position.y, s.position.z + g('cam_z'))
        boxes3d = [(o['x'] - o['sx'] / 2, o['y'] - o['sy'] / 2, o['x'] + o['sx'] / 2, o['y'] + o['sy'] / 2,
                    o['z'] + o['h'] / 2) for o in self.objs if o['kind'] in ('obstacle', 'wall')]
        lines, ground = [], tuple(int(c) for c in np.median(bgr.reshape(-1, 3), axis=0))
        for t in [o for o in self.objs if o['kind'] in gt.CLASSES]:
            b = gt.project_box_down(t, cam, s.yaw, g('hfov'), W, H)
            if b is None or b[2] <= 0 or b[3] <= 0 or b[0] >= W or b[1] >= H:
                continue                                   # outside the image
            occ = gt.occluded_down(t, cam, boxes3d)
            if occ >= 1.0:
                continue                                   # fully hidden: a negative for this target
            x0, y0, x1, y1, cut, inside = b
            if occ > 0 or (cut and inside < 0.6):
                # ambiguous (partly hidden / mostly outside): paint it over with the ground colour
                cv2.rectangle(bgr, (int(x0) - 3, int(y0) - 3), (int(x1) + 3, int(y1) + 3), ground, -1)
                continue
            lines.append(f'{gt.CLASSES.index(t["kind"])} {(x0 + x1) / 2 / W:.6f} {(y0 + y1) / 2 / H:.6f} '
                         f'{(x1 - x0) / W:.6f} {(y1 - y0) / H:.6f}')
        for line in lines:
            k = gt.CLASSES[int(line.split()[0])]
            self.counts[k] = self.counts.get(k, 0) + 1
        self.last_save = time.time()
        self.n += 1
        name = f'{g("tag")}_s{self.seed}_{self.station}_{self.n:06d}'
        cv2.imwrite(f'{g("out")}/images/{name}.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, 92])
        with open(f'{g("out")}/labels/{name}.txt', 'w') as f:
            f.write('\n'.join(lines) + ('\n' if lines else ''))
        self.counts['images'] = self.counts.get('images', 0) + 1

    def run(self):
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self._spin(30.0, until=lambda: self.state is not None)
        if self.state is None:
            raise RuntimeError('no /uarc/robot_state')
        flat = list(g('stations'))
        stations = list(zip(flat[0::2], flat[1::2]))
        for seed in g('seeds'):
            self.seed = int(seed)
            scen.random_scenario(self.seed, int(g('obstacles')), int(g('targets')), avoid=[(0.0, 0.0)])
            self.objs = scen.load()['objects']
            rng = random.Random(self.seed)
            for k, (x, y) in enumerate(stations):
                alt = g('altitudes')[(k + self.seed) % len(g('altitudes'))]
                x, y = x + rng.uniform(-0.7, 0.7), y + rng.uniform(-0.7, 0.7)   # viewpoint variety
                self.station = f'{k}a{int(alt)}'
                if not self._goto(x, y, alt):
                    self.get_logger().warn(f'seed {seed}: station {k} not reached')
                    continue
                self._spin(1.0)
                self.recording = True
                self._spin(g('hover_s'))
                self.recording = False
            self.get_logger().info(f'seed {seed} done: {self.counts}')
        self._goto(0.0, 0.0, 3.0)
        self.get_logger().info(f'finished: {self.counts}')


def main():
    rclpy.init()
    n = AerialDataset()
    try:
        n.run()
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
