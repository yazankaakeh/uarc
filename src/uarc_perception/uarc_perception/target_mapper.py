"""Target mapping by camera + lidar fusion (shared perception, used on the rover).

The camera gives each detection a bearing but no range; the 2D lidar gives range but no class.
For every detection the lidar beams around the detection bearing are read, the nearest return is
taken as the object's front surface, and the object centre is placed half an object behind it:
    centre = lidar_pos + (range + half_size) * [cos, sin](yaw + beam_angle)
The beam angle is corrected for the camera/lidar mounting offset (parallax). Estimates of the same
class within `assoc_m` are merged into one track (running mean); a track is published once it has
`min_hits` observations. Output: /uarc/targets (std_msgs/String, JSON, latched):
  [{"id", "label", "x", "y", "hits", "conf", "reward"}]
Rewards: cube 10, cylinder 20, sphere 50; 'red_target' (colour detector: class unknown) -> null.

mode:=ground (drone, downward camera, no lidar): the range comes from the altitude instead. The
pixel centre of a detection is cast as a ray and intersected with the plane at the target's
centre height:  forward = h * (cy - v) / f,  right = h * (u - cx) / f,  h = altitude + cam_z - z_t.
Image up = vehicle forward (PX4 x500_mono_cam_down). Detections are used only while the vehicle
is nearly still (`ground_max_speed`), because the downward camera tilts with the airframe when it
accelerates and RobotState carries no roll/pitch.
"""
import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from uarc_interfaces.msg import DetectionArray, RobotState

REWARD = {'cube': 10, 'cylinder': 20, 'sphere': 50}
HALF = {'cube': 0.20, 'cylinder': 0.20, 'sphere': 0.25, 'red_target': 0.20}


class TargetMapper(Node):
    def __init__(self):
        super().__init__('uarc_target_mapper')
        self.declare_parameter('camera_offset', 0.29)    # m ahead of base (rover model.sdf)
        self.declare_parameter('lidar_offset', 0.10)
        self.declare_parameter('max_range', 8.0)
        self.declare_parameter('assoc_m', 0.7)
        # confirmation: false tracks (partial views at obstacle edges) were seen 4-15 times from
        # one place in the smoke test, real targets 100+ times from several places
        self.declare_parameter('min_hits', 20)
        self.declare_parameter('min_views', 2)          # distinct robot positions >= view_sep_m apart
        self.declare_parameter('view_sep_m', 0.5)
        self.declare_parameter('merge_m', 0.4)          # two classes at one place = one object (0 = off)
        # size check: the camera alone gives a rough range from the box width (known object size);
        # a lidar range that disagrees (beam hit an occluder in front) is rejected
        self.declare_parameter('size_check', True)
        self.declare_parameter('image_width', 640)
        self.declare_parameter('hfov', 1.047)
        self.declare_parameter('range_ratio_max', 1.6)
        self.declare_parameter('labels', ['cube', 'cylinder', 'sphere', 'red_target'])
        self.declare_parameter('mode', 'lidar')          # lidar (rover) | ground (drone, down camera)
        self.declare_parameter('image_height', 480)
        self.declare_parameter('cam_z', 0.10)            # camera above the vehicle origin (m)
        self.declare_parameter('target_z', 0.22)         # mean centre height of the targets (m)
        self.declare_parameter('ground_max_speed', 0.3)  # m/s: only map while hovering
        self.declare_parameter('ground_min_alt', 1.0)    # m: no mapping during take-off / landing
        self.declare_parameter('flip_forward', False)    # mounting sign checks (verified in sim)
        self.declare_parameter('flip_right', False)
        self.scan, self.state, self.tracks, self.next_id, self.rejected = None, None, [], 1, 0
        self.cand_pub = self.create_publisher(String, '/uarc/targets/candidates', 10)
        self.pub = self.create_publisher(String, '/uarc/targets', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        self.create_subscription(RobotState, '/uarc/robot_state', lambda m: setattr(self, 'state', m), 10)
        self.create_subscription(DetectionArray, '/uarc/detections', self._on_det, 10)
        self.create_subscription(String, '/uarc/targets/reset', lambda m: self.tracks.clear(), 10)
        self.create_timer(0.5, self._publish)

    def _range_at(self, angle, half_width):
        s = self.scan
        if s is None:
            return None
        i0 = int(round((angle - half_width - s.angle_min) / s.angle_increment))
        i1 = int(round((angle + half_width - s.angle_min) / s.angle_increment))
        n = len(s.ranges)
        vals = [s.ranges[i % n] for i in range(i0, i1 + 1)]
        vals = [r for r in vals if math.isfinite(r) and s.range_min < r < s.range_max]
        return min(vals) if vals else None

    def _locate(self, bearing, half):
        """Object centre (world) from a camera bearing, or None without a lidar return."""
        st = self.state
        cam, lid, mx = (self.get_parameter(k).value for k in ('camera_offset', 'lidar_offset', 'max_range'))
        ang, d = bearing, None
        for _ in range(3):        # parallax: camera and lidar sit at different points on the robot
            r = self._range_at(ang, max(0.02, math.atan2(half * 0.6, (d or 2.0))))
            if r is None or r > mx:
                return None
            d = r + half
            px, py = lid + d * math.cos(ang), d * math.sin(ang)          # robot frame, from lidar
            ang_cam = math.atan2(py, px - cam)
            ang += bearing - ang_cam
        c, s = math.cos(st.yaw), math.sin(st.yaw)
        return st.position.x + c * px - s * py, st.position.y + s * px + c * py

    def _locate_ground(self, d, half):
        """Object centre (world) from a downward-camera detection and the altitude."""
        st, gp = self.state, lambda k: self.get_parameter(k).value  # noqa: E731
        if math.hypot(st.velocity.x, st.velocity.y) > gp('ground_max_speed') or st.position.z < gp('ground_min_alt'):
            return None
        W, H = gp('image_width'), gp('image_height')
        f = (W / 2.0) / math.tan(gp('hfov') / 2.0)
        h = st.position.z + gp('cam_z') - gp('target_z')
        if d.x <= 2 or d.y <= 2 or d.x + d.width >= W - 2 or d.y + d.height >= H - 2:
            return None                                       # cut by the image border
        u, v = d.x + d.width / 2.0, d.y + d.height / 2.0
        fwd = h * (H / 2.0 - v) / f * (-1 if gp('flip_forward') else 1)
        left = -h * (u - W / 2.0) / f * (-1 if gp('flip_right') else 1)
        if gp('size_check') and d.width > 2:
            exp = f * 2 * half / max(0.3, h - half)          # expected box width (top face)
            ratio = max(exp, d.width) / max(1e-3, min(exp, d.width))
            if ratio > gp('range_ratio_max'):
                self.rejected += 1
                return None
        c, s = math.cos(st.yaw), math.sin(st.yaw)
        return st.position.x + c * fwd - s * left, st.position.y + s * fwd + c * left

    def _on_det(self, msg):
        if self.state is None:
            return
        ground = self.get_parameter('mode').value == 'ground'
        for d in msg.detections:
            if d.label not in self.get_parameter('labels').value:
                continue
            half = HALF.get(d.label, 0.2)
            p = self._locate_ground(d, half) if ground else self._locate(d.bearing, half)
            if p is None:
                continue
            if not ground and self.get_parameter('size_check').value and d.width > 2:
                W, hf = self.get_parameter('image_width').value, self.get_parameter('hfov').value
                f = (W / 2.0) / math.tan(hf / 2.0)
                cam_range = f * 2 * half / d.width
                lid_range = math.hypot(p[0] - self.state.position.x, p[1] - self.state.position.y)
                ratio = max(cam_range, lid_range) / max(1e-3, min(cam_range, lid_range))
                if ratio > self.get_parameter('range_ratio_max').value:
                    self.rejected += 1
                    continue
            same = [t for t in self.tracks if t['label'] == d.label and
                    math.hypot(t['x'] - p[0], t['y'] - p[1]) < self.get_parameter('assoc_m').value]
            if same:
                t = min(same, key=lambda t: math.hypot(t['x'] - p[0], t['y'] - p[1]))
                t['hits'] += 1
                k = 1.0 / min(t['hits'], 30)          # running mean, slowly forgetting
                t['x'] += k * (p[0] - t['x'])
                t['y'] += k * (p[1] - t['y'])
                t['conf'] = max(t['conf'], d.confidence)
                rp = (self.state.position.x, self.state.position.y)
                if all(math.dist(rp, v) >= self.get_parameter('view_sep_m').value for v in t['views']):
                    t['views'].append(rp)
            else:
                self.tracks.append(dict(id=self.next_id, label=d.label, x=p[0], y=p[1], hits=1,
                                        conf=d.confidence, reward=REWARD.get(d.label),
                                        views=[(self.state.position.x, self.state.position.y)],
                                        t_first=round(self.get_clock().now().nanoseconds * 1e-9, 1)))
                self.next_id += 1

    def _publish(self):
        conf = [t for t in self.tracks if t['hits'] >= self.get_parameter('min_hits').value
                and len(t['views']) >= self.get_parameter('min_views').value]
        # one object classified as two shapes (a cylinder can look like a cube from one side) gives
        # two confirmed tracks at the same place, i.e. its reward twice: publish only the one seen
        # more often. Two real objects cannot be this close (they are 0.4-0.5 m wide).
        m = self.get_parameter('merge_m').value
        keep = [t for t in conf if not any(
            o is not t and o['label'] != t['label'] and math.hypot(o['x'] - t['x'], o['y'] - t['y']) < m
            and (o['hits'], -o['id']) > (t['hits'], -t['id']) for o in conf)]
        out = [dict({k: v for k, v in t.items() if k != 'views'}, x=round(t['x'], 3), y=round(t['y'], 3),
                    conf=round(t['conf'], 2), views=len(t['views'])) for t in keep]
        self.pub.publish(String(data=json.dumps(out)))
        ids = {t['id'] for t in conf}
        cand = [dict(id=t['id'], label=t['label'], x=round(t['x'], 3), y=round(t['y'], 3), hits=t['hits'],
                     views=len(t['views']), reward=t['reward']) for t in self.tracks if t['id'] not in ids]
        self.cand_pub.publish(String(data=json.dumps(cand)))


def main():
    rclpy.init()
    n = TargetMapper()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
