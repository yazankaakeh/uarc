"""Ground-truth geometry for scenario objects (SIMULATION): visibility and image boxes.

Shared by the multi-target dataset collector and the scenario detection benchmark.
Camera: pinhole, horizontal FOV `hfov`, mounted `cam_off` m ahead of the robot base at height
`cam_z`, looking along the robot heading (no pitch/roll: flat ground rover).
"""
import math

CLASSES = ['cube', 'cylinder', 'sphere']


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def seg_hits_box(p, q, b):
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


def footprint(o, shrink=0.0):
    return (o['x'] - o['sx'] / 2 + shrink, o['y'] - o['sy'] / 2 + shrink,
            o['x'] + o['sx'] / 2 - shrink, o['y'] + o['sy'] / 2 - shrink)


def camera(x, y, yaw, cam_off):
    return x + cam_off * math.cos(yaw), y + cam_off * math.sin(yaw)


def visibility(t, cam, yaw, hfov, occluders):
    """'pos' fully visible | 'neg' outside FOV or fully hidden | 'ign' FOV edge / partly hidden.
    occluders: footprints of obstacles, walls and the OTHER targets."""
    cx, cy = cam
    half = max(t['sx'], t['sy']) / 2
    dist = math.hypot(t['x'] - cx, t['y'] - cy)
    bearing = wrap(math.atan2(t['y'] - cy, t['x'] - cx) - yaw)
    aw = math.atan2(half * math.sqrt(2), max(dist, 1e-3))
    if abs(bearing) - aw > hfov / 2:
        return 'neg', 'outside_fov', dist, bearing
    if abs(bearing) + aw > hfov / 2:
        return 'ign', 'fov_edge', dist, bearing
    ux, uy = (t['x'] - cx) / dist, (t['y'] - cy) / dist
    pts = [(t['x'], t['y']), (t['x'] - uy * half, t['y'] + ux * half), (t['x'] + uy * half, t['y'] - ux * half)]
    blocked = [any(seg_hits_box((cx, cy), p, b) for b in occluders) for p in pts]
    if all(blocked):
        return 'neg', 'occluded', dist, bearing
    if any(blocked):
        return 'ign', 'partly_occluded', dist, bearing
    return 'pos', 'visible', dist, bearing


def surface_points(t):
    """3D points on the object's surface whose projection bounds its image silhouette."""
    x, y, z, r, h = t['x'], t['y'], t['z'], t['sx'] / 2, t['h']
    if t['kind'] == 'cube':
        return [(x + dx, y + dy, z + dz) for dx in (-r, r) for dy in (-r, r) for dz in (-h / 2, h / 2)]
    pts = []
    n = 24
    if t['kind'] == 'cylinder':
        for k in range(n):
            a = 2 * math.pi * k / n
            for dz in (-h / 2, h / 2):
                pts.append((x + r * math.cos(a), y + r * math.sin(a), z + dz))
        return pts
    for i in range(1, 8):                                   # sphere: latitude rings
        el = -math.pi / 2 + math.pi * i / 8
        for k in range(n):
            a = 2 * math.pi * k / n
            pts.append((x + r * math.cos(el) * math.cos(a), y + r * math.cos(el) * math.sin(a), z + r * math.sin(el)))
    return pts + [(x, y, z + r), (x, y, z - r)]


def project_box(t, cam, yaw, cam_z, hfov, W, H):
    """Pixel box (x0, y0, x1, y1) of the object's silhouette, or None if behind the camera."""
    f = (W / 2.0) / math.tan(hfov / 2.0)
    c, s = math.cos(yaw), math.sin(yaw)
    us, vs = [], []
    for px, py, pz in surface_points(t):
        wx, wy, wz = px - cam[0], py - cam[1], pz - cam_z
        xc, yc = wx * c + wy * s, -wx * s + wy * c
        if xc <= 0.05:
            return None
        us.append(W / 2.0 - f * yc / xc)
        vs.append(H / 2.0 - f * wz / xc)
    return max(0.0, min(us)), max(0.0, min(vs)), min(float(W), max(us)), min(float(H), max(vs))
