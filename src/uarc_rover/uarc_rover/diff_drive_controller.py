"""Ground-vehicle specific go-to-goal controller with reactive obstacle avoidance.

Pure Python. Uses shared geometry from uarc_navigation; the unicycle kinematics
(v, w) and the footprint-aware "free corridor" heading selection are rover-specific.

Avoidance: LiDAR points are expressed in the drive-axle frame. For candidate
headings a (every 5 deg) the corridor of the robot's width along a, up to a
look-ahead distance, must be empty. The free heading closest to the goal
bearing is chosen; speed scales with alignment and clearance.
"""
import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

from uarc_navigation.geometry import Pose2D, bearing_to, distance_xy, wrap_angle


@dataclass
class DiffDriveParams:
    max_speed: float = 0.5
    max_yaw_rate: float = 1.0
    k_w: float = 1.8
    k_v: float = 0.6
    tolerance: float = 0.3
    lidar_x: float = 0.28          # lidar position ahead of the drive axle (m)
    half_width: float = 0.30       # robot half width + margin (m)
    front_extent: float = 0.50     # axle -> front bumper + margin (m)
    lookahead: float = 1.4         # corridor length checked for each heading (m)
    emergency: float = 0.25        # obstacle this close ahead of the bumper -> rotate only
    turn_in_place_angle: float = 0.8
    step_deg: float = 5.0


class DiffDriveGotoController:
    def __init__(self, params: DiffDriveParams = DiffDriveParams()):
        self.p = params
        self._last_heading = 0.0

    # ------------------------------------------------------------------ helpers
    def _points(self, scan) -> List[Tuple[float, float]]:
        ranges, a_min, a_inc, r_max = scan
        pts = []
        reach = self.p.lookahead + self.p.front_extent + self.p.half_width
        for i, r in enumerate(ranges):
            if r is None or not math.isfinite(r) or r <= 0.0 or r >= r_max:
                continue
            if r > reach:
                continue
            a = a_min + i * a_inc
            pts.append((self.p.lidar_x + r * math.cos(a), r * math.sin(a)))
        return pts

    def _corridor_clear(self, pts, a: float, length: float) -> float:
        """Distance to the first point inside the corridor along heading a (inf if clear)."""
        c, s = math.cos(a), math.sin(a)
        best = math.inf
        for px, py in pts:
            along = px * c + py * s
            lat = -px * s + py * c
            if 0.0 < along < length + self.p.front_extent and abs(lat) < self.p.half_width:
                best = min(best, along)
        return best

    # ------------------------------------------------------------------ main
    def compute(self, pose: Pose2D, target: Optional[Tuple[float, float]],
                scan: Optional[Tuple[Sequence[float], float, float, float]] = None,
                speed_limit: Optional[float] = None) -> Tuple[float, float, bool, float]:
        """Returns (v, w, reached, clearance_ahead)."""
        p = self.p
        vmax = min(p.max_speed, speed_limit) if speed_limit else p.max_speed
        pts = self._points(scan) if scan is not None else []
        ahead = self._corridor_clear(pts, 0.0, p.lookahead) - p.front_extent if pts else math.inf
        if target is None:
            return 0.0, 0.0, True, ahead
        dist = distance_xy(pose.x, pose.y, target[0], target[1])
        if dist <= p.tolerance:
            return 0.0, 0.0, True, ahead
        goal = bearing_to(pose, target[0], target[1])

        heading = goal
        if pts:
            look = min(p.lookahead, dist)
            n = int(180 / p.step_deg)
            cands = sorted((goal + math.radians(k * p.step_deg) for k in range(-n, n + 1)),
                           key=lambda a: abs(wrap_angle(a - goal))
                           + 0.15 * abs(wrap_angle(a - self._last_heading)))
            heading = None
            for a in cands:
                a = wrap_angle(a)
                if self._corridor_clear(pts, a, look) == math.inf:
                    heading = a
                    break
            if heading is None:                      # boxed in: rotate towards goal side
                return 0.0, math.copysign(0.6 * p.max_yaw_rate, goal), False, ahead
        self._last_heading = heading

        w = max(-p.max_yaw_rate, min(p.max_yaw_rate, p.k_w * heading))
        if abs(heading) > p.turn_in_place_angle or ahead < p.emergency:
            return 0.0, w if abs(w) > 0.3 else math.copysign(0.4, heading or 1.0), False, ahead
        v = min(vmax, p.k_v * dist) * max(0.0, math.cos(heading))
        if ahead < 1.0:
            v *= max(0.3, ahead)
        return v, w, False, ahead
