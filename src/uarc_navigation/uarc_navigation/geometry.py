"""Platform-independent navigation geometry shared by every UARC platform.

All functions are pure Python (no ROS) so they can be unit-tested and reused
on embedded targets. Frame convention: ENU, metres, radians.
"""
import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple


@dataclass
class Pose2D:
    x: float
    y: float
    yaw: float


def wrap_angle(a: float) -> float:
    """Wrap an angle to (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def distance_xy(ax: float, ay: float, bx: float, by: float) -> float:
    return math.hypot(bx - ax, by - ay)


def bearing_to(pose: Pose2D, tx: float, ty: float) -> float:
    """Heading error from the robot's yaw to the target (rad, + = turn left)."""
    return wrap_angle(math.atan2(ty - pose.y, tx - pose.x) - pose.yaw)


def enu_to_ned(x: float, y: float, z: float) -> Tuple[float, float, float]:
    """ENU (x east, y north, z up) -> NED (x north, y east, z down)."""
    return y, x, -z


def ned_to_enu(n: float, e: float, d: float) -> Tuple[float, float, float]:
    return e, n, -d


def yaw_enu_to_ned(yaw_enu: float) -> float:
    return wrap_angle(math.pi / 2.0 - yaw_enu)


def yaw_ned_to_enu(yaw_ned: float) -> float:
    return wrap_angle(math.pi / 2.0 - yaw_ned)


def step_towards(cur: Sequence[float], target: Sequence[float], max_step: float) -> List[float]:
    """Move point `cur` towards `target` by at most `max_step` (any dimension)."""
    d = math.sqrt(sum((t - c) ** 2 for c, t in zip(cur, target)))
    if d <= max_step or d < 1e-9:
        return list(target)
    k = max_step / d
    return [c + (t - c) * k for c, t in zip(cur, target)]


class WaypointTracker:
    """Sequential waypoint tracking with an acceptance radius (shared by all platforms)."""

    def __init__(self, waypoints: Sequence[Tuple[float, float, float]], tolerance: float = 0.3,
                 use_z: bool = False):
        self.waypoints = [tuple(w) for w in waypoints]
        self.tolerance = tolerance
        self.use_z = use_z
        self.index = 0

    @property
    def current(self) -> Optional[Tuple[float, float, float]]:
        return self.waypoints[self.index] if self.index < len(self.waypoints) else None

    @property
    def finished(self) -> bool:
        return self.index >= len(self.waypoints)

    def reached(self, x: float, y: float, z: float = 0.0) -> bool:
        wp = self.current
        if wp is None:
            return True
        d = distance_xy(x, y, wp[0], wp[1])
        if self.use_z:
            d = math.hypot(d, wp[2] - z)
        return d <= self.tolerance

    def update(self, x: float, y: float, z: float = 0.0) -> bool:
        """Advance if the current waypoint is reached. Returns True when advanced."""
        if not self.finished and self.reached(x, y, z):
            self.index += 1
            return True
        return False


def sector_min_ranges(ranges: Sequence[float], angle_min: float, angle_increment: float,
                      sectors: Sequence[Tuple[float, float]], range_max: float = float('inf')
                      ) -> List[float]:
    """Minimum valid range inside each angular sector [(a0, a1), ...] (rad, + = left)."""
    out = [float('inf')] * len(sectors)
    for i, r in enumerate(ranges):
        if r is None or math.isnan(r) or math.isinf(r) or r <= 0.0 or r > range_max:
            continue
        a = wrap_angle(angle_min + i * angle_increment)
        for k, (a0, a1) in enumerate(sectors):
            if a0 <= a <= a1 and r < out[k]:
                out[k] = r
    return out
