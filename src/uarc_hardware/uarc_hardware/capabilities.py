"""Vehicle capability model + goal validation (pure Python, shared by all adapters).

The core never assumes what a vehicle can do: every adapter declares its
capabilities and every high-level goal is checked/clamped against them here.
"""
import math
from dataclasses import dataclass, asdict
from typing import Optional, Tuple

CMD_HOLD, CMD_GOTO, CMD_TAKEOFF, CMD_LAND, CMD_STOP = 0, 1, 2, 3, 4


@dataclass
class Capabilities:
    platform: str
    can_fly: bool
    holonomic: bool
    max_linear_speed: float
    max_vertical_speed: float = 0.0
    max_yaw_rate: float = 1.0
    min_altitude: float = 0.0
    max_altitude: float = 0.0

    def as_dict(self):
        return asdict(self)


ROVER_DEFAULT = Capabilities('rover', can_fly=False, holonomic=False, max_linear_speed=0.6,
                             max_yaw_rate=1.2)
DRONE_DEFAULT = Capabilities('drone', can_fly=True, holonomic=True, max_linear_speed=2.0,
                             max_vertical_speed=1.0, max_yaw_rate=1.0, min_altitude=1.0,
                             max_altitude=15.0)


@dataclass
class GoalCheck:
    accepted: bool
    reason: str = ''
    target: Optional[Tuple[float, float, float]] = None
    speed: float = 0.0


def validate_goal(command: int, target: Tuple[float, float, float], max_speed: float,
                  caps: Capabilities, airborne: bool = False) -> GoalCheck:
    """Interpret a platform-agnostic goal according to vehicle capabilities."""
    speed = caps.max_linear_speed if max_speed <= 0 else min(max_speed, caps.max_linear_speed)
    if command in (CMD_HOLD, CMD_STOP):
        return GoalCheck(True, 'hold/stop always allowed', None, 0.0)
    if any(math.isnan(v) or math.isinf(v) for v in target):
        return GoalCheck(False, 'target contains NaN/inf')
    x, y, z = target
    if command == CMD_TAKEOFF:
        if not caps.can_fly:
            return GoalCheck(True, 'takeoff is a no-op for ground vehicles', None, 0.0)
        alt = min(max(z, caps.min_altitude), caps.max_altitude)
        return GoalCheck(True, 'ok', (x, y, alt), min(speed, caps.max_vertical_speed or speed))
    if command == CMD_LAND:
        return GoalCheck(True, 'land' if caps.can_fly else 'stop (ground vehicle)', None, 0.0)
    if command == CMD_GOTO:
        if caps.can_fly:
            if not airborne:
                return GoalCheck(False, 'drone must be airborne before GOTO (send TAKEOFF first)')
            z = min(max(z, caps.min_altitude), caps.max_altitude)
        else:
            z = 0.0  # ground vehicle ignores altitude
        return GoalCheck(True, 'ok', (x, y, z), speed)
    return GoalCheck(False, f'unknown command {command}')
