"""Platform-agnostic mission state machine (pure Python, no ROS).

The SAME code drives the rover and the drone. It only reasons about:
  * the vehicle capabilities (can_fly)
  * the platform-independent robot state (position, armed, airborne, status)
  * detections from the shared perception module
and emits high-level goals (HOLD/GOTO/TAKEOFF/LAND/STOP) that each adapter
translates into its own low-level commands.
"""
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

from uarc_hardware.capabilities import CMD_GOTO, CMD_LAND, CMD_STOP, CMD_TAKEOFF
from uarc_navigation.geometry import WaypointTracker

IDLE, PREPARE, NAVIGATE, FINISH, DONE, ABORTED = 'IDLE', 'PREPARE', 'NAVIGATE', 'FINISH', 'DONE', 'ABORTED'


@dataclass
class Goal:
    command: int
    target: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    max_speed: float = 0.0


@dataclass
class VehicleView:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    armed: bool = False
    airborne: bool = False
    ready: bool = False
    fault: bool = False
    speed: float = 0.0          # horizontal speed (m/s)


@dataclass
class MissionResult:
    state: str = IDLE
    success: bool = False
    t_start: Optional[float] = None
    t_end: Optional[float] = None
    waypoints_total: int = 0
    waypoints_reached: int = 0
    target_label: str = ''
    target_found: bool = False
    t_target: Optional[float] = None
    reason: str = ''
    events: List[str] = field(default_factory=list)

    @property
    def duration(self) -> Optional[float]:
        if self.t_start is None or self.t_end is None:
            return None
        return self.t_end - self.t_start


class MissionStateMachine:
    def __init__(self, can_fly: bool, tolerance: float = 0.35, alt_tolerance: float = 0.4,
                 timeout_s: float = 300.0, resend_period_s: float = 2.0,
                 min_confidence: float = 0.5, settle_speed: float = 0.2):
        self.can_fly = can_fly
        self.tolerance = tolerance
        self.alt_tolerance = alt_tolerance
        self.timeout_s = timeout_s
        self.resend_period_s = resend_period_s
        self.min_confidence = min_confidence
        self.settle_speed = settle_speed
        self._landing = False
        self.hold_at_end = False
        self.state = IDLE
        self.tracker: Optional[WaypointTracker] = None
        self.cruise_alt = 0.0
        self.speed = 0.0
        self.result = MissionResult()
        self._last_sent = -1e9
        self._last_goal_key = None
        self._takeoff_xy = None

    # ---------------------------------------------------------------- control API
    def start(self, waypoints: Sequence[Sequence[float]], now: float, target_label: str = '',
              cruise_altitude: float = 2.5, max_speed: float = 0.0,
              hold_at_end: bool = False) -> Tuple[bool, str]:
        if self.state not in (IDLE, DONE, ABORTED):
            return False, f'mission already running (state={self.state})'
        if not waypoints:
            return False, 'no waypoints'
        self.cruise_alt = cruise_altitude if self.can_fly else 0.0
        wps = []
        for w in waypoints:
            z = (w[2] if len(w) > 2 and w[2] > 0 else self.cruise_alt) if self.can_fly else 0.0
            wps.append((float(w[0]), float(w[1]), float(z)))
        self.tracker = WaypointTracker(wps, self.tolerance, use_z=False)
        self.speed = max_speed
        self.hold_at_end = bool(hold_at_end)
        self._takeoff_xy = None
        self._landing = False
        self.result = MissionResult(state=PREPARE, t_start=now, waypoints_total=len(wps),
                                    target_label=target_label)
        self._set(PREPARE, now, 'mission started')
        return True, f'accepted {len(wps)} waypoints'

    def abort(self, now: float, reason: str = 'abort requested'):
        if self.state in (DONE, ABORTED, IDLE):
            return
        self.result.reason = reason
        self._set(ABORTED, now, reason)
        self.result.t_end = now

    def on_detection(self, label: str, confidence: float, now: float):
        r = self.result
        if (self.state in (NAVIGATE, PREPARE, FINISH) and r.target_label and not r.target_found
                and label == r.target_label and confidence >= self.min_confidence):
            r.target_found = True
            r.t_target = now
            r.events.append(f'{now:.2f} target "{label}" detected conf={confidence:.2f}')

    # ---------------------------------------------------------------- main step
    def step(self, v: VehicleView, now: float) -> Optional[Goal]:
        """Advance the state machine; returns a Goal to publish (or None)."""
        if self.state in (IDLE, DONE):
            return None
        if self.state == ABORTED:
            return self._once(Goal(CMD_LAND if self.can_fly else CMD_STOP), now)
        if v.fault:
            self.abort(now, 'vehicle fault')
            return Goal(CMD_LAND if self.can_fly else CMD_STOP)
        if self.result.t_start is not None and now - self.result.t_start > self.timeout_s:
            self.abort(now, f'timeout after {self.timeout_s:.0f}s')
            return Goal(CMD_LAND if self.can_fly else CMD_STOP)

        if self.state == PREPARE:
            if self.can_fly:
                if v.airborne and abs(v.z - self.cruise_alt) <= self.alt_tolerance:
                    self._set(NAVIGATE, now, f'airborne at {v.z:.2f} m')
                else:
                    if self._takeoff_xy is None:          # latch: position jitter must not
                        self._takeoff_xy = (v.x, v.y)     # look like a new takeoff goal
                    return self._once(Goal(CMD_TAKEOFF, (*self._takeoff_xy, self.cruise_alt)), now)
            else:
                if not v.ready:
                    return None
                self._set(NAVIGATE, now, 'ground vehicle ready')

        if self.state == NAVIGATE:
            if self.tracker.update(v.x, v.y, v.z):
                self.result.waypoints_reached = self.tracker.index
                self.result.events.append(f'{now:.2f} reached waypoint {self.tracker.index}')
            if self.tracker.finished:
                self._set(FINISH, now, 'all waypoints reached')
            else:
                return self._once(Goal(CMD_GOTO, self.tracker.current, self.speed), now)

        if self.state == FINISH:
            if self.can_fly and self.hold_at_end:
                # multi-leg missions (value mission): settle and keep hovering over the last waypoint
                last = self.tracker.waypoints[-1]
                if v.speed > self.settle_speed:
                    return self._once(Goal(CMD_GOTO, last, self.speed), now)
                self._complete(now)
                return Goal(CMD_GOTO, last, self.speed)
            if self.can_fly:
                if not v.airborne and not v.armed:
                    return self._complete(now)
                if not self._landing:
                    # settle over the last waypoint before landing (avoid landing with momentum)
                    if v.speed > self.settle_speed:
                        last = self.tracker.waypoints[-1]
                        return self._once(Goal(CMD_GOTO, last, self.speed), now)
                    self._landing = True
                    self.result.events.append(f'{now:.2f} settled (v={v.speed:.2f} m/s), landing')
                return self._once(Goal(CMD_LAND), now)
            self._complete(now)
            return Goal(CMD_STOP)
        return None

    # ---------------------------------------------------------------- helpers
    def _complete(self, now):
        self.result.success = True
        self.result.t_end = now
        self._set(DONE, now, 'mission complete')
        return None

    def _set(self, s, now, why):
        self.state = s
        self.result.state = s
        self.result.events.append(f'{now:.2f} -> {s}: {why}')
        self._last_goal_key = None

    def _once(self, g: Goal, now: float) -> Optional[Goal]:
        """Send a goal when it changes, and re-send periodically (lossy links)."""
        key = (g.command, tuple(round(c, 3) for c in g.target))
        if key != self._last_goal_key or now - self._last_sent >= self.resend_period_s:
            self._last_goal_key = key
            self._last_sent = now
            return g
        return None
