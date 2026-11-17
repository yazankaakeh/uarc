"""Supervisory control: mode + command-source arbitration (pure Python, shared by all platforms).

Command sources (channels) and fixed priority:
    E-STOP (any source)  >  LOCAL operator  >  REMOTE operator  >  AUTONOMOUS (mission / AI)

Modes
  AUTONOMOUS -> mission goals pass. A non-zero LOCAL operator input immediately overrides
                (switch to MANUAL/local). REMOTE input does not override unless enabled.
  MANUAL     -> the *active* operator channel drives (velocity + discrete goals).
                LOCAL takes over from REMOTE as soon as it sends a non-zero input.
                REMOTE is ignored while LOCAL is the active, connected channel.
                Link watchdog on the active channel: stale heartbeat -> zero velocity + HOLD.
  HOLD       -> nothing passes; HOLD goal sent once on entry.
  ESTOP      -> nothing passes; STOP (ground) / LAND (air, PX4-managed) re-sent; leave only via HOLD.
Mode requests: REMOTE may not take MANUAL/AUTONOMOUS while the LOCAL operator is connected
and in control; ESTOP and HOLD are accepted from every source.
Wired vs wireless is transport only: the arbiter just sees message freshness per channel.
"""
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

from uarc_hardware.capabilities import CMD_HOLD, CMD_LAND, CMD_STOP

HOLD, MANUAL, AUTONOMOUS, ESTOP = 0, 1, 2, 3
NAMES = {HOLD: 'HOLD', MANUAL: 'MANUAL', AUTONOMOUS: 'AUTONOMOUS', ESTOP: 'ESTOP'}
LOCAL, REMOTE = 'local', 'remote'
ZERO_VEL = (0.0, 0.0, 0.0, 0.0)

Output = Tuple[str, object]   # ('goal', cmd:int) | ('vel', (vx,vy,vz,wz)) | ('fwd_goal', msg)


def channel_of(source: str) -> str:
    return REMOTE if str(source).lower().startswith(REMOTE) else LOCAL


def _nonzero(vel) -> bool:
    return any(abs(v) > 1e-3 for v in vel)


@dataclass
class ModeState:
    mode: int = HOLD
    source: str = 'init'           # who requested the current mode
    active: str = 'none'           # channel in control: local | remote | auto | none
    reason: str = ''
    link_ok: bool = False


class ModeArbiter:
    def __init__(self, can_fly: bool, teleop_timeout: float = 0.5, resend_period: float = 1.0,
                 local_override: bool = True, remote_override: bool = False):
        self.can_fly = can_fly
        self.timeout = teleop_timeout
        self.resend = resend_period
        self.local_override = local_override
        self.remote_override = remote_override
        self.s = ModeState()
        self.last: Dict[str, Optional[float]] = {LOCAL: None, REMOTE: None}
        self._lost_handled = True
        self._last_resend = -1e9

    # ------------------------------------------------------------------ helpers
    def fresh(self, ch: str, now: float) -> bool:
        t = self.last[ch]
        return t is not None and now - t <= self.timeout

    def _enter(self, mode: int, source: str, active: str, reason: str, now: float) -> List[Output]:
        cur = self.s.mode
        out: List[Output] = []
        if cur == MANUAL and mode != MANUAL:
            out.append(('vel', ZERO_VEL))
        if mode == MANUAL and cur != MANUAL:
            out.append(('goal', CMD_HOLD))           # cancel any autonomous goal in execution
        self.s = ModeState(mode, source, active, reason, self.s.link_ok)
        self._last_resend = -1e9
        self._lost_handled = True     # watchdog arms on the first authorised teleop message
        return out + self.tick(now)

    # ------------------------------------------------------------------ mode requests
    def request(self, mode: int, source: str, now: float) -> Tuple[bool, str, List[Output]]:
        if mode not in NAMES:
            return False, f'unknown mode {mode}', []
        ch = channel_of(source)
        cur = self.s.mode
        if cur == ESTOP and mode not in (ESTOP, HOLD):
            return False, 'ESTOP latched: switch to HOLD first (deliberate reset)', []
        if (ch == REMOTE and mode in (MANUAL, AUTONOMOUS) and self.s.mode == MANUAL
                and self.s.active == LOCAL and self.fresh(LOCAL, now)):
            return False, 'rejected: LOCAL operator is connected and has priority over REMOTE', []
        active = {MANUAL: ch, AUTONOMOUS: 'auto'}.get(mode, 'none')
        out = self._enter(mode, source, active, f'{NAMES[cur]} -> {NAMES[mode]} by {source}', now)
        return True, f'mode {NAMES[mode]} ({active})', out

    # ------------------------------------------------------------------ inputs
    def mission_goal(self, cmd) -> Optional[object]:
        return cmd if self.s.mode == AUTONOMOUS else None

    def _authorise(self, ch: str, nonzero: bool, now: float) -> Tuple[bool, List[Output]]:
        """Decide whether channel `ch` may command now; may perform an override switch."""
        m, out = self.s.mode, []
        if m in (HOLD, ESTOP):
            return False, out
        if m == AUTONOMOUS:
            allowed = self.local_override if ch == LOCAL else self.remote_override
            if nonzero and allowed:
                out = self._enter(MANUAL, f'{ch}:override', ch, f'{ch} operator override of AUTONOMOUS', now)
                return True, out
            return False, out
        # MANUAL
        if ch == self.s.active:
            return True, out
        if ch == LOCAL and nonzero:                   # local always wins over remote
            self.s.active, self.s.reason = LOCAL, 'local operator override of remote'
            return True, out
        if ch == REMOTE and nonzero and not (self.s.active == LOCAL and self.fresh(LOCAL, now)):
            self.s.active, self.s.reason = REMOTE, 'remote took control (local not connected)'
            return True, out
        return False, out

    def teleop_velocity(self, ch: str, vel, now: float) -> List[Output]:
        self.last[ch] = now
        ok, out = self._authorise(ch, _nonzero(vel), now)
        if ok:
            self._lost_handled = False
            self.s.link_ok = True
            out.append(('vel', tuple(vel)))
        return out

    def teleop_goal(self, ch: str, msg, now: float) -> List[Output]:
        self.last[ch] = now
        ok, out = self._authorise(ch, True, now)
        if ok:
            out.append(('fwd_goal', msg))
        return out

    # ------------------------------------------------------------------ periodic
    def tick(self, now: float) -> List[Output]:
        m = self.s.mode
        out: List[Output] = []
        if m == MANUAL:
            fresh = self.s.active in (LOCAL, REMOTE) and self.fresh(self.s.active, now)
            self.s.link_ok = fresh
            if not fresh and not self._lost_handled:
                self._lost_handled = True
                self.s.reason = f'{self.s.active} teleop link lost -> holding'
                out += [('vel', ZERO_VEL), ('goal', CMD_HOLD)]
        elif m == HOLD and self._last_resend < -1e8:
            self._last_resend = now
            out.append(('goal', CMD_HOLD))
        elif m == ESTOP and now - self._last_resend >= self.resend:
            self._last_resend = now
            out.append(('goal', CMD_LAND if self.can_fly else CMD_STOP))
        return out
