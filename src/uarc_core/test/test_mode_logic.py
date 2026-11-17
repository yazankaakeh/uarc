from uarc_core.mode_logic import AUTONOMOUS, ESTOP, HOLD, LOCAL, MANUAL, REMOTE, ModeArbiter
from uarc_hardware.capabilities import CMD_HOLD, CMD_LAND, CMD_STOP

V = (0.5, 0.0, 0.0, 0.0)
Z = (0.0, 0.0, 0.0, 0.0)


def vels(out):
    return [v for k, v in out if k == 'vel']


def test_autonomous_passes_mission_and_remote_cannot_override():
    a = ModeArbiter(can_fly=False)
    a.request(AUTONOMOUS, 'launch', 0.0)
    assert a.mission_goal('g') == 'g'
    assert a.teleop_velocity(REMOTE, V, 0.1) == [] and a.s.mode == AUTONOMOUS


def test_local_input_overrides_autonomous():
    a = ModeArbiter(can_fly=False)
    a.request(AUTONOMOUS, 'launch', 0.0)
    assert a.teleop_velocity(LOCAL, Z, 0.1) == []                 # zero input: no override
    out = a.teleop_velocity(LOCAL, V, 0.2)
    assert a.s.mode == MANUAL and a.s.active == LOCAL
    assert ('goal', CMD_HOLD) in out and V in vels(out)          # autonomy cancelled, then drive
    assert a.mission_goal('g') is None


def test_local_beats_remote_and_remote_rejected_while_local_connected():
    a = ModeArbiter(can_fly=True)
    a.request(MANUAL, 'remote:laptop', 0.0)
    assert V in vels(a.teleop_velocity(REMOTE, V, 0.1)) and a.s.active == REMOTE
    assert V in vels(a.teleop_velocity(LOCAL, V, 0.2)) and a.s.active == LOCAL
    assert a.teleop_velocity(REMOTE, V, 0.3) == []                # ignored while local connected
    ok, msg, _ = a.request(AUTONOMOUS, 'remote:laptop', 0.35)
    assert not ok and 'priority' in msg
    assert a.request(ESTOP, 'remote:laptop', 0.4)[0]              # E-STOP from anyone


def test_remote_can_take_over_when_local_disconnected():
    a = ModeArbiter(can_fly=False, teleop_timeout=0.5)
    a.request(MANUAL, 'local:kb', 0.0)
    a.teleop_velocity(LOCAL, V, 0.1)
    out = a.tick(1.0)                                              # local link lost
    assert ('goal', CMD_HOLD) in out and not a.s.link_ok
    assert V in vels(a.teleop_velocity(REMOTE, V, 1.1)) and a.s.active == REMOTE


def test_link_loss_on_active_channel_holds():
    a = ModeArbiter(can_fly=True, teleop_timeout=0.5)
    a.request(MANUAL, 'local:kb', 0.0)
    assert a.tick(5.0) == []                                       # no teleop yet: nothing to lose
    a.teleop_velocity(LOCAL, V, 1.0)
    assert a.tick(1.2) == []
    out = a.tick(1.6)
    assert ('goal', CMD_HOLD) in out and Z in vels(out)
    assert a.s.mode == MANUAL and not a.s.link_ok


def test_estop_latched_land_for_drone_stop_for_rover():
    d = ModeArbiter(can_fly=True)
    ok, _, out = d.request(ESTOP, 'local:btn', 0.0)
    assert ok and ('goal', CMD_LAND) in out
    assert not d.request(AUTONOMOUS, 'local:kb', 1.0)[0]
    assert d.request(HOLD, 'local:kb', 2.0)[0] and d.request(AUTONOMOUS, 'local:kb', 3.0)[0]
    r = ModeArbiter(can_fly=False)
    r.request(MANUAL, 'local:kb', 0.0)
    _, _, out = r.request(ESTOP, 'remote:x', 1.0)
    assert Z in vels(out) and ('goal', CMD_STOP) in out
    assert r.teleop_velocity(LOCAL, V, 1.1) == []                  # nothing passes in ESTOP


def test_entering_manual_cancels_autonomous_goal():
    a = ModeArbiter(can_fly=False)
    a.request(AUTONOMOUS, 't', 0.0)
    _, _, out = a.request(MANUAL, 'local:kb', 1.0)
    assert ('goal', CMD_HOLD) in out


def test_remote_cannot_switch_mode_while_local_connected_even_in_hold():
    a = ModeArbiter(can_fly=False, teleop_timeout=0.5)
    a.teleop_velocity(LOCAL, Z, 0.0)                               # local heartbeat, HOLD mode
    assert not a.request(AUTONOMOUS, 'remote:x', 0.2)[0]
    assert a.request(HOLD, 'remote:x', 0.25)[0] and a.request(ESTOP, 'remote:x', 0.3)[0]
    assert a.request(HOLD, 'remote:x', 0.35)[0]
    assert a.request(AUTONOMOUS, 'remote:x', 2.0)[0]               # local gone -> allowed
