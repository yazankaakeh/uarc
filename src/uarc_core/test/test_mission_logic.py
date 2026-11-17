from uarc_core.mission_logic import (ABORTED, DONE, NAVIGATE, PREPARE, MissionStateMachine,
                                     VehicleView)
from uarc_hardware.capabilities import CMD_GOTO, CMD_LAND, CMD_STOP, CMD_TAKEOFF


def test_rover_mission_same_logic():
    sm = MissionStateMachine(can_fly=False)
    ok, _ = sm.start([(1, 0, 0), (1, 1, 0)], now=0.0, target_label='red_target')
    assert ok and sm.state == PREPARE
    v = VehicleView(ready=True)
    g = sm.step(v, 0.1)
    assert sm.state == NAVIGATE and g.command == CMD_GOTO and g.target == (1, 0, 0)
    sm.on_detection('red_target', 0.9, 0.5)
    v.x = 1.0
    g = sm.step(v, 1.0)
    assert g.command == CMD_GOTO and g.target == (1, 1, 0)
    v.y = 1.0
    sm.step(v, 2.0)
    g = sm.step(v, 2.1)
    assert sm.state == DONE and sm.result.success and sm.result.target_found


def test_drone_mission_takeoff_then_land():
    sm = MissionStateMachine(can_fly=True)
    sm.start([(2, 0, 0)], now=0.0, cruise_altitude=2.5)
    v = VehicleView(ready=True)
    g = sm.step(v, 0.1)
    assert g.command == CMD_TAKEOFF and g.target[2] == 2.5
    v.airborne, v.armed, v.z = True, True, 2.45
    g = sm.step(v, 1.0)
    assert sm.state == NAVIGATE and g.command == CMD_GOTO and g.target == (2, 0, 2.5)
    v.x, v.speed = 2.0, 1.0
    g = sm.step(v, 2.0)
    assert g.command == CMD_GOTO                      # still moving -> settle first
    v.speed = 0.05
    g = sm.step(v, 2.05)
    assert g.command == CMD_LAND
    assert sm.step(v, 2.1) is None          # not re-sent before resend period
    assert sm.step(v, 4.5).command == CMD_LAND
    v.airborne, v.armed = False, False
    sm.step(v, 5.0)
    assert sm.state == DONE and sm.result.success


def test_timeout_aborts_safely():
    sm = MissionStateMachine(can_fly=False, timeout_s=1.0)
    sm.start([(5, 0, 0)], now=0.0)
    g = sm.step(VehicleView(ready=True), 2.0)
    assert sm.state == ABORTED and g.command == CMD_STOP


def test_takeoff_not_resent_on_position_jitter():
    sm = MissionStateMachine(can_fly=True)
    sm.start([(2, 0, 0)], now=0.0, cruise_altitude=2.5)
    sent = [sm.step(VehicleView(x=0.001 * i, y=-0.001 * i, ready=True), 0.1 * i) for i in range(1, 15)]
    assert sum(g is not None for g in sent) == 1          # within the 2 s resend period
