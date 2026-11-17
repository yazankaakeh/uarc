from uarc_hardware.capabilities import (CMD_GOTO, CMD_LAND, CMD_TAKEOFF, DRONE_DEFAULT,
                                        ROVER_DEFAULT, validate_goal)


def test_rover_ignores_altitude_and_clamps_speed():
    c = validate_goal(CMD_GOTO, (1, 2, 5), 9.0, ROVER_DEFAULT)
    assert c.accepted and c.target == (1, 2, 0.0) and c.speed == ROVER_DEFAULT.max_linear_speed


def test_rover_takeoff_is_noop():
    c = validate_goal(CMD_TAKEOFF, (0, 0, 2), 0, ROVER_DEFAULT)
    assert c.accepted and c.target is None


def test_drone_requires_airborne_for_goto_and_clamps_altitude():
    assert not validate_goal(CMD_GOTO, (1, 1, 3), 0, DRONE_DEFAULT, airborne=False).accepted
    c = validate_goal(CMD_GOTO, (1, 1, 99), 0, DRONE_DEFAULT, airborne=True)
    assert c.accepted and c.target[2] == DRONE_DEFAULT.max_altitude
    c = validate_goal(CMD_TAKEOFF, (0, 0, 0.1), 0, DRONE_DEFAULT)
    assert c.target[2] == DRONE_DEFAULT.min_altitude
    assert validate_goal(CMD_LAND, (0, 0, 0), 0, DRONE_DEFAULT).accepted


def test_nan_rejected():
    assert not validate_goal(CMD_GOTO, (float('nan'), 0, 0), 0, ROVER_DEFAULT).accepted
