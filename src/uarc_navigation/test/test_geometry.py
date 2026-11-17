import math
from uarc_navigation.geometry import (Pose2D, WaypointTracker, bearing_to, enu_to_ned, ned_to_enu,
                                      sector_min_ranges, step_towards, wrap_angle, yaw_enu_to_ned,
                                      yaw_ned_to_enu)


def test_wrap():
    assert abs(wrap_angle(3 * math.pi) - math.pi) < 1e-9 or abs(wrap_angle(3 * math.pi) + math.pi) < 1e-9


def test_frames_roundtrip():
    assert enu_to_ned(1, 2, 3) == (2, 1, -3)
    assert ned_to_enu(*enu_to_ned(1, 2, 3)) == (1, 2, 3)
    for y in (-2.0, 0.0, 0.7, 3.0):
        assert abs(wrap_angle(yaw_ned_to_enu(yaw_enu_to_ned(y)) - y)) < 1e-9
    assert abs(yaw_enu_to_ned(0.0) - math.pi / 2) < 1e-9   # facing east


def test_bearing():
    assert abs(bearing_to(Pose2D(0, 0, 0), 0, 1) - math.pi / 2) < 1e-9


def test_tracker():
    t = WaypointTracker([(1, 0, 0), (2, 0, 0)], tolerance=0.2)
    assert not t.update(0, 0)
    assert t.update(0.9, 0.05) and t.current == (2, 0, 0)
    assert t.update(2, 0) and t.finished


def test_step_and_sectors():
    assert all(abs(a - b) < 1e-9 for a, b in zip(step_towards([0, 0, 0], [3, 4, 0], 1.0), [0.6, 0.8, 0.0]))
    r = [5.0] * 360
    r[180] = 0.4                      # straight ahead for angle_min=-pi, inc=2pi/360
    f, = sector_min_ranges(r, -math.pi, 2 * math.pi / 360, [(-0.3, 0.3)])
    assert abs(f - 0.4) < 1e-9
