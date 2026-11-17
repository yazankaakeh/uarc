import math
from uarc_navigation.geometry import Pose2D
from uarc_rover.diff_drive_controller import DiffDriveGotoController


def test_drives_forward_when_clear():
    v, w, reached, _ = DiffDriveGotoController().compute(Pose2D(0, 0, 0), (2, 0))
    assert v > 0 and abs(w) < 1e-6 and not reached


def test_rotates_in_place_when_blocked():
    r = [5.0] * 360
    for i in range(170, 191):
        r[i] = 0.3
    v, w, _, front = DiffDriveGotoController().compute(Pose2D(0, 0, 0), (2, 0),
                                                       (r, -math.pi, 2 * math.pi / 360, 10.0))
    assert v == 0.0 and abs(w) > 0 and front < 0.35


def test_reached():
    assert DiffDriveGotoController().compute(Pose2D(1.9, 0, 0), (2, 0))[2]
