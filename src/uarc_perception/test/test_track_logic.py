from uarc_perception.track_logic import filter_confirmed


def T(i, label, x, y, hits):
    return dict(id=i, label=label, x=x, y=y, hits=hits)


def ids(ts):
    return [t['id'] for t in ts]


def test_two_classes_at_one_place_keep_the_stronger():
    c = [T(1, 'cylinder', 2.0, 2.0, 120), T(2, 'cube', 2.2, 2.1, 30)]
    assert ids(filter_confirmed(c, 0.4, 0.7)) == [1]


def test_same_class_duplicate_keeps_the_stronger():
    # seed 7 adaptive run of 2026-12-05: one cube confirmed twice, 0.6 m apart
    c = [T(4, 'cube', 2.784, 2.115, 55), T(7, 'cube', 2.828, 2.708, 26), T(8, 'cylinder', 2.763, 4.05, 67)]
    assert ids(filter_confirmed(c, 0.4, 0.7)) == [4, 8]


def test_two_real_objects_of_one_class_are_kept():
    # the scenario engine places objects at least about 1.3 m apart
    c = [T(1, 'sphere', 1.0, 1.0, 200), T(2, 'sphere', 2.3, 1.0, 180)]
    assert ids(filter_confirmed(c, 0.4, 0.7)) == [1, 2]


def test_weak_track_between_two_objects_removes_neither():
    c = [T(1, 'cube', 0.0, 0.0, 100), T(2, 'cube', 0.65, 0.0, 30), T(3, 'cube', 1.3, 0.0, 60)]
    assert ids(filter_confirmed(c, 0.4, 0.7)) == [1, 3]


def test_tie_goes_to_the_older_track():
    c = [T(5, 'cube', 1.0, 1.0, 40), T(3, 'cube', 1.2, 1.0, 40)]
    assert ids(filter_confirmed(c, 0.4, 0.7)) == [3]


def test_zero_radius_switches_a_rule_off():
    c = [T(1, 'cube', 1.0, 1.0, 50), T(2, 'cube', 1.3, 1.0, 40), T(3, 'cylinder', 1.1, 1.0, 30)]
    assert ids(filter_confirmed(c, 0.0, 0.0)) == [1, 2, 3]
    assert ids(filter_confirmed(c, 0.4, 0.0)) == [1, 2]
