import numpy as np

from uarc_core.explore_logic import next_view, pick_candidate, standoff

RES, X0, Y0 = 0.05, -2.5, -4.0
AREA = (0.6, 7.4, -2.4, 5.4)


def grid(free=((0.0, 8.0), (-3.0, 6.0)), boxes=()):
    g = np.full((240, 240), -1, np.int16)
    cell = lambda x, y: (int((y - Y0) / RES), int((x - X0) / RES))  # noqa: E731
    (xa, xb), (ya, yb) = free
    (j0, i0), (j1, i1) = cell(xa, ya), cell(xb, yb)
    g[j0:j1, i0:i1] = 0
    for x, y, sx, sy in boxes:
        (j0, i0), (j1, i1) = cell(x - sx / 2, y - sy / 2), cell(x + sx / 2, y + sy / 2)
        g[j0:j1 + 1, i0:i1 + 1] = 100
    return g


def test_next_view_is_free_clear_and_far_enough():
    g = grid(boxes=[(3.0, 0.0, 0.6, 0.6)])
    p = next_view(g, RES, X0, Y0, (0.0, 0.0), [(0.0, 0.0)], AREA)
    assert p is not None
    assert AREA[0] <= p[0] <= AREA[1] and AREA[2] <= p[1] <= AREA[3]
    assert np.hypot(*p) >= 3.0                                        # not yet covered
    assert max(abs(p[0] - 3.0), abs(p[1])) > 0.3 + 0.5               # clear of the obstacle
    assert np.hypot(*p) < 3.6                                         # a short hop, not the far corner


def test_next_view_none_when_covered_or_unknown():
    g = grid()
    views = [(x, y) for x in (1, 3, 5, 7) for y in (-2, 0, 2, 4)]
    assert next_view(g, RES, X0, Y0, (0.0, 0.0), views, AREA, sep=3.0) is None
    assert next_view(np.full((240, 240), -1, np.int16), RES, X0, Y0, (0.0, 0.0), [(0.0, 0.0)], AREA) is None


def test_next_view_stays_in_seen_space():
    g = grid(free=((0.0, 4.0), (-3.0, 6.0)))                          # east half never seen
    for _ in range(4):
        p = next_view(g, RES, X0, Y0, (0.0, 0.0), [(0.0, 0.0)], AREA)
        assert p is not None and p[0] < 4.0


def test_pick_candidate():
    cands = [dict(id=1, x=1.0, y=1.0, hits=2), dict(id=2, x=2.0, y=5.0, hits=9),
             dict(id=3, x=5.0, y=5.0, hits=16), dict(id=4, x=5.4, y=4.9, hits=30)]
    confirmed = [dict(id=9, x=5.5, y=4.9)]
    assert pick_candidate(cands, confirmed, [])['id'] == 2            # 3, 4: same object as #9; 1: too few
    assert pick_candidate(cands, confirmed, [(2.1, 5.2)]) is None     # already checked there
    assert pick_candidate(cands, [], [])['id'] == 4


def test_standoff():
    x, y = standoff((0.0, 0.0), (4.0, 0.0), 1.5)
    assert abs(x - 2.5) < 1e-9 and abs(y) < 1e-9
    assert standoff((0.0, 0.0), (1.0, 0.0), 1.5) == (0.0, 0.0)
