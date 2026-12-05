"""Adaptive exploration helpers for the value mission (pure Python + numpy, no ROS).

Used when the value mission runs with adaptive:=true, so it also works in worlds it has never
seen (random scenarios) instead of relying on survey points tuned for the default arena:

  next_view       where to look next: a free place in the robot's own lidar map, clear of
                  obstacles, inside the search area and not yet covered by an earlier view
  pick_candidate  which unconfirmed sighting deserves a closer look
  standoff        a point `dist` metres in front of a sighting, on the line from the robot
"""
import math

import numpy as np

OCC, FREE = 65, 35          # occupancy thresholds (0..100), as in the GUI map


def _box_sum(a, r):
    """Sum of `a` over the (2r+1)^2 window around every cell (zero outside the array)."""
    h, w = a.shape
    s = np.zeros((h + 1, w + 1), np.int32)
    s[1:, 1:] = a.astype(np.int32).cumsum(0).cumsum(1)
    j0, j1 = np.clip(np.arange(h) - r, 0, h), np.clip(np.arange(h) + r + 1, 0, h)
    i0, i1 = np.clip(np.arange(w) - r, 0, w), np.clip(np.arange(w) + r + 1, 0, w)
    return s[j1][:, i1] - s[j0][:, i1] - s[j1][:, i0] + s[j0][:, i0]


def next_view(grid, res, x0, y0, robot, visited, area, sep=3.0, clearance=0.55, step=0.25):
    """Next place to survey from, or None when the search area is covered.

    grid: 2-D int array, row = y, -1 unknown, 0..100 occupancy; (x0, y0) = world position of
    cell (0, 0); robot = (x, y); visited = [(x, y)] places already surveyed;
    area = (xmin, xmax, ymin, ymax). A candidate must be seen-free, have no occupied cell within
    `clearance` and lie at least `sep` from every visited place. Of those, the one nearest to the
    robot wins (short hops), with a small bonus for being far from what was already covered.
    """
    g = np.asarray(grid)
    free = _box_sum((g >= 0) & (g < FREE), 2) >= 13            # mostly free in a 5x5 window
    blocked = _box_sum(g >= OCC, max(1, int(math.ceil(clearance / res)))) > 0
    ok = free & ~blocked
    k = max(1, int(round(step / res)))
    best, best_score = None, None
    for j in range(0, g.shape[0], k):
        y = y0 + (j + 0.5) * res
        if not area[2] <= y <= area[3]:
            continue
        for i in np.nonzero(ok[j, ::k])[0] * k:
            x = x0 + (i + 0.5) * res
            if not area[0] <= x <= area[1]:
                continue
            far = min(math.hypot(x - vx, y - vy) for vx, vy in visited) if visited else sep
            if far < sep:
                continue
            score = math.hypot(x - robot[0], y - robot[1]) - 0.3 * far
            if best_score is None or score < best_score:
                best, best_score = (round(float(x), 2), round(float(y), 2)), score
    return best


def pick_candidate(cands, confirmed, checked, min_hits=3, near=0.9):
    """The unconfirmed sighting most worth a closer look (most observations first), or None.

    Sightings next to a confirmed target (the same object, located a little differently) or next
    to a spot that was already checked are skipped.
    """
    def lonely(c, pts):
        return all(math.hypot(c['x'] - x, c['y'] - y) > near for x, y in pts)

    pool = [c for c in cands if c.get('hits', 0) >= min_hits
            and lonely(c, [(t['x'], t['y']) for t in confirmed]) and lonely(c, checked)]
    return max(pool, key=lambda c: c['hits']) if pool else None


def standoff(robot, target, dist):
    """Point `dist` before `target` on the line from `robot` (the robot's place if already closer)."""
    d = math.hypot(target[0] - robot[0], target[1] - robot[1])
    if d <= dist:
        return robot
    k = (d - dist) / d
    return robot[0] + (target[0] - robot[0]) * k, robot[1] + (target[1] - robot[1]) * k
