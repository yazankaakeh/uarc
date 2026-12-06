"""Pure track filtering for the target mapper (no ROS), so it can be unit-tested."""
import math


def filter_confirmed(conf, merge_m, dup_m):
    """Keep one confirmed track per physical object.

    Two tracks are the same object when they are closer than `merge_m` with different labels (one
    object classified as two shapes) or closer than `dup_m` with the same label (one object
    located at two places, for example after pose drift). The track seen more often is kept; a
    tie goes to the older id. Tracks are taken strongest first and compared only with tracks
    already kept, so a weak track lying between two real objects cannot remove either of them.
    A radius of 0 switches that rule off.
    """
    kept = []
    for t in sorted(conf, key=lambda t: (-t['hits'], t['id'])):
        for o in kept:
            d = math.hypot(o['x'] - t['x'], o['y'] - t['y'])
            if d < (dup_m if o['label'] == t['label'] else merge_m):
                break
        else:
            kept.append(t)
    return sorted(kept, key=lambda t: t['id'])
