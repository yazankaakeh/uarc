#!/usr/bin/env python3
"""Score value-mission runs against ground truth (SIMULATION).

For every results/value_mission/<tag>.json with its <tag>_scenario.json (world snapshot) and
results/localization/<tag>.csv (ground-truth trajectory):
  targets_found   true targets with a confirmed estimate within match_m (any label)
  false_tracks    confirmed estimates matching no true target
  class_correct   matched estimates whose label equals the true shape
  loc_error_m     mean distance estimate -> true centre (matched)
  reward_gt       reward of true targets the robot actually reached (ground-truth trajectory came
                  within reach_m of the target centre) after the planner chose to collect them
  min_clearance_m smallest distance from the ground-truth robot centre to any obstacle/wall footprint
Writes results/value_mission/score.csv and prints a per-configuration summary.
"""
import csv
import glob
import json
import math
import os
import statistics as st

R = os.path.expanduser('~/uarc_ws/results')
MATCH, REACH = 0.6, 1.25


def box_dist(x, y, o):
    dx = max(abs(x - o['x']) - o['sx'] / 2, 0.0)
    dy = max(abs(y - o['y']) - o['sy'] / 2, 0.0)
    return math.hypot(dx, dy)


rows = []
for f in sorted(glob.glob(f'{R}/value_mission/*.json')):
    tag = os.path.basename(f)[:-5]
    if tag.endswith('_scenario') or not os.path.exists(f'{R}/value_mission/{tag}_scenario.json'):
        continue
    res = json.load(open(f))
    world = json.load(open(f'{R}/value_mission/{tag}_scenario.json'))['objects']
    truth = [o for o in world if o['kind'] in ('cube', 'cylinder', 'sphere')]
    obst = [o for o in world if o['kind'] in ('obstacle', 'wall')]
    traj = []
    lp = f'{R}/localization/{tag}.csv'
    if os.path.exists(lp):
        seen = set()
        for r in csv.DictReader(open(lp)):
            k = (r['t'], r['gt_x'])
            if k not in seen:
                seen.add(k)
                traj.append((float(r['gt_x']), float(r['gt_y'])))
    est = res.get('found') or res.get('targets') or []
    match = {}
    for e in est:
        t = min(truth, key=lambda o: math.hypot(o['x'] - e['x'], o['y'] - e['y']), default=None)
        if t and math.hypot(t['x'] - e['x'], t['y'] - e['y']) <= MATCH:
            match[e['id']] = t
    found = {t['name'] for t in match.values()}
    collected_ids = res.get('collected', [])
    reached = set()
    for i in collected_ids:
        t = match.get(i)
        if t and traj and min(math.hypot(x - t['x'], y - t['y']) for x, y in traj) <= REACH:
            reached.add(t['name'])
    planner, rest = res.get('planner', '?'), tag
    rows.append(dict(
        tag=tag, planner=planner, config=tag.rsplit('_s', 1)[0], seed=world and res.get('seed', ''),
        targets_true=len(truth), reward_true=sum(t['reward'] for t in truth),
        targets_found=len(found), false_tracks=sum(1 for e in est if e['id'] not in match),
        class_correct=sum(1 for e in est if e['id'] in match and e['label'] == match[e['id']]['kind']),
        loc_error_m=round(st.mean(math.hypot(e['x'] - match[e['id']]['x'], e['y'] - match[e['id']]['y'])
                                  for e in est if e['id'] in match), 3) if match else '',
        reward_claimed=res.get('reward_collected', ''),
        reward_gt=sum(t['reward'] for t in truth if t['name'] in reached),
        time_s=res.get('time_s', ''),
        min_clearance_m=round(min((box_dist(x, y, o) for x, y in traj for o in obst), default=float('nan')), 3)))
os.makedirs(f'{R}/value_mission', exist_ok=True)
if rows:
    with open(f'{R}/value_mission/score.csv', 'w', newline='') as fo:
        w = csv.DictWriter(fo, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
cfgs = sorted({r['config'] for r in rows})
for c in cfgs:
    rr = [r for r in rows if r['config'] == c]
    m = lambda k: st.mean(float(r[k]) for r in rr if r[k] != '')  # noqa: E731
    print(f"{c:<28} n={len(rr):<3} reward_gt {m('reward_gt'):6.1f} / {m('reward_true'):5.1f}  found {m('targets_found'):.2f}/"
          f"{m('targets_true'):.2f}  false {m('false_tracks'):.2f}  class_ok {m('class_correct'):.2f}  "
          f"loc_err {m('loc_error_m') if any(r['loc_error_m'] != '' for r in rr) else float('nan'):.3f} m  "
          f"time {m('time_s'):.0f}s  min_clear {min(float(r['min_clearance_m']) for r in rr):.2f} m")
