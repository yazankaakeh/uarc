#!/usr/bin/env python3
"""Summary of scripts/run_embedded.sh: one row per resource profile.

perception : processing_ms (detector compute) and image_to_detection_ms (camera frame -> detections
             on /uarc/detections, sim clock) as P50 / P95, FPS = detection messages per second
             (the node is capped at 10 Hz by design), max_fps = 1000 / P50 processing
cgroup     : CPU of ALL robot-computer nodes in % of one core (mean / P95), time throttled by the
             CPU quota (%), RAM peak (MB) - steady state and during the value missions
safety     : E-STOP command -> stop (t_response_ms) P50 / P95, violations
missions   : value missions (same unseen seeds as the main bench): reward vs ground truth
Writes results/embedded/summary.csv and prints a table.
"""
import csv
import glob
import os
import statistics as st

R = os.path.expanduser('~/uarc_ws/results')


def pct(v, q):
    v = sorted(v)
    return v[min(len(v) - 1, int(round(q / 100 * (len(v) - 1))))] if v else float('nan')


def perception(files):
    proc, age, fps = [], [], []
    for f in files:
        rows = list(csv.DictReader(open(f)))
        if len(rows) < 5:
            continue
        proc += [float(r['processing_ms']) for r in rows]
        age += [float(r['image_to_detection_ms']) for r in rows]
        w = [float(r['wall_time']) for r in rows]
        fps.append((len(w) - 1) / max(1e-6, w[-1] - w[0]))
    return proc, age, fps


def cgroup(files):
    cpu, thr, peak = [], [], 0.0
    for f in files:
        for line in open(f):
            if line.startswith('#'):
                peak = max(peak, float(line.split(',')[1]))
            elif line[0].isdigit():
                t, c, th, m = map(float, line.split(','))
                peak = max(peak, m)
                if t > 3:                                      # skip the start-up second(s)
                    cpu.append(c)
                    thr.append(th)
    return cpu, thr, peak


rows = []
for prof in ('desktop', 'jetson', 'pi', 'pi_tuned'):
    pf = glob.glob(f'{R}/perception/emb_{prof}.csv') + glob.glob(f'{R}/perception/emb_{prof}_s*.csv')
    if not pf:
        continue
    proc, age, fps = perception(pf)
    cs, ts, ps = cgroup([f'{R}/embedded/{prof}_steady_cgroup.csv'] if os.path.exists(f'{R}/embedded/{prof}_steady_cgroup.csv') else [])
    cm, tm, pm = cgroup(glob.glob(f'{R}/embedded/emb_{prof}_s*_cgroup.csv'))
    es = [r for r in csv.DictReader(open(f'{R}/control/emb_{prof}_estop.csv'))] if os.path.exists(f'{R}/control/emb_{prof}_estop.csv') else []
    resp = [float(r['t_response_ms']) for r in es if r['t_response_ms'] not in ('', 'nan')]
    sc = [r for r in csv.DictReader(open(f'{R}/value_mission/score.csv')) if r['tag'].startswith(f'emb_{prof}_s')] \
        if os.path.exists(f'{R}/value_mission/score.csv') else []
    rows.append(dict(
        profile=prof,
        proc_p50_ms=round(pct(proc, 50), 1), proc_p95_ms=round(pct(proc, 95), 1),
        latency_p50_ms=round(pct(age, 50), 1), latency_p95_ms=round(pct(age, 95), 1),
        fps=round(st.mean(fps), 1) if fps else '', max_fps=round(1000 / pct(proc, 50), 1) if proc else '',
        cpu_steady_mean=round(st.mean(cs), 0) if cs else '', cpu_mission_mean=round(st.mean(cm), 0) if cm else '',
        cpu_mission_p95=round(pct(cm, 95), 0) if cm else '',
        throttled_mission_pct=round(st.mean(tm), 1) if tm else '',
        ram_peak_mb=round(max(ps, pm), 0),
        estop_p50_ms=round(pct(resp, 50), 0) if resp else '', estop_p95_ms=round(pct(resp, 95), 0) if resp else '',
        estop_trials=len(resp), violations=sum(int(r['violations'] or 0) for r in es),
        missions=len(sc), reward_gt=round(st.mean(float(r['reward_gt']) for r in sc), 1) if sc else '',
        reward_true=round(st.mean(float(r['reward_true']) for r in sc), 1) if sc else '',
        found=round(st.mean(float(r['targets_found']) for r in sc), 2) if sc else '',
        false_tracks=sum(int(r['false_tracks']) for r in sc) if sc else ''))
os.makedirs(f'{R}/embedded', exist_ok=True)
if rows:
    with open(f'{R}/embedded/summary.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    for r in rows:
        print(' | '.join(f'{k}={v}' for k, v in r.items()))
