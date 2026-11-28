#!/usr/bin/env python3
"""Summarise UARC result CSVs (mean / median / p95 / n) -> results/SUMMARY.md + summary.csv.
Only reads measured data; prints nothing it did not find."""
import csv
import glob
import re
import math
import os
import statistics as st

R = os.environ.get('UARC_RESULTS', os.path.expanduser('~/uarc_ws/results'))


def num(v):
    try:
        x = float(v)
        return x if math.isfinite(x) else None
    except (TypeError, ValueError):
        return None


def stats(xs):
    xs = sorted(x for x in xs if x is not None)
    if not xs:
        return None
    p95 = xs[min(len(xs) - 1, int(math.ceil(0.95 * len(xs))) - 1)]
    return dict(n=len(xs), mean=st.fmean(xs), median=st.median(xs), p95=p95, min=xs[0], max=xs[-1])


rows = []


def add(group, metric, unit, xs, src):
    s = stats(xs)
    if s:
        rows.append(dict(group=group, metric=metric, unit=unit, src=os.path.relpath(src, R), **s))


def read(path):
    with open(path) as f:
        return list(csv.DictReader(f))


for p in sorted(glob.glob(f'{R}/latency/*.csv')):
    d = read(p)
    for size in sorted({int(r['payload_bytes']) for r in d}):
        add('ROS 2 latency (one-way est.)', f'{size} B payload', 'ms',
            [num(r['one_way_est_ms']) for r in d if int(r['payload_bytes']) == size], p)
for p in sorted(glob.glob(f'{R}/command/*.csv')):
    d = read(p)
    plat = d[0]['platform'] if d else '?'
    add(f'Command response ({plat})', 'goal -> adapter ack', 'ms', [num(r['ack_ms']) for r in d], p)
    add(f'Command response ({plat})', 'goal -> physical motion', 'ms', [num(r['motion_ms']) for r in d], p)
for p in sorted(glob.glob(f'{R}/perception/*.csv')):
    d = read(p)
    b = d[0]['backend'] if d else '?'
    tag = os.path.basename(p)[:-4]
    add(f'Perception [{b}] {tag}', 'detector processing', 'ms', [num(r['processing_ms']) for r in d], p)
    add(f'Perception [{b}] {tag}', 'image -> detection age (sim clock)', 'ms',
        [num(r['image_to_detection_ms']) for r in d], p)
for p in sorted(glob.glob(f'{R}/resources/*.csv')):
    d = read(p)
    tag = os.path.basename(p)[:-4]
    for col, unit in [('cpu_total_pct', '% (all cores=100*N)'), ('ram_used_mb', 'MB'), ('gpu_mem_mb', 'MB'),
                      ('gpu_util_pct', '%'), ('gz_rtf', 'x'), ('gazebo_cpu_pct', '% of 1 core'),
                      ('px4_cpu_pct', '% of 1 core'), ('uarc_nodes_cpu_pct', '% of 1 core'),
                      ('uarc_nodes_rss_mb', 'MB'), ('gazebo_rss_mb', 'MB')]:
        xs = [num(r.get(col)) for r in d]
        if any(x for x in xs if x):
            add(f'Resources {tag}', col, unit, xs, p)
for p in sorted(glob.glob(f'{R}/control/*.csv')):
    d = read(p)
    if not d:
        continue
    g = f"Supervisory control [{d[0]['platform']}] {os.path.basename(p)[:-4]}"
    for col, label in (('t_mode_ms', 'request -> mode change seen'), ('t_cmd_ms', 'request -> command at adapter'),
                       ('t_response_ms', 'request -> vehicle response')):
        add(g, label, 'ms', [num(r[col]) for r in d], p)
    rows.append(dict(group=g, metric='violations (sum)', unit='count', src=os.path.relpath(p, R), n=len(d),
                     mean=sum(int(r['violations']) for r in d), median=float('nan'), p95=float('nan'),
                     min=min(int(r['violations']) for r in d), max=max(int(r['violations']) for r in d)))
mp = f'{R}/missions/missions.csv'
if os.path.exists(mp):
    d = read(mp)
    def mkey(r):   # rover missions run with SLAM / wheel odometry are reported separately
        m = re.match(r'rover_(slam|wheel_odom)_', r['tag'])
        return r['platform'] + (f' [{m.group(1)}]' if m else '')
    for plat in sorted({mkey(r) for r in d}):
        dd = [r for r in d if mkey(r) == plat]
        ok = sum(r['success'] == 'True' for r in dd)
        rows.append(dict(group=f'Missions ({plat})', metric='success rate', unit='trials',
                         src='missions/missions.csv', n=len(dd), mean=ok / len(dd), median=float('nan'),
                         p95=float('nan'), min=ok, max=len(dd)))
        add(f'Missions ({plat})', 'duration (successful)', 's',
            [num(r['duration_s']) for r in dd if r['success'] == 'True'], mp)
for p in sorted(glob.glob(f'{R}/detection/*.csv')):
    d = read(p)
    if not d:
        continue
    g = f"Detection accuracy [{d[0]['backend']}] {os.path.basename(p)[:-4]}"
    c = {k: sum(k in r['outcome'].split('+') for r in d) for k in ('TP', 'FP', 'FN', 'TN', 'IGN')}
    scored = len(d) - c['IGN']
    prec = c['TP'] / (c['TP'] + c['FP']) if c['TP'] + c['FP'] else float('nan')
    rec = c['TP'] / (c['TP'] + c['FN']) if c['TP'] + c['FN'] else float('nan')
    f1 = 2 * prec * rec / (prec + rec) if prec + rec else float('nan')
    for metric, val, lo, hi in (('precision', prec, c['TP'], c['TP'] + c['FP']),
                                ('recall', rec, c['TP'], c['TP'] + c['FN']),
                                ('F1', f1, c['TP'], scored),
                                ('accuracy (scored frames)', (c['TP'] + c['TN']) / scored if scored else float('nan'),
                                 c['TP'] + c['TN'], scored)):
        rows.append(dict(group=g, metric=metric, unit='ratio', src=os.path.relpath(p, R), n=scored, mean=val,
                         median=float('nan'), p95=float('nan'), min=lo, max=hi))
    add(g, 'bearing error (TP)', 'deg', [num(r['err_deg']) for r in d if r['outcome'] == 'TP'], p)
    for lo_m, hi_m in ((0, 3), (3, 6), (6, 99)):
        band = [r for r in d if r['gt'] == 'pos' and lo_m <= float(r['dist_m']) < hi_m]
        if band:
            tp = sum(r['outcome'] == 'TP' for r in band)
            rows.append(dict(group=g, metric=f'recall at {lo_m}-{hi_m if hi_m < 99 else "max"} m', unit='ratio',
                             src=os.path.relpath(p, R), n=len(band), mean=tp / len(band), median=float('nan'),
                             p95=float('nan'), min=tp, max=len(band)))
# localization: pooled over all mission trials of one run mode (slam_* / wheel_odom_* files)
pool = {}
for p in sorted(glob.glob(f'{R}/localization/*.csv')):
    b = os.path.basename(p)
    mode = ('slam run' if b.startswith('slam_') else 'wheel-odom run' if b.startswith('wheel_odom_')
            else 'value missions, ground-truth nav')
    d = read(p)
    for src in sorted({r['source'] for r in d}):
        dd = [r for r in d if r['source'] == src]
        e = pool.setdefault((src, mode), dict(pos=[], yaw=[], final=[], files=0))
        e['pos'] += [num(r['pos_err_m']) for r in dd]
        e['yaw'] += [num(r['yaw_err_deg']) for r in dd]
        if dd and num(dd[-1]['dist_travelled_m']):
            e['final'].append(100 * num(dd[-1]['pos_err_m']) / num(dd[-1]['dist_travelled_m']))
        e['files'] += 1
for (src, mode), e in sorted(pool.items()):
    g = f'Localization [{src}] ({mode}, {e["files"]} missions)'
    src_dir = f'{R}/localization'
    add(g, 'position error', 'm', e['pos'], src_dir)
    add(g, 'heading error', 'deg', e['yaw'], src_dir)
    add(g, 'final error / distance travelled (per mission)', '%', e['final'], src_dir)
for p in sorted(glob.glob(f'{R}/scene/*.csv')):
    d = read(p)
    if not d:
        continue
    b = next((r['backend'] for r in d if r['backend']), '?')
    g = f'Scene detection [{b}] {os.path.basename(p)[:-4]}'
    c = {k: sum(r['outcome'] == k for r in d) for k in ('TP', 'FP', 'FN')}
    def ratio(metric, a, n, src=p):
        rows.append(dict(group=g, metric=metric, unit='ratio', src=os.path.relpath(src, R), n=n,
                         mean=a / n if n else float('nan'), median=float('nan'), p95=float('nan'), min=a, max=n))
    ratio('precision', c['TP'], c['TP'] + c['FP'])
    ratio('recall', c['TP'], c['TP'] + c['FN'])
    cls = [r for r in d if r['outcome'] == 'TP' and r['class_ok'] in ('True', 'False')]
    if cls:
        ratio('shape (class) accuracy of TPs', sum(r['class_ok'] == 'True' for r in cls), len(cls))
    for k in ('cube', 'cylinder', 'sphere'):
        kk = [r for r in d if r['kind'] == k and r['outcome'] in ('TP', 'FN')]
        if kk:
            ratio(f'recall {k}', sum(r['outcome'] == 'TP' for r in kk), len(kk))
    add(g, 'bearing error (TP)', 'deg', [num(r['err_deg']) for r in d if r['outcome'] == 'TP'], p)
rp = f'{R}/reuse/reuse.csv'
if os.path.exists(rp):
    last = {}
    for r in read(rp):
        last[(r.get('scope', 'proposal_scope'), r['platform'])] = r
    for (scope, plat), r in last.items():
        rows.append(dict(group=f'Software reuse (SLOC) [{scope}]', metric=f'{plat}: shared/(shared+specific)', unit='ratio',
                         src='reuse/reuse.csv', n=1, mean=float(r['reuse_ratio']), median=float('nan'),
                         p95=float('nan'), min=int(r['shared_sloc']), max=int(r['specific_sloc'])))

with open(f'{R}/summary.csv', 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=['group', 'metric', 'unit', 'n', 'mean', 'median', 'p95', 'min', 'max', 'src'])
    w.writeheader()
    w.writerows(rows)
fmt = lambda x: '' if x is None or (isinstance(x, float) and math.isnan(x)) else (f'{x:.3f}' if isinstance(x, float) else str(x))  # noqa: E731
with open(f'{R}/SUMMARY.md', 'w') as f:
    f.write('# UARC measured results (SIMULATION)\n\nGenerated by scripts/summarize_results.py from the CSVs in this folder.\n\n')
    f.write('| Group | Metric | Unit | n | mean | median | p95 | min | max |\n|---|---|---|---|---|---|---|---|---|\n')
    for r in rows:
        f.write(f"| {r['group']} | {r['metric']} | {r['unit']} | {r['n']} | {fmt(r['mean'])} | {fmt(r['median'])} | "
                f"{fmt(r['p95'])} | {fmt(r['min'])} | {fmt(r['max'])} |\n")
print(open(f'{R}/SUMMARY.md').read())
