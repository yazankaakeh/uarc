#!/usr/bin/env python3
"""Exact CPU / RAM of everything in one systemd slice (the UARC 'robot computer' nodes).

Reads the slice's cgroup v2 files once a second: cpu.stat (usage + CPU-quota throttling) and
memory.current; memory.peak at the end. Unlike per-process sampling this counts every process
and thread of the robot stack, including short-lived ones.
  cgroup_probe.py <slice-name> <out.csv> [duration_s]
"""
import os
import sys
import time

name, out = sys.argv[1], sys.argv[2]
dur = float(sys.argv[3]) if len(sys.argv) > 3 else 1e9
uid = os.getuid()
cg = f'/sys/fs/cgroup/user.slice/user-{uid}.slice/user@{uid}.service/{name}'


def stat():
    d = {}
    for line in open(f'{cg}/cpu.stat'):
        k, v = line.split()
        d[k] = int(v)
    return d


t0 = time.time()
while not os.path.isdir(cg) and time.time() - t0 < 300:       # slice appears with its first node
    time.sleep(0.5)
prev, tp, peak = stat(), time.time(), 0.0
with open(out, 'w') as f:
    f.write('t_s,cpu_pct,throttled_pct,mem_mb\n')
    while time.time() - t0 < dur and os.path.isdir(cg):
        time.sleep(1.0)
        try:
            s, t = stat(), time.time()
            mem = int(open(f'{cg}/memory.current').read()) / 1e6
            peak = max(peak, int(open(f'{cg}/memory.peak').read()) / 1e6)
        except OSError:
            break
        dt = t - tp
        cpu = (s['usage_usec'] - prev['usage_usec']) / 1e4 / dt          # % of one core
        thr = (s.get('nr_throttled', 0) - prev.get('nr_throttled', 0)) / max(1, s.get('nr_periods', 0) - prev.get('nr_periods', 0)) * 100
        f.write(f'{t - t0:.1f},{cpu:.1f},{thr:.1f},{mem:.1f}\n')
        f.flush()
        prev, tp = s, t
    f.write(f'# memory_peak_mb,{peak:.1f}\n')
