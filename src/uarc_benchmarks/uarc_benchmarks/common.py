"""Shared helpers for UARC measurement tools: CSV writing + run metadata."""
import csv
import json
import os
import platform
import subprocess
import time


def results_dir(sub: str) -> str:
    base = os.environ.get('UARC_RESULTS', os.path.expanduser('~/uarc_ws/results'))
    d = os.path.join(base, sub)
    os.makedirs(d, exist_ok=True)
    return d


class CsvLog:
    def __init__(self, path: str, header):
        self.path = path
        new = not os.path.exists(path)
        self.f = open(path, 'a', newline='')
        self.w = csv.writer(self.f)
        if new:
            self.w.writerow(header)

    def row(self, *vals):
        self.w.writerow(vals)
        self.f.flush()

    def close(self):
        self.f.close()


def _cmd(c):
    try:
        return subprocess.run(c, shell=True, capture_output=True, text=True, timeout=10).stdout.strip()
    except Exception:
        return ''


def write_metadata(directory: str, extra: dict = None):
    meta = dict(
        time=time.strftime('%Y-%m-%dT%H:%M:%S%z'),
        environment='SIMULATION',
        host=platform.node(), kernel=platform.release(), python=platform.python_version(),
        ros_distro=os.environ.get('ROS_DISTRO', ''), rmw=os.environ.get('RMW_IMPLEMENTATION', 'default'),
        gz=_cmd('gz sim --version | head -1'),
        px4=_cmd('git -C ~/PX4-Autopilot describe --tags 2>/dev/null'),
        uarc_git=_cmd('git -C ~/uarc_ws rev-parse --short HEAD 2>/dev/null'),
        cpu=_cmd("lscpu | grep 'Model name' | cut -d: -f2 | xargs"), nproc=os.cpu_count(),
        mem_total_gb=round(os.sysconf('SC_PAGE_SIZE') * os.sysconf('SC_PHYS_PAGES') / 1e9, 1),
        gpu=_cmd('nvidia-smi --query-gpu=name,memory.total,driver_version --format=csv,noheader'),
    )
    meta.update(extra or {})
    with open(os.path.join(directory, 'metadata.json'), 'w') as f:
        json.dump(meta, f, indent=2)
    return meta
