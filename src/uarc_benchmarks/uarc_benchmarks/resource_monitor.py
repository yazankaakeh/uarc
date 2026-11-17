"""System + per-process CPU/RAM, GPU memory and Gazebo real-time factor at 1 Hz.

ros2 run uarc_benchmarks resource_monitor --ros-args -p duration_s:=60 -p tag:=rover_mission
CSV: results/resources/<tag>.csv
"""
import re
import subprocess
import threading
import time

import psutil
import rclpy
from rclpy.node import Node

from uarc_benchmarks.common import CsvLog, results_dir, write_metadata

GROUPS = {
    'gazebo': re.compile(r'gz|ruby'),
    'px4': re.compile(r'^px4'),
    'xrce_agent': re.compile(r'MicroXRCEAgent'),
    'uarc_nodes': re.compile(r'rover_adapter|drone_adapter|mission_manager|perception_node'),
    'ros_other': re.compile(r'parameter_bridge|ros2|python3'),
}


class RtfReader(threading.Thread):
    """Streams `gz topic -e -t /stats` (gz.msgs.WorldStatistics) and keeps the last RTF."""

    def __init__(self, topic):
        super().__init__(daemon=True)
        self.topic, self.rtf = topic, float('nan')

    def run(self):
        try:
            p = subprocess.Popen(['gz', 'topic', '-e', '-t', self.topic], stdout=subprocess.PIPE,
                                 stderr=subprocess.DEVNULL, text=True)
            for line in p.stdout:
                if line.strip().startswith('real_time_factor:'):
                    self.rtf = float(line.split(':', 1)[1])
        except FileNotFoundError:
            pass


def gpu_mem():
    try:
        o = subprocess.run(['nvidia-smi', '--query-gpu=memory.used,utilization.gpu',
                            '--format=csv,noheader,nounits'], capture_output=True, text=True,
                           timeout=3).stdout.strip().split(',')
        return float(o[0]), float(o[1])
    except Exception:
        return float('nan'), float('nan')


class Monitor(Node):
    def __init__(self):
        super().__init__('uarc_resource_monitor')
        self.declare_parameter('duration_s', 60.0)
        self.declare_parameter('tag', 'run')
        self.declare_parameter('stats_topic', '/stats')
        tag = self.get_parameter('tag').value
        d = results_dir('resources')
        write_metadata(d, dict(tool='resource_monitor', tag=tag))
        hdr = ['t_s', 'cpu_total_pct', 'ram_used_mb', 'gpu_mem_mb', 'gpu_util_pct', 'gz_rtf']
        for g in GROUPS:
            hdr += [f'{g}_cpu_pct', f'{g}_rss_mb']
        self.log = CsvLog(f'{d}/{tag}.csv', hdr)
        self.rtf = RtfReader(self.get_parameter('stats_topic').value)
        self.rtf.start()
        psutil.cpu_percent(None)
        self.procs = {}
        self.t0 = time.monotonic()
        self.create_timer(1.0, self._sample)

    def _sample(self):
        t = time.monotonic() - self.t0
        if t > self.get_parameter('duration_s').value:
            self.get_logger().info(f'done -> {self.log.path}')
            raise SystemExit
        agg = {g: [0.0, 0.0] for g in GROUPS}
        for p in psutil.process_iter(['pid', 'name', 'cmdline']):
            try:
                if p.pid not in self.procs:
                    p.cpu_percent(None)
                    self.procs[p.pid] = p
                    continue
                name = ' '.join(p.info['cmdline'] or [p.info['name'] or ''])
                for g, rx in GROUPS.items():
                    if rx.search(p.info['name'] or '') or rx.search(name):
                        agg[g][0] += p.cpu_percent(None)
                        agg[g][1] += p.memory_info().rss / 1e6
                        break
            except (psutil.NoSuchProcess, psutil.AccessDenied):
                continue
        gm, gu = gpu_mem()
        row = [f'{t:.1f}', psutil.cpu_percent(None), round(psutil.virtual_memory().used / 1e6, 1),
               gm, gu, self.rtf.rtf]
        for g in GROUPS:
            row += [round(agg[g][0], 1), round(agg[g][1], 1)]
        self.log.row(*row)


def main():
    rclpy.init()
    n = Monitor()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
