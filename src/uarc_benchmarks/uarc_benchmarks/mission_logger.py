"""Records the final result of each mission (task completion metrics) to CSV.

ros2 run uarc_benchmarks mission_logger --ros-args -p tag:=rover_trial_01
CSV: results/missions/missions.csv
"""
import json

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String

from uarc_benchmarks.common import CsvLog, results_dir, write_metadata


class MissionLogger(Node):
    def __init__(self):
        super().__init__('uarc_mission_logger')
        self.declare_parameter('tag', 'run')
        self.declare_parameter('exit_on_result', True)
        d = results_dir('missions')
        write_metadata(d, dict(tool='mission_logger'))
        self.log = CsvLog(f'{d}/missions.csv', ['tag', 'platform', 'state', 'success', 'duration_s',
                                                 'waypoints_reached', 'waypoints_total', 'target_label',
                                                 'target_found', 'time_to_target_s', 'reason'])
        self.running_t_start = None   # t_start of a mission this logger saw running
        self.create_subscription(String, '/uarc/mission_status', self._cb,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def _cb(self, m):
        r = json.loads(m.data)
        if r['state'] not in ('DONE', 'ABORTED'):
            if r['state'] != 'IDLE' and r.get('t_start') is not None:
                self.running_t_start = r['t_start']
            return
        # accept only the end of a mission we saw running (ignores latched/stale results)
        if self.running_t_start is None or r.get('t_start') != self.running_t_start:
            return
        ttt = (r['t_target'] - r['t_start']) if r.get('t_target') and r.get('t_start') else ''
        self.log.row(self.get_parameter('tag').value, r['platform'], r['state'], r['success'],
                     f"{r['duration']:.2f}" if r.get('duration') else '', r['waypoints_reached'],
                     r['waypoints_total'], r['target_label'], r['target_found'],
                     f'{ttt:.2f}' if ttt != '' else '', r['reason'])
        self.get_logger().info(f"mission {r['state']} success={r['success']} -> {self.log.path}")
        self.running_t_start = None
        if self.get_parameter('exit_on_result').value:
            raise SystemExit


def main():
    rclpy.init()
    n = MissionLogger()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
