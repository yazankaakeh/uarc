"""Application-level network emulator for the REMOTE operator link (no root / tc needed).

  remote teleop  --> /uarc/net/remote_tx/{velocity,goal}  --[delay, jitter, loss, outage]-->
                     /uarc/teleop/remote/{velocity,goal}  --> mode manager

Parameters (changeable at runtime with `ros2 param set /uarc_net_emulator <name> <value>`):
  delay_ms (one-way), jitter_ms (uniform +/-), loss_pct (0-100), outage (bool: drop everything),
  seed. Statistics are logged every 5 s and published on /uarc/net/stats (std_msgs/String JSON).
"""
import heapq
import itertools
import json
import random
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from uarc_interfaces.msg import MotionGoal, VelocityCommand


class NetEmulator(Node):
    def __init__(self):
        super().__init__('uarc_net_emulator')
        for k, v in dict(delay_ms=0.0, jitter_ms=0.0, loss_pct=0.0, outage=False, seed=1,
                         in_prefix='/uarc/net/remote_tx', out_prefix='/uarc/teleop/remote').items():
            self.declare_parameter(k, v)
        self.rng = random.Random(self.get_parameter('seed').value)
        out = self.get_parameter('out_prefix').value
        inp = self.get_parameter('in_prefix').value
        self.pubs = {'velocity': self.create_publisher(VelocityCommand, f'{out}/velocity', 10),
                     'goal': self.create_publisher(MotionGoal, f'{out}/goal', 10)}
        self.create_subscription(VelocityCommand, f'{inp}/velocity', lambda m: self._rx('velocity', m), 50)
        self.create_subscription(MotionGoal, f'{inp}/goal', lambda m: self._rx('goal', m), 50)
        self.stats_pub = self.create_publisher(String, '/uarc/net/stats', 10)
        self.q = []
        self.seq = itertools.count()
        self.n = dict(rx=0, tx=0, dropped=0)
        self.create_timer(0.001, self._release)
        self.create_timer(5.0, self._stats)
        self.get_logger().info(f'net emulator {inp}/* -> {out}/*')

    def p(self, k):
        return self.get_parameter(k).value

    def _rx(self, kind, msg):
        self.n['rx'] += 1
        if self.p('outage') or self.rng.random() * 100.0 < self.p('loss_pct'):
            self.n['dropped'] += 1
            return
        d = self.p('delay_ms') + self.rng.uniform(-1, 1) * self.p('jitter_ms')
        heapq.heappush(self.q, (time.monotonic() + max(0.0, d) / 1000.0, next(self.seq), kind, msg))

    def _release(self):
        now = time.monotonic()
        while self.q and self.q[0][0] <= now:
            _, _, kind, msg = heapq.heappop(self.q)
            self.pubs[kind].publish(msg)
            self.n['tx'] += 1

    def _stats(self):
        d = dict(self.n, delay_ms=self.p('delay_ms'), jitter_ms=self.p('jitter_ms'),
                 loss_pct=self.p('loss_pct'), outage=self.p('outage'), queued=len(self.q))
        self.stats_pub.publish(String(data=json.dumps(d)))
        self.get_logger().info(f'net: {d}')


def main():
    rclpy.init()
    n = NetEmulator()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
