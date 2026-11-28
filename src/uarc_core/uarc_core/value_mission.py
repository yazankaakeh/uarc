"""Value-aware mission: explore, find targets, then visit them to collect the most reward
within a time budget (shared core; uses the normal mission manager for every move).

  1 EXPLORE  spin on the spot, then visit survey points and spin at each (camera sweeps 360 deg);
             /uarc/targets (camera + lidar target mapper) fills with located, classified targets
  2 PLAN     choose which targets to visit and in what order
               value   : exact search over visiting orders (<= 7 targets), maximising reward that
                         fits in the remaining time; ties -> shorter time
               nearest : baseline, always the nearest unvisited target while time remains
  3 COLLECT  drive to an approach point in front of each chosen target; a target counts as
             collected when the robot stops within `collect_m` of the target's estimated centre

Time model for planning: travel = distance / plan_speed + per_goal_s. Unknown class (colour
detector) -> `default_reward`. Result JSON on /uarc/value_mission/status (latched) and a row in
results/value_mission/<tag>.csv (with the estimated targets, so a benchmark can score it against
ground truth).

ros2 run uarc_core value_mission --ros-args -p planner:=value -p budget_s:=180.0 -p tag:=run1
"""
import itertools
import json
import math
import os
import time

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger

from uarc_interfaces.msg import ControlMode, RobotState, VelocityCommand
from uarc_interfaces.srv import SetControlMode, SetMission

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
HALF = {'cube': 0.20, 'cylinder': 0.20, 'sphere': 0.25, 'red_target': 0.20}


def plan_value(start, targets, budget, speed, per_goal):
    """Best (reward, -time) visiting order that fits in `budget` seconds (exhaustive, small n)."""
    best = (0, 0.0, [])
    idx = list(range(len(targets)))
    if len(idx) > 7:           # keep the search exact but bounded: 7 best by value / distance
        idx = sorted(idx, key=lambda i: -targets[i]['value'] / (0.5 + math.dist(start, (targets[i]['x'], targets[i]['y']))))[:7]
    for k in range(1, len(targets) + 1):
        for subset in itertools.combinations(idx, k):
            for order in itertools.permutations(subset):
                t, p, ok = 0.0, start, True
                for i in order:
                    q = (targets[i]['x'], targets[i]['y'])
                    t += math.dist(p, q) / speed + per_goal
                    p = q
                    if t > budget:
                        ok = False
                        break
                if ok:
                    r = sum(targets[i]['value'] for i in order)
                    if (r, -t) > (best[0], -best[1]):
                        best = (r, t, list(order))
    return best[2]


def plan_nearest(start, targets, budget, speed, per_goal):
    order, p, t, left = [], start, 0.0, set(range(len(targets)))
    while left:
        i = min(left, key=lambda j: math.dist(p, (targets[j]['x'], targets[j]['y'])))
        q = (targets[i]['x'], targets[i]['y'])
        dt = math.dist(p, q) / speed + per_goal
        if t + dt > budget:
            break
        t, p = t + dt, q
        order.append(i)
        left.discard(i)
    return order


class ValueMission(Node):
    def __init__(self):
        super().__init__('uarc_value_mission')
        dp = self.declare_parameter
        dp('tag', 'run')
        dp('planner', 'value')                 # value | expected | nearest
        # expected: value = reward x p_real, p_real from the mapper's evidence for the track
        # (heuristic: more observations and more viewpoints -> more likely real)
        dp('p_hits', 60.0)
        dp('p_views', 3.0)
        dp('budget_s', 180.0)                  # whole mission, exploration included
        dp('survey', [3.0, -1.5, 6.0, -1.0, 6.0, 3.0, 2.5, 2.5])   # x,y pairs (skipped if unreachable)
        dp('spin_rate', 0.6)
        dp('plan_speed', 0.3)                  # m/s used by the planner's time model
        dp('per_goal_s', 4.0)
        dp('default_reward', 10)
        dp('approach_m', 0.45)                 # stop this far in front of the target surface
        dp('collect_m', 1.25)                  # approach 0.45 + half size + goal tolerance 0.35 + margin
        self.state, self.targets, self.mstat, self.scanning = None, [], None, False
        self.create_subscription(RobotState, '/uarc/robot_state', lambda m: setattr(self, 'state', m), 10)
        self.create_subscription(String, '/uarc/targets', self._on_targets, LATCHED)
        self.create_subscription(String, '/uarc/mission_status', self._on_mstat, LATCHED)
        self.vpub = self.create_publisher(VelocityCommand, '/uarc/teleop/local/velocity', 10)
        self.spub = self.create_publisher(String, '/uarc/value_mission/status', LATCHED)
        self.reset_pub = self.create_publisher(String, '/uarc/targets/reset', 10)
        self.mode_cli = self.create_client(SetControlMode, '/uarc/set_control_mode')
        self.mission_cli = self.create_client(SetMission, '/uarc/set_mission')
        self.abort_cli = self.create_client(Trigger, '/uarc/abort')
        self.create_timer(0.1, self._heartbeat)
        self.t0 = None
        self.log = dict(planner=self.get_parameter('planner').value, events=[])

    # ------------------------------------------------------------------ io
    def _on_targets(self, m):
        try:
            self.targets = json.loads(m.data)
        except ValueError:
            pass

    def _on_mstat(self, m):
        try:
            self.mstat = json.loads(m.data)
        except ValueError:
            pass

    def _heartbeat(self):
        if self.scanning:
            v = VelocityCommand()
            v.header.stamp = self.get_clock().now().to_msg()
            v.yaw_rate = float(self.get_parameter('spin_rate').value)
            self.vpub.publish(v)

    def _call(self, cli, req, timeout=5.0):
        if not cli.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'{cli.srv_name} not available')
        f = cli.call_async(req)
        rclpy.spin_until_future_complete(self, f, timeout_sec=timeout)
        return f.result()

    def _mode(self, mode):
        r = self._call(self.mode_cli, SetControlMode.Request(mode=mode, source='local:value_mission'))
        if not r or not r.accepted:
            raise RuntimeError(f'mode {mode} refused: {r.message if r else "timeout"}')

    def _spin(self, seconds, until=None):
        t = time.time()
        while time.time() - t < seconds and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if until and until():
                return True
        return False

    def elapsed(self):
        return time.time() - self.t0

    def left(self):
        return self.get_parameter('budget_s').value - self.elapsed()

    def status(self, phase, **kw):
        d = dict(self.log, phase=phase, elapsed=round(self.elapsed(), 1), budget=self.get_parameter('budget_s').value,
                 targets=self.targets, **kw)
        self.spub.publish(String(data=json.dumps(d)))
        return d

    def pos(self):
        return (self.state.position.x, self.state.position.y)

    # ------------------------------------------------------------------ actions
    def goto(self, x, y, timeout=None):
        """Drive to (x, y) with the normal mission manager; True if reached."""
        if timeout is None:
            timeout = math.dist(self.pos(), (x, y)) / 0.12 + 15.0
        timeout = min(timeout, max(0.0, self.left()))
        prev = (self.mstat or {}).get('t_start')
        self._mode(ControlMode.MODE_AUTONOMOUS)
        r = self._call(self.mission_cli, SetMission.Request(waypoints=[Point(x=float(x), y=float(y))], target_label=''))
        if not r or not r.accepted:
            return False
        done = self._spin(timeout, until=lambda: self.mstat and self.mstat.get('t_start') not in (None, prev)
                          and self.mstat.get('state') in ('DONE', 'ABORTED'))
        if not done:
            self._call(self.abort_cli, Trigger.Request())
            self._mode(ControlMode.MODE_HOLD)
            return False
        return bool(self.mstat.get('success'))

    def spin360(self):
        self._mode(ControlMode.MODE_HOLD)
        self._spin(0.5)
        self._mode(ControlMode.MODE_MANUAL)
        self.scanning = True
        self._spin(min(2 * math.pi / self.get_parameter('spin_rate').value + 1.0, max(0.0, self.left())))
        self.scanning = False
        self._mode(ControlMode.MODE_HOLD)
        self._spin(0.5)

    # ------------------------------------------------------------------ mission
    def run(self):
        self._spin(30.0, until=lambda: self.state is not None)
        if self.state is None:
            raise RuntimeError('no /uarc/robot_state')
        self.reset_pub.publish(String(data='reset'))
        self._spin(1.0)
        self.t0 = time.time()
        gp = lambda k: self.get_parameter(k).value  # noqa: E731
        # 1 explore -------------------------------------------------------------
        self.status('explore')
        self.spin360()
        flat = list(gp('survey'))
        for x, y in zip(flat[0::2], flat[1::2]):
            if self.left() < 0.45 * gp('budget_s'):          # keep time for collecting
                break
            ok = self.goto(x, y)
            self.log['events'].append(dict(t=round(self.elapsed(), 1), ev='survey', x=x, y=y, reached=ok))
            self.status('explore')
            if ok:
                self.spin360()
        # 2 plan ----------------------------------------------------------------
        found = [dict(t, value=t['reward'] if t.get('reward') is not None else gp('default_reward')) for t in self.targets]
        for t in found:
            t['p_real'] = round(min(1.0, t.get('hits', 0) / gp('p_hits')) * min(1.0, t.get('views', 1) / gp('p_views')), 3)
            t['reward_nominal'] = t['value']
            if gp('planner') == 'expected':
                t['value'] = t['value'] * t['p_real']
        planner = plan_nearest if gp('planner') == 'nearest' else plan_value
        tp = time.time()
        order = planner(self.pos(), found, max(0.0, self.left()), gp('plan_speed'), gp('per_goal_s'))
        plan_ms = (time.time() - tp) * 1000
        self.log.update(found=found, plan=[found[i]['id'] for i in order], plan_ms=round(plan_ms, 2))
        self.status('collect')
        # 3 collect -------------------------------------------------------------
        collected = []
        for i in order:
            t = found[i]
            if self.left() <= 0:
                break
            px, py = self.pos()
            d = math.dist((px, py), (t['x'], t['y']))
            back = HALF.get(t['label'], 0.2) + gp('approach_m')
            ax, ay = (t['x'] - (t['x'] - px) / d * back, t['y'] - (t['y'] - py) / d * back) if d > back else (px, py)
            ok = self.goto(ax, ay)
            near = math.dist(self.pos(), (t['x'], t['y'])) <= gp('collect_m')
            if near:
                collected.append(t['id'])
            self.log['events'].append(dict(t=round(self.elapsed(), 1), ev='visit', id=t['id'], label=t['label'],
                                           reached=ok, collected=near))
            self.status('collect')
        self._mode(ControlMode.MODE_HOLD)
        reward = sum(t['reward_nominal'] for t in found if t['id'] in collected)
        res = self.status('done', collected=collected, reward_collected=reward, time_s=round(self.elapsed(), 1))
        d = os.path.join(os.environ.get('UARC_RESULTS', os.path.expanduser('~/uarc_ws/results')), 'value_mission')
        os.makedirs(d, exist_ok=True)
        with open(os.path.join(d, f'{gp("tag")}.json'), 'w') as f:
            json.dump(res, f, indent=1)
        self.get_logger().info(f'done: planner={gp("planner")} found={len(found)} collected={collected} '
                               f'reward={reward} time={res["time_s"]}s')


def main():
    rclpy.init()
    n = ValueMission()
    try:
        n.run()
    except KeyboardInterrupt:
        pass
    finally:
        n.scanning = False
        try:
            n._mode(ControlMode.MODE_HOLD)
        except Exception:
            pass
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
