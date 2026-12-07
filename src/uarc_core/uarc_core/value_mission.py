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

adaptive:=true (rover; default false, so the recorded benchmarks keep their fixed procedure) makes
the mission cope with worlds it has never seen (random scenarios):
  explore      survey points are chosen from the robot's own lidar map (/uarc/map) instead of the
               fixed list: free, clear of obstacles, not yet covered (explore_logic.next_view)
  investigate  unconfirmed sightings (/uarc/targets/candidates: something red seen a few times,
               not enough to count) get a closer look: drive to `check_standoff` m in front, face
               it and sweep the camera, so it is either confirmed or stays ignored
  re-plan      targets confirmed while collecting are planned and collected in a further pass

ros2 run uarc_core value_mission --ros-args -p planner:=value -p budget_s:=180.0 -p tag:=run1
"""
import itertools
import json
import math
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger

from uarc_interfaces.msg import ControlMode, RobotState, VelocityCommand
from uarc_interfaces.srv import SetControlMode, SetMission
from uarc_core.explore_logic import next_view, pick_candidate, standoff
from uarc_navigation.geometry import wrap_angle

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
        dp('look', 'auto')                     # at a survey point: spin (full turn) | step (360 rig) | auto
        dp('rig_dwell_s', 2.0)                 # 360 rig: stand still this long, turn 45 deg, stand again
        dp('plan_speed', 0.3)                  # m/s used by the planner's time model
        dp('per_goal_s', 4.0)
        dp('default_reward', 10)
        dp('approach_m', 0.45)                 # stop this far in front of the target surface
        dp('collect_m', 1.25)                  # approach 0.45 + half size + goal tolerance 0.35 + margin
        # platform:=drone (same planner and targets; only the motion primitives differ):
        #   explore = take off and hover `dwell_s` over each survey point (downward camera, no spin)
        #   collect = hover straight over the target (approach 0, collect_m ~ 0.6 horizontally)
        #   end     = fly home and land (after the result is written)
        dp('platform', 'rover')                # rover | drone
        dp('cruise_altitude', 5.0)
        dp('dwell_s', 3.0)
        # drone values of the shared parameters (used instead when platform:=drone): from 5 m the
        # camera footprint is ~8.7 x 11.6 m, three survey points + the take-off point give every
        # target two viewpoints (the mapper's min_views)
        dp('drone_survey', [2.5, 0.5, 5.5, 0.5, 4.0, 3.5])   # at 5 m every arena point is seen twice
        dp('drone_plan_speed', 1.0)
        dp('drone_per_goal_s', 6.0)                            # measured: ~8 s for a 2 m leg
        dp('drone_collect_m', 0.6)
        # adaptive exploration (see the module docstring); rover only
        dp('adaptive', False)
        dp('search_area', [0.6, 7.4, -2.4, 5.4])   # xmin, xmax, ymin, ymax of the area to search
        dp('view_sep_m', 3.0)                      # a new survey point is at least this far from earlier ones
        dp('max_views', 5)
        dp('view_clearance_m', 0.55)
        dp('check_standoff_m', 1.4)                # look at a sighting from this distance
        dp('check_dwell_s', 1.5)                   # per camera direction (3 directions per check)
        dp('check_min_hits', 3)
        dp('max_checks', 4)
        dp('collect_reserve', 0.30)                # share of the budget kept for collecting
        self.state, self.targets, self.mstat, self.yaw_cmd = None, [], None, None
        self.cands, self.grid = [], None
        self.create_subscription(RobotState, '/uarc/robot_state', lambda m: setattr(self, 'state', m), 10)
        self.create_subscription(String, '/uarc/targets/candidates', self._on_cands, 10)
        self.create_subscription(OccupancyGrid, '/uarc/map', self._on_grid, LATCHED)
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

    def _on_cands(self, m):
        try:
            self.cands = json.loads(m.data)
        except ValueError:
            pass

    def _on_grid(self, m):
        self.grid = (np.asarray(m.data, np.int16).reshape(m.info.height, m.info.width),
                     m.info.resolution, m.info.origin.position.x, m.info.origin.position.y)

    def _heartbeat(self):
        if self.yaw_cmd is not None:           # turning on the spot (spin / look at), MANUAL mode
            v = VelocityCommand()
            v.header.stamp = self.get_clock().now().to_msg()
            v.yaw_rate = float(self.yaw_cmd)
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
    def drone(self):
        return self.get_parameter('platform').value == 'drone'

    def goto(self, x, y, timeout=None, land=False):
        """Move to (x, y) with the normal mission manager; True if reached."""
        if timeout is None:
            timeout = (math.dist(self.pos(), (x, y)) / 0.5 + 40.0) if self.drone() else \
                math.dist(self.pos(), (x, y)) / 0.12 + 15.0
        if not land:
            timeout = min(timeout, max(0.0, self.left()))
        # wait for THIS mission's status: know the previous one first (latched DONE must not count;
        # t_start is on the mission manager's clock, which is sim time on the rover)
        self._spin(2.0, until=lambda: self.mstat is not None)
        prev = (self.mstat or {}).get('t_start')
        self._mode(ControlMode.MODE_AUTONOMOUS)
        r = self._call(self.mission_cli, SetMission.Request(
            waypoints=[Point(x=float(x), y=float(y))], target_label='',
            cruise_altitude=float(self.get_parameter('cruise_altitude').value),
            hold_at_end=self.drone() and not land))
        if not r or not r.accepted:
            return False
        done = self._spin(timeout, until=lambda: self.mstat and self.mstat.get('t_start') not in (None, prev)
                          and self.mstat.get('state') in ('DONE', 'ABORTED'))
        if not done:
            # HOLD first: the mode manager then drops the abort's LAND/STOP goal, so a drone keeps
            # hovering; the abort only resets the mission state for the next leg
            self._mode(ControlMode.MODE_HOLD)
            self._call(self.abort_cli, Trigger.Request())
            return False
        return bool(self.mstat.get('success'))

    def rig360(self):
        """True when the survey look should be the short step of the 360-degree rig."""
        look = self.get_parameter('look').value
        if look == 'auto':                   # the rig's side cameras are being published
            return self.count_publishers('/cam360/left/image_raw') > 0
        return look == 'step'

    def spin360(self):
        if self.drone():                 # downward camera: hover still (mapper uses still frames)
            self._mode(ControlMode.MODE_HOLD)
            self._spin(min(self.get_parameter('dwell_s').value, max(0.0, self.left())))
            return
        if self.rig360():
            # four cameras already see all round, so no full turn: stand, turn 45 deg (a target on
            # the seam between two cameras is cut in both images), stand again
            dwell, rate = self.get_parameter('rig_dwell_s').value, self.get_parameter('spin_rate').value
            self._mode(ControlMode.MODE_HOLD)
            self._spin(min(dwell, max(0.0, self.left())))
            self._mode(ControlMode.MODE_MANUAL)
            y0, t = self.state.yaw, time.time()
            while time.time() - t < 4.0 and self.left() > 0 and rclpy.ok():
                err = wrap_angle(y0 + math.pi / 4 - self.state.yaw)
                if abs(err) < 0.08:
                    break
                self.yaw_cmd = math.copysign(min(rate, max(0.25, 1.5 * abs(err))), err)
                rclpy.spin_once(self, timeout_sec=0.05)
            self.yaw_cmd = 0.0                   # keep the manual link alive while standing still
            self._spin(min(dwell, max(0.0, self.left())))
            self.yaw_cmd = None
            self._mode(ControlMode.MODE_HOLD)
            self._spin(0.5)
            return
        self._mode(ControlMode.MODE_HOLD)
        self._spin(0.5)
        self._mode(ControlMode.MODE_MANUAL)
        self.yaw_cmd = self.get_parameter('spin_rate').value
        self._spin(min(2 * math.pi / self.get_parameter('spin_rate').value + 1.0, max(0.0, self.left())))
        self.yaw_cmd = None
        self._mode(ControlMode.MODE_HOLD)
        self._spin(0.5)

    def look_at(self, x, y):
        """Point the camera at (x, y), then a little left and right of it, pausing each time."""
        rate, dwell = self.get_parameter('spin_rate').value, self.get_parameter('check_dwell_s').value
        self._mode(ControlMode.MODE_HOLD)
        self._spin(0.3)
        self._mode(ControlMode.MODE_MANUAL)
        for off in (0.0, 0.6, -0.6):
            t = time.time()
            while time.time() - t < 8.0 and self.left() > 0 and rclpy.ok():
                px, py = self.pos()
                err = wrap_angle(math.atan2(y - py, x - px) + off - self.state.yaw)
                if abs(err) < 0.08:
                    break
                self.yaw_cmd = math.copysign(min(rate, max(0.25, 1.5 * abs(err))), err)
                rclpy.spin_once(self, timeout_sec=0.05)
            self.yaw_cmd = 0.0                   # keep the manual link alive while standing still
            self._spin(min(dwell, max(0.0, self.left())))
        self.yaw_cmd = None
        self._mode(ControlMode.MODE_HOLD)
        self._spin(0.7)                          # let the target mapper publish what it saw

    # ------------------------------------------------------------------ mission
    def run(self):
        self._spin(30.0, until=lambda: self.state is not None)
        if self.state is None:
            raise RuntimeError('no /uarc/robot_state')
        self.reset_pub.publish(String(data='reset'))
        self._spin(1.0)
        self.t0 = time.time()
        drone_keys = ('survey', 'plan_speed', 'per_goal_s', 'collect_m')
        gp = lambda k: self.get_parameter(('drone_' + k) if self.drone() and k in drone_keys else k).value  # noqa: E731
        self.log['platform'] = gp('platform')
        # 1 explore -------------------------------------------------------------
        self.status('explore')
        home = self.pos()
        if self.drone():                 # take off and climb to the survey altitude over the start
            ok = self.goto(*home, timeout=60.0)
            self.log['events'].append(dict(t=round(self.elapsed(), 1), ev='takeoff', reached=ok))
        self.spin360()
        adaptive = bool(gp('adaptive')) and not self.drone()
        self.log.update(adaptive=adaptive, views=[[round(home[0], 2), round(home[1], 2)]])
        if adaptive:
            self._spin(1.5)                                  # first lidar map of the surroundings
        if adaptive and self.grid is not None:
            # survey points from the robot's own map: free, clear of obstacles, not yet covered
            while self.left() >= 0.45 * gp('budget_s') and len(self.log['views']) <= gp('max_views'):
                p = next_view(*self.grid, self.pos(), self.log['views'], gp('search_area'),
                              gp('view_sep_m'), gp('view_clearance_m'))
                if p is None:
                    break
                before = self.pos()
                ok = self.goto(*p)
                self.log['events'].append(dict(t=round(self.elapsed(), 1), ev='survey', x=p[0], y=p[1], reached=ok))
                self.log['views'].append(list(p))            # never choose this place again
                self.status('explore')
                if ok or math.dist(before, self.pos()) > 1.0:
                    self.spin360()
        else:
            flat = list(gp('survey'))
            for x, y in zip(flat[0::2], flat[1::2]):
                if self.left() < 0.45 * gp('budget_s'):          # keep time for collecting
                    break
                ok = self.goto(x, y)
                self.log['events'].append(dict(t=round(self.elapsed(), 1), ev='survey', x=x, y=y, reached=ok))
                self.log['views'].append([x, y])
                self.status('explore')
                if ok:
                    self.spin360()
        # 1b investigate (adaptive): a closer look at sightings that are not confirmed yet ------
        checked = []
        while adaptive and self.left() > gp('collect_reserve') * gp('budget_s') and len(checked) < gp('max_checks'):
            c = pick_candidate(self.cands, self.targets, checked, gp('check_min_hits'))
            if c is None:
                break
            self.status('investigate', checking=dict(id=c['id'], x=c['x'], y=c['y']))
            sx, sy = standoff(self.pos(), (c['x'], c['y']), gp('check_standoff_m'))
            if math.dist(self.pos(), (sx, sy)) > 0.5:
                self.goto(sx, sy)
            self.look_at(c['x'], c['y'])
            checked.append((c['x'], c['y']))
            hit = any(math.dist((c['x'], c['y']), (t['x'], t['y'])) <= 0.9 for t in self.targets)
            self.log['events'].append(dict(t=round(self.elapsed(), 1), ev='check', id=c['id'], x=c['x'], y=c['y'],
                                           confirmed=hit))
        # 2 plan + 3 collect (adaptive: again for targets confirmed while collecting) -----------
        planner = plan_nearest if gp('planner') == 'nearest' else plan_value
        known, collected, tried = {}, [], set()
        self.log.update(found=[], plan=[])
        while True:
            found = [dict(t, value=t['reward'] if t.get('reward') is not None else gp('default_reward'))
                     for t in self.targets if t['id'] not in tried]
            for t in found:
                t['p_real'] = round(min(1.0, t.get('hits', 0) / gp('p_hits')) * min(1.0, t.get('views', 1) / gp('p_views')), 3)
                t['reward_nominal'] = t['value']
                if gp('planner') == 'expected':
                    t['value'] = t['value'] * t['p_real']
                known[t['id']] = t
            tp = time.time()
            order = planner(self.pos(), found, max(0.0, self.left()), gp('plan_speed'), gp('per_goal_s'))
            if 'plan_ms' not in self.log:
                self.log['plan_ms'] = round((time.time() - tp) * 1000, 2)
            self.log.update(found=list(known.values()), plan=self.log['plan'] + [found[i]['id'] for i in order])
            self.status('collect', collected=collected)
            for i in order:
                t = found[i]
                if self.left() <= 0:
                    break
                tried.add(t['id'])
                px, py = self.pos()
                d = math.dist((px, py), (t['x'], t['y']))
                back = 0.0 if self.drone() else HALF.get(t['label'], 0.2) + gp('approach_m')
                ax, ay = (t['x'] - (t['x'] - px) / d * back, t['y'] - (t['y'] - py) / d * back) if d > back else (px, py)
                ok = self.goto(ax, ay)
                near = math.dist(self.pos(), (t['x'], t['y'])) <= gp('collect_m')
                if near:
                    collected.append(t['id'])
                self.log['events'].append(dict(t=round(self.elapsed(), 1), ev='visit', id=t['id'], label=t['label'],
                                               reached=ok, collected=near))
                self.status('collect', collected=collected)
            if not adaptive or not order or self.left() <= 0 or all(t['id'] in tried for t in self.targets):
                break
        found = list(known.values())
        self._mode(ControlMode.MODE_HOLD)
        reward = sum(t['reward_nominal'] for t in found if t['id'] in collected)
        res = self.status('done', collected=collected, reward_collected=reward, time_s=round(self.elapsed(), 1))
        d = os.path.join(os.environ.get('UARC_RESULTS', os.path.expanduser('~/uarc_ws/results')), 'value_mission')
        os.makedirs(d, exist_ok=True)
        with open(os.path.join(d, f'{gp("tag")}.json'), 'w') as f:
            json.dump(res, f, indent=1)
        self.get_logger().info(f'done: planner={gp("planner")} found={len(found)} collected={collected} '
                               f'reward={reward} time={res["time_s"]}s')
        if self.drone():                 # not part of the scored mission: go home and land
            self.goto(*home, timeout=90.0, land=True)
            self._mode(ControlMode.MODE_HOLD)


def main():
    rclpy.init()
    n = ValueMission()
    try:
        n.run()
    except KeyboardInterrupt:
        pass
    finally:
        n.yaw_cmd = None
        try:
            n._mode(ControlMode.MODE_HOLD)
        except Exception:
            pass
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
