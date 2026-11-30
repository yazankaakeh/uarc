"""UARC scenario engine (SIMULATION): add / remove obstacles and targets while Gazebo runs.

Targets are red objects of three shapes with different values (rewards); obstacles are grey boxes.
  cube      0.4 m edge            reward 10   (the original red_target is a cube)
  cylinder  r 0.2 m, h 0.5 m      reward 20
  sphere    r 0.25 m              reward 50
The current scenario (world objects from the SDF + everything added, minus removals) is kept in
~/uarc_ws/log/scenario.json, so the GUI map, the ground-truth tools and the benchmarks all read
the same list. run_rover_sim.sh resets it when a new simulation starts.

  python3 -m uarc_simulation.scenario list | reset | clear
  python3 -m uarc_simulation.scenario add sphere 4.0 2.5
  python3 -m uarc_simulation.scenario remove tgt_sphere_3
  python3 -m uarc_simulation.scenario random --seed 7 --obstacles 5 --targets 3
"""
import argparse
import json
import math
import os
import random
import subprocess
import xml.etree.ElementTree as ET

WS = os.path.expanduser('~/uarc_ws')
STATE = os.path.join(WS, 'log', 'scenario.json')
WORLD_SDF = os.path.join(WS, 'src', 'uarc_simulation', 'worlds', 'uarc_rover_world.sdf')
# Gazebo world the objects live in: the rover world, or PX4's 'default' world for the drone
# (run_drone_sim.sh sets UARC_GZ_WORLD=default and copies the rover arena into it, so both
# robots work in the same arena)
WORLD = os.environ.get('UARC_GZ_WORLD', 'uarc_rover_world')
TARGETS = {   # kind: (reward, half extent in x/y, centre height)
    'cube': (10, 0.20, 0.20),
    'cylinder': (20, 0.20, 0.25),
    'sphere': (50, 0.25, 0.25),
}
RED = '<ambient>0.9 0.05 0.05 1</ambient><diffuse>0.9 0.05 0.05 1</diffuse>'
GREY = '<ambient>0.35 0.37 0.4 1</ambient><diffuse>0.35 0.37 0.4 1</diffuse>'
AREA = (0.8, 7.4, -2.4, 5.4)          # x0, x1, y0, y1 inside the walls
START_CLEAR = 1.3                      # keep the rover start free


# ------------------------------------------------------------------ state
def defaults():
    out = []
    for m in ET.parse(WORLD_SDF).getroot().iter('model'):
        pose, size = m.find('pose'), m.find('.//collision//box/size')
        if pose is None or size is None:
            continue
        x, y, z = [float(v) for v in pose.text.split()[:3]]
        sx, sy, sz = [float(v) for v in size.text.split()[:3]]
        name = m.get('name')
        if name == 'red_target':
            out.append(dict(name=name, kind='cube', x=x, y=y, z=z, sx=sx, sy=sy, h=sz, reward=TARGETS['cube'][0]))
        else:
            out.append(dict(name=name, kind='wall' if name.startswith('wall') else 'obstacle',
                            x=x, y=y, z=z, sx=sx, sy=sy, h=sz, reward=0))
    return out


def load():
    try:
        with open(STATE) as f:
            return json.load(f)
    except (OSError, ValueError):
        return {'seed': None, 'objects': defaults()}


def save(st):
    os.makedirs(os.path.dirname(STATE), exist_ok=True)
    tmp = STATE + '.tmp'
    with open(tmp, 'w') as f:
        json.dump(st, f, indent=1)
    os.replace(tmp, STATE)


def targets(st=None):
    return [o for o in (st or load())['objects'] if o['kind'] in TARGETS]


def boxes(st=None):
    """Axis-aligned footprints (xmin, ymin, xmax, ymax) of everything that blocks the view."""
    return [(o['x'] - o['sx'] / 2, o['y'] - o['sy'] / 2, o['x'] + o['sx'] / 2, o['y'] + o['sy'] / 2)
            for o in (st or load())['objects'] if o['kind'] in ('obstacle', 'wall')]


# ------------------------------------------------------------------ gazebo
def _gz(service, reqtype, req):
    try:
        r = subprocess.run(['gz', 'service', '-s', f'/world/{WORLD}/{service}', '--reqtype', reqtype,
                            '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', req],
                           capture_output=True, text=True, timeout=15)
    except subprocess.TimeoutExpired:
        return False
    return 'true' in r.stdout


def _exists(name):
    try:
        r = subprocess.run(['gz', 'model', '--list'], capture_output=True, text=True, timeout=15)
    except subprocess.TimeoutExpired:
        return False
    return any(line.strip().lstrip('- ').strip() == name for line in r.stdout.splitlines())


def sdf_for(o):
    k = o['kind']
    if k in ('obstacle', 'wall'):
        geo, mat = f'<box><size>{o["sx"]} {o["sy"]} {o["h"]}</size></box>', GREY
    elif k == 'cube':
        geo, mat = f'<box><size>{o["sx"]} {o["sy"]} {o["h"]}</size></box>', RED
    elif k == 'cylinder':
        geo, mat = f'<cylinder><radius>{o["sx"] / 2}</radius><length>{o["h"]}</length></cylinder>', RED
    else:
        geo, mat = f'<sphere><radius>{o["sx"] / 2}</radius></sphere>', RED
    return (f'<sdf version="1.9"><model name="{o["name"]}"><static>true</static>'
            f'<pose>{o["x"]:.3f} {o["y"]:.3f} {o["z"]:.3f} 0 0 0</pose><link name="l">'
            f'<visual name="v"><geometry>{geo}</geometry><material>{mat}</material></visual>'
            f'<collision name="c"><geometry>{geo}</geometry></collision></link></model></sdf>')


def make(kind, x, y, name=None, sx=None, sy=None):
    st = load()
    n = sum(o['name'].startswith('obs_' if kind == 'obstacle' else 'tgt_') for o in st['objects'])
    if kind == 'obstacle':
        sx, sy = sx or 0.6, sy or 0.6
        return dict(name=name or f'obs_{n + 1}', kind=kind, x=x, y=y, z=0.25, sx=sx, sy=sy, h=0.5, reward=0)
    reward, half, z = TARGETS[kind]
    h = 0.5 if kind == 'cylinder' else 2 * half
    return dict(name=name or f'tgt_{kind}_{n + 1}', kind=kind, x=x, y=y, z=z, sx=2 * half, sy=2 * half,
                h=h, reward=reward)


def add(kind, x, y, **kw):
    if kind not in TARGETS and kind != 'obstacle':
        raise ValueError(f'unknown kind {kind}')
    o = make(kind, x, y, **kw)
    st = load()
    while any(p['name'] == o['name'] for p in st['objects']):
        o['name'] += 'b'
    # a busy simulator (PX4 + camera rendering) sometimes misses the service timeout: retry, and
    # count a create whose reply was lost but whose model now exists as done
    if not any(_gz('create', 'gz.msgs.EntityFactory', "sdf: '" + sdf_for(o) + "'") or _exists(o['name'])
               for _ in range(3)):
        raise RuntimeError('gazebo did not accept the object (is the simulation running?)')
    st['objects'].append(o)
    save(st)
    return o


def remove(name):
    st = load()
    o = next((p for p in st['objects'] if p['name'] == name), None)
    if o is None or o['kind'] == 'wall':
        return False
    for _ in range(3):
        if _gz('remove', 'gz.msgs.Entity', f'name: "{name}" type: MODEL') or not _exists(name):
            break
    st['objects'] = [p for p in st['objects'] if p['name'] != name]
    save(st)
    return True


def remove_near(x, y, radius=0.6):
    cand = [o for o in load()['objects'] if o['kind'] != 'wall']
    if not cand:
        return None
    o = min(cand, key=lambda o: math.hypot(o['x'] - x, o['y'] - y))
    if math.hypot(o['x'] - x, o['y'] - y) > radius + max(o['sx'], o['sy']) / 2:
        return None
    remove(o['name'])
    return o['name']


def clear():
    for o in [o for o in load()['objects'] if o['kind'] != 'wall']:
        remove(o['name'])


def reset():
    save({'seed': None, 'objects': defaults()})


def spawn_defaults():
    """Create the rover arena (walls, obstacles, red target) in the current world (drone sim)."""
    reset()
    ok = 0
    for o in load()['objects']:
        ok += _gz('create', 'gz.msgs.EntityFactory', "sdf: '" + sdf_for(o) + "'")
    return ok


def random_scenario(seed, n_obs=5, n_tgt=3, keep_default=False, avoid=()):
    """Seeded random world: obstacles and targets placed with clearance from each other,
    the walls and the rover start. Same seed -> same world."""
    rng = random.Random(seed)
    if not keep_default:
        clear()
    placed = [(o['x'], o['y'], max(o['sx'], o['sy']) / 2) for o in load()['objects'] if o['kind'] != 'wall']
    out = []
    kinds = ['obstacle'] * n_obs + [rng.choice(list(TARGETS)) for _ in range(n_tgt)]
    for kind in kinds:
        for _ in range(400):
            x, y = rng.uniform(AREA[0], AREA[1]), rng.uniform(AREA[2], AREA[3])
            sx, sy = ((round(rng.uniform(0.4, 1.0), 2), round(rng.uniform(0.4, 1.0), 2))
                      if kind == 'obstacle' else (None, None))
            r = max(sx or 0.5, sy or 0.5) / 2
            if math.hypot(x, y) < START_CLEAR + r:
                continue
            if any(math.hypot(x - ax, y - ay) < r + 0.8 for ax, ay in avoid):
                continue
            if all(math.hypot(x - px, y - py) > r + pr + 0.9 for px, py, pr in placed):
                out.append(add(kind, round(x, 2), round(y, 2), sx=sx, sy=sy))
                placed.append((x, y, r))
                break
    st = load()
    st['seed'] = seed
    save(st)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = ap.add_subparsers(dest='cmd', required=True)
    sp.add_parser('list')
    sp.add_parser('reset')
    sp.add_parser('clear')
    sp.add_parser('spawn-defaults')
    a = sp.add_parser('add')
    a.add_argument('kind', choices=['obstacle'] + list(TARGETS))
    a.add_argument('x', type=float)
    a.add_argument('y', type=float)
    r = sp.add_parser('remove')
    r.add_argument('name')
    rn = sp.add_parser('random')
    rn.add_argument('--seed', type=int, default=0)
    rn.add_argument('--obstacles', type=int, default=5)
    rn.add_argument('--targets', type=int, default=3)
    rn.add_argument('--keep-default', action='store_true')
    a = ap.parse_args()
    if a.cmd == 'list':
        for o in load()['objects']:
            print(f"{o['name']:<16} {o['kind']:<9} ({o['x']:.2f}, {o['y']:.2f})  reward {o['reward']}")
    elif a.cmd == 'reset':
        reset()
    elif a.cmd == 'clear':
        clear()
    elif a.cmd == 'spawn-defaults':
        print(f'{spawn_defaults()} objects created in world {WORLD}')
    elif a.cmd == 'add':
        print(add(a.kind, a.x, a.y))
    elif a.cmd == 'remove':
        print(remove(a.name))
    else:
        for o in random_scenario(a.seed, a.obstacles, a.targets, a.keep_default):
            print(o['name'], o['kind'], o['x'], o['y'])


if __name__ == '__main__':
    main()
