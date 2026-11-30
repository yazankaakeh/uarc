#!/usr/bin/env python3
"""Software reuse metric (proposal §4): share of STUDENT-AUTHORED application code
common to rover and drone. Excludes third-party code (PX4, px4_msgs, Gazebo),
tests, launch/config/model files and the measurement tools.

Two scopes are reported so the effect of the extension is transparent:
  proposal_scope      : what the proposal describes (perception + mission + HAL + navigation +
                        interfaces + adapters). EXCLUDES the control-mode extension.
  with_control_layer  : proposal scope + supervisory control layer (mode manager, teleop,
                        ControlMode/SetControlMode) — an extension beyond the proposal.
Output: results/reuse/reuse.csv (appends one row per scope/platform per run)
"""
import csv
import os
import re
import time

WS = os.environ.get('UARC_SRC', os.path.expanduser('~/uarc_ws/src'))
SHARED = ['uarc_interfaces', 'uarc_core', 'uarc_hardware', 'uarc_navigation', 'uarc_perception']
ROVER = ['uarc_rover']
DRONE = ['uarc_drone']
EXT = ('.py', '.msg', '.srv', '.cpp', '.hpp', '.h')
# files that belong to the control-mode extension (not in the proposal); code regions inside
# other files are marked with '# >>> control-layer' ... '# <<< control-layer'
CONTROL_LAYER = {'mode_manager.py', 'mode_logic.py', 'keyboard_teleop.py', 'joy_teleop.py',
                 'ControlMode.msg', 'SetControlMode.srv'}
# files that live in a shared package but only ONE platform actually runs: counted as that
# platform's specific code (honest metric). lidar_mapper needs the rover's 2D lidar.
# (target_mapper and value_mission run on both since the drone's downward-camera mode.)
PLATFORM_ONLY = {'lidar_mapper.py': 'rover'}


def sloc(path, include_control_layer=True):
    n, in_doc, in_ext = 0, False, False
    for line in open(path, encoding='utf-8', errors='ignore'):
        s = line.strip()
        if s.startswith('# >>> control-layer'):
            in_ext = True
            continue
        if s.startswith('# <<< control-layer'):
            in_ext = False
            continue
        if in_ext and not include_control_layer:
            continue
        if path.endswith('.py') and (s.startswith('"""') or s.startswith("'''")):
            if not (len(s) > 3 and s.endswith(s[:3])):
                in_doc = not in_doc
            continue
        if in_doc or not s or s.startswith('#') or s.startswith('//'):
            continue
        n += 1
    return n


def count(pkgs, include_control_layer, only=None):
    """SLOC of pkgs; only=None skips PLATFORM_ONLY files, only='rover' counts just those files."""
    total = 0
    for p in pkgs:
        for root, _, files in os.walk(os.path.join(WS, p)):
            if re.search(r'/(test|launch|resource)(/|$)', root):
                continue
            for f in files:
                if not f.endswith(EXT) or f == 'setup.py':
                    continue
                if not include_control_layer and f in CONTROL_LAYER:
                    continue
                if (only is None and f in PLATFORM_ONLY) or (only is not None and PLATFORM_ONLY.get(f) != only):
                    continue
                total += sloc(os.path.join(root, f), include_control_layer)
    return total


out = os.path.expanduser('~/uarc_ws/results/reuse')
os.makedirs(out, exist_ok=True)
path = os.path.join(out, 'reuse.csv')
header = ['time', 'scope', 'platform', 'shared_sloc', 'specific_sloc', 'reuse_ratio']
if os.path.exists(path):                       # migrate an older file without the scope column
    with open(path) as f:
        first = f.readline().strip().split(',')
    if 'scope' not in first:
        os.rename(path, path.replace('.csv', '_legacy.csv'))
new = not os.path.exists(path)
now = time.strftime('%Y-%m-%dT%H:%M:%S')
with open(path, 'a', newline='') as f:
    w = csv.writer(f)
    if new:
        w.writerow(header)
    for scope, inc in (('proposal_scope', False), ('with_control_layer', True)):
        s = count(SHARED, inc)
        r = count(ROVER, inc) + count(SHARED, inc, only='rover')
        d = count(DRONE, inc) + count(SHARED, inc, only='drone')
        for plat, spec in (('rover', r), ('drone', d), ('overall', r + d)):
            ratio = s / (s + spec)
            w.writerow([now, scope, plat, s, spec, f'{ratio:.3f}'])
            print(f'{scope:19s} {plat:8s} shared={s:5d} specific={spec:5d} reuse={ratio:.1%}')
