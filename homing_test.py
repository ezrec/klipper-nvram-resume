#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
#
# X/Y homing consistency test for klipper-nvram-resume.
#
# A resume re-homes X and Y wherever the print stopped, so it only lines up
# with the print if homing gives the same coordinates from anywhere on the
# bed. This homes X at three Y positions and Y at three X positions (three
# times each, or --points positions) and reports where each endstop triggered, from the stepper
# motor counts, to one microstep.
#
# Run it on the printer host while idle, with all axes homed and nothing on
# the bed taller than --z (default 40 mm):
#
#   python3 homing_test.py [--url http://localhost:7125] [--z 40]
#
# Cartesian and CoreXY only. It moves the toolhead; stay clear.
#
# vim: set shiftwidth=4 expandtab:
import argparse
import json
import re
import sys
import urllib.parse
import urllib.request

ap = argparse.ArgumentParser(description='X/Y homing consistency test')
ap.add_argument('--url', default='http://localhost:7125', help='Moonraker')
ap.add_argument('--z', type=float, default=40., help='safe height, mm')
ap.add_argument('--repeats', type=int, default=3)
ap.add_argument('--points', type=int, default=3,
                help='positions along the other axis (at least 2)')
args = ap.parse_args()


def get(path):
    with urllib.request.urlopen(args.url + path, timeout=30) as r:
        return json.load(r)['result']


def gcode(script):
    req = urllib.request.Request(
        args.url + '/printer/gcode/script?script=' + urllib.parse.quote(script),
        method='POST')
    urllib.request.urlopen(req, timeout=300).read()


st = get('/printer/objects/query?configfile=settings&toolhead&print_stats')
st = st['status']
cfg = st['configfile']['settings']
kin = cfg['printer']['kinematics']
if kin not in ('cartesian', 'corexy'):
    sys.exit('homing_test: %s kinematics not supported' % kin)
if st['print_stats']['state'] in ('printing', 'paused'):
    sys.exit('homing_test: a print is running')
if st['toolhead']['homed_axes'] != 'xyz':
    sys.exit('homing_test: home all axes first (G28)')
step = {}
for s in ('stepper_x', 'stepper_y'):
    c = cfg[s]
    step[s] = c['rotation_distance'] / (
        c.get('full_steps_per_rotation', 200) * c['microsteps'])
lo, hi = st['toolhead']['axis_minimum'], st['toolhead']['axis_maximum']
at = lambda i, f: lo[i] + (hi[i] - lo[i]) * f


def trigger(axis):
    """Where the endstop just triggered, in mm along the axis, from the
    stepper counts (same reference for every call in this MCU session)."""
    gcode('GET_POSITION')
    for m in reversed(get('/server/gcode_store?count=20')['gcode_store']):
        mm = re.search(r'mcu: (.*)', m['message'])
        if mm:
            cnt = dict((k, int(v)) for k, v in
                       re.findall(r'(\w+):(-?\d+)', mm.group(1)))
            a = cnt['stepper_x'] * step['stepper_x']
            b = cnt['stepper_y'] * step['stepper_y']
            if kin == 'cartesian':
                return a if axis == 'X' else b
            return (a + b) / 2 if axis == 'X' else (a - b) / 2
    sys.exit('homing_test: no GET_POSITION reply')


gcode('G90\nG1 Z%.1f F600' % args.z)
worst = 0.
for axis, other, i, j in (('X', 'Y', 0, 1), ('Y', 'X', 1, 0)):
    first, allv = None, []
    for k in range(args.points):
        f = .9 - .8 * k / (args.points - 1)
        vals = []
        for n in range(args.repeats):
            pos = {i: at(i, .25), j: at(j, f)}
            gcode('G1 X%.1f Y%.1f F6000' % (pos[0], pos[1]))
            gcode('G28 ' + axis)
            vals.append(trigger(axis))
        first = vals[0] if first is None else first
        allv += vals
        print('%s homed at %s=%5.1f: %s  (spread %.3f mm)' % (
            axis, other, at(j, f),
            ' '.join('%+.3f' % (v - first) for v in vals),
            max(vals) - min(vals)))
    spread = max(allv) - min(allv)
    worst = max(worst, spread)
    print('%s: %.3f mm overall\n' % (axis, spread))
if worst > .2:
    print('Homing depends on where the other axis is (up to %.2f mm). A'
          ' resume will be offset by up to that much. On a CoreXY, check that'
          ' both belts have the same tension and run parallel to the rails.'
          % worst)
else:
    print('OK: homing gives the same coordinates from anywhere.')
