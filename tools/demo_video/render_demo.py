#!/usr/bin/env python3
# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Render a video of a recorded OpenArm demo run (see record_demo.py).

Left: OpenArm (forward kinematics from the real URDF). Grey ghost = pose requested by the
upstream JointTrajectoryController (reference interfaces); solid = pose actually written
to the hardware command interfaces after the SafetyController, colored by the decision.
Right: requested vs hardware command for joint4 (limit) and joint1 (rate limit / hold),
and the safety decision timeline. Usage: render_demo.py <record dir> <out.mp4>
"""

import json
import math
import pathlib
import sys
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import animation  # noqa: E402
import numpy as np  # noqa: E402

D = pathlib.Path(sys.argv[1])
OUT = sys.argv[2]
FPS = 20
ARM = [f'openarm_right_joint{i}' for i in range(1, 8)]
COLORS = {'ALLOW': '#2e9d47', 'MODIFY': '#2f6fd6', 'REJECT': '#e8912d', 'SAFE_STOP': '#d63a2f'}
PHASE_TEXT = {
    'normal': 'Agent command: normal motion',
    'limit': 'Agent command: joint4 -> -0.5 rad (limit is 0.0)',
    'invalid': 'Agent command: unknown field + NaN',
    'home': 'Agent command: home',
    'silence': 'Agent stops sending (crash / link loss)',
    'done': 'SAFE STOP latched (watchdog), robot holds',
}


# ------------------------------------------------------------------ kinematics
def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = map(lambda f: f, (math.cos(r), math.sin(r), math.cos(p),
                                                math.sin(p), math.cos(y), math.sin(y)))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_angle(a, t):
    a = np.asarray(a, float) / np.linalg.norm(a)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(t) * k + (1 - math.cos(t)) * k @ k


root = ET.parse(D / 'openarm.urdf').getroot()
JOINTS = []
for j in root.findall('joint'):
    o = j.find('origin')
    xyz = [float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()]
    r = [float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()]
    ax = j.find('axis')
    m = j.find('mimic')
    JOINTS.append({'name': j.get('name'), 'type': j.get('type'),
                   'parent': j.find('parent').get('link'), 'child': j.find('child').get('link'),
                   'xyz': np.array(xyz), 'R': rpy(*r),
                   'axis': [float(v) for v in ax.get('xyz').split()] if ax is not None else None,
                   'mimic': (m.get('joint'), float(m.get('multiplier', 1))) if m is not None else None})


def fk(q):
    frames = {'world': (np.eye(3), np.zeros(3))}
    segs = []
    pending = list(JOINTS)
    while pending:
        rest = []
        for j in pending:
            if j['parent'] not in frames:
                rest.append(j)
                continue
            R, p = frames[j['parent']]
            pc = p + R @ j['xyz']
            Rc = R @ j['R']
            if j['type'] in ('revolute', 'continuous') and j['axis'] is not None:
                ang = q.get(j['name'], 0.0)
                if j['mimic']:
                    ang = q.get(j['mimic'][0], 0.0) * j['mimic'][1]
                Rc = Rc @ axis_angle(j['axis'], ang)
            frames[j['child']] = (Rc, pc)
            if 'camera' not in j['name']:
                segs.append((p, pc))
        if len(rest) == len(pending):
            break
        pending = rest
    # extend the end effector a little so the hand is visible
    R, p = frames['openarm_right_ee_base_link']
    segs.append((p, p + R @ np.array([0, 0, -0.07])))
    return segs


# ------------------------------------------------------------------ data
rows = [json.loads(ln) for ln in (D / 'recording.jsonl').read_text().splitlines() if ln.strip()]
hw = [(r['t'], r['hw'], r.get('ref', {})) for r in rows if 'hw' in r]
saf = [(r['t'], r['safety']) for r in rows if 'safety' in r]
events = [json.loads(ln) for ln in (D / 'agent.jsonl').read_text().splitlines() if ln.strip()]

# Align agent (monotonic, relative) with wall time: the normal phase starts right before
# joint1's hardware command starts to move.
t_move = next(t for t, h, _ in hw if abs(h['openarm_right_joint1/position']) > 2e-3)
t_normal = next(e['t'] for e in events if e['phase'] == 'normal' and e['event'] == 'phase_start')
offset = t_move - t_normal - 0.08
phases = [(e['t'] + offset, e['phase']) for e in events if e['event'] == 'phase_start']
t_done = next(e['t'] for e in events if e['event'] == 'scenario_complete') + offset
T0, T1 = t_move - 1.5, t_done + 3.0

ht = np.array([t for t, _, _ in hw])
def series(key, src):  # noqa: E302
    return np.array([(h if src == 'hw' else r).get(key, np.nan) for _, h, r in hw])
J4_HW, J4_REF = series('openarm_right_joint4/position', 'hw'), series('openarm_right_joint4/position', 'ref')
J1_HW, J1_REF = series('openarm_right_joint1/position', 'hw'), series('openarm_right_joint1/position', 'ref')
st = np.array([t for t, _ in saf])


def at(t):
    i = min(max(int(np.searchsorted(ht, t)), 0), len(hw) - 1)
    return hw[i]


def safety_at(t):
    i = min(max(int(np.searchsorted(st, t)) - 1, 0), len(saf) - 1)
    return saf[i][1]


def phase_at(t):
    p = None
    for tp, name in phases:
        if tp <= t:
            p = name
    return p


# ------------------------------------------------------------------ figure
plt.rcParams.update({'font.size': 10})
fig = plt.figure(figsize=(12.8, 7.2), dpi=100)
fig.patch.set_facecolor('white')
ax3 = fig.add_axes([0.0, 0.06, 0.46, 0.80], projection='3d')
a4 = fig.add_axes([0.53, 0.62, 0.44, 0.25])
a1 = fig.add_axes([0.53, 0.30, 0.44, 0.25])
ad = fig.add_axes([0.53, 0.10, 0.44, 0.10])
title = fig.text(0.02, 0.95, '', fontsize=15, weight='bold')
sub = fig.text(0.02, 0.91, '', fontsize=11, color='#444')
legend = fig.text(0.02, 0.03, 'grey ghost = pose requested by JointTrajectoryController   '
                  'solid = command written to hardware after SafetyController', fontsize=9,
                  color='#555')

for ax, ref, h, name, lim in ((a4, J4_REF, J4_HW, 'joint4', 0.0), (a1, J1_REF, J1_HW, 'joint1', None)):
    ax.plot(ht - T0, ref, '-', color='#aaa', lw=0.8, label='requested (JTC reference)')
    ax.plot(ht - T0, h, color='#2f6fd6', lw=2, label='hardware command')
    if lim is not None:
        ax.axhspan(-1.0, lim, color='#d63a2f', alpha=0.08)
        ax.axhline(lim, color='#d63a2f', lw=1)
        ax.text(0.2, lim - 0.12, 'joint4 lower limit 0.0 rad', color='#d63a2f', fontsize=9)
        ax.set_ylim(-0.6, 0.6)
    else:
        ax.set_ylim(-0.1, 0.45)
    ax.set_xlim(0, T1 - T0)
    ax.set_ylabel(f'{name} [rad]')
    ax.grid(alpha=0.3)
a4.legend(loc='upper right', fontsize=8)
a4.set_title('Requested vs. hardware command (controller_manager introspection)', fontsize=10)
for i in range(len(saf) - 1):
    t0, s0 = saf[i]
    t1 = saf[i + 1][0]
    d = 'SAFE_STOP' if s0.get('safe_stop_latched') == 'true' else s0.get('decision', 'ALLOW')
    ad.axvspan(t0 - T0, t1 - T0, color=COLORS.get(d, '#888'), lw=0)
ad.set_xlim(0, T1 - T0)
ad.set_yticks([])
ad.set_xlabel('time [s]')
ad.set_title('SafetyController decision:  ALLOW (green)  MODIFY (blue)  REJECT (orange)  '
             'SAFE_STOP (red)', fontsize=9)
cursors = [a.axvline(0, color='k', lw=1) for a in (a4, a1, ad)]


def draw_arm(q, color, lw, alpha, z):
    for p, c in fk(q):
        ax3.plot([p[0], c[0]], [p[1], c[1]], [p[2], c[2]], color=color, lw=lw, alpha=alpha,
                 solid_capstyle='round', zorder=z)


def frame(k):
    t = T0 + k / FPS
    _, h, ref = at(t)
    s = safety_at(t)
    d = 'SAFE_STOP' if s.get('safe_stop_latched') == 'true' else s.get('decision', 'ALLOW')
    ax3.cla()
    q_ref = {j: ref.get(f'{j}/position', 0.0) for j in ARM}
    q_hw = {j: h.get(f'{j}/position', 0.0) for j in ARM}
    draw_arm(q_ref, '#9a9a9a', 7, 0.35, 1)
    draw_arm(q_hw, COLORS.get(d, '#333'), 9, 1.0, 2)
    for p, _ in fk(q_hw):
        ax3.scatter(*p, color='#222', s=14, zorder=3)
    ax3.set_xlim(-0.35, 0.35)
    ax3.set_ylim(-0.5, 0.2)
    ax3.set_zlim(-0.6, 0.1)
    ax3.view_init(elev=12, azim=-35)
    ax3.set_box_aspect((0.7, 0.7, 0.7))
    ax3.set_axis_off()
    ax3.text2D(0.05, 0.92, f'SafetyController: {d}', transform=ax3.transAxes, fontsize=14,
               color=COLORS.get(d, '#333'), weight='bold')
    ev = s.get('last_event', '')
    ax3.text2D(0.05, 0.86, f'last event: {ev}', transform=ax3.transAxes, fontsize=10, color='#444')
    ph = phase_at(t)
    title.set_text('OpenShell Robot Runtime - OpenArm v2.0 (mock hardware) via Dora')
    sub.set_text(f't = {t - T0:5.1f} s    {PHASE_TEXT.get(ph, "Waiting for agent")}')
    for c in cursors:
        c.set_xdata([t - T0, t - T0])
    return []


n = int((T1 - T0) * FPS)
anim = animation.FuncAnimation(fig, frame, frames=n, blit=False)
anim.save(OUT, writer=animation.FFMpegWriter(fps=FPS, bitrate=2500,
                                             extra_args=['-pix_fmt', 'yuv420p']))
print(OUT, n, 'frames')
