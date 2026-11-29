# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Validation of commands before they are published to ROS 2 (trusted command adapter).

For trajectory_msgs/JointTrajectory the checks mirror what JointTrajectoryController
would reject (so that the ack tells the application whether the controller will take
the command), plus finiteness (defence in depth; the SafetyController checks it again).
"""

import math
import time


def _finite(xs):
    return all(isinstance(x, (int, float)) and math.isfinite(x) for x in xs)


def validate_joint_trajectory(msg, joints=(), now=None):
    """Return '' if valid, otherwise a short reason."""
    names = msg.get('joint_names') or []
    if not names:
        return 'joint_names is empty'
    if len(set(names)) != len(names):
        return 'duplicate joint names'
    if joints:
        unknown = [n for n in names if n not in joints]
        if unknown:
            return f'unknown joint(s) {unknown[:3]}'
        missing = [j for j in joints if j not in names]
        if missing:
            return f'missing joint(s) {missing[:3]} (partial goals are not accepted)'
    points = msg.get('points') or []
    if not points:
        return 'no trajectory points'
    n = len(names)
    last_t = -1.0
    for i, p in enumerate(points):
        for field in ('positions', 'velocities', 'accelerations', 'effort'):
            v = p.get(field) or []
            if v and len(v) != n:
                return f'point {i}: {field} has {len(v)} values for {n} joints'
            if not _finite(v):
                return f'point {i}: non-finite value in {field}'
        if not (p.get('positions') or p.get('velocities')):
            return f'point {i}: no positions or velocities'
        tfs = p.get('time_from_start') or {}
        t = float(tfs.get('sec') or 0) + float(tfs.get('nanosec') or 0) * 1e-9
        if t <= last_t:
            return f'point {i}: time_from_start not strictly increasing'
        last_t = t
    st = (msg.get('header') or {}).get('stamp') or {}
    stamp = float(st.get('sec') or 0) + float(st.get('nanosec') or 0) * 1e-9
    if stamp > 0:
        now = time.time() if now is None else now
        if stamp + last_t < now:
            return 'trajectory ends in the past (stale command)'
    return ''
