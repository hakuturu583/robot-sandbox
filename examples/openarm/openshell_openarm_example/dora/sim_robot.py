# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Application-side client for the OpenArm pick-and-place simulation (untrusted side).

Everything goes through Dora:
  in : joint_states, object_states (mujoco_ros2_control_msgs/FreeJointStateArray),
       safety_status, command_ack, tick (20 Hz)
  out: {left,right}_arm_trajectory, {left,right}_gripper_trajectory

The Dora thread streams a setpoint for every arm and gripper on each tick: the motion is
interpolated here (smooth start/stop) and each message asks for the setpoint LOOKAHEAD
seconds ahead, stamped on the robot clock. A live command stream keeps the trusted
watchdog satisfied; if this process stops, the robot is stopped.

Blocking helpers (thread safe, one caller per arm):
  move_joints / move_tcp / gripper / tcp / objects
Each returns what actually happened (reached / limited / rejected / safe_stop, with the
safety controller's events), so callers - scripts or an LLM - can react to it.
"""

import collections
import math
import threading
import time

import numpy as np
from openarm_ik import ArmIK, load_model
from rsb_dora.clock import ROBOT_CLOCK
from rsb_dora.schemas import joint_trajectory

SIDES = ('left', 'right')
ARM_JOINTS = {s: [f'openarm_{s}_joint{i}' for i in range(1, 8)] for s in SIDES}
FINGER = {s: f'openarm_{s}_finger_joint1' for s in SIDES}
# Finger joint: 0 = closed. Right fingers open towards negative values, left positive.
OPEN = {'right': -0.6, 'left': 0.6}
CLOSE = {'right': -0.08, 'left': 0.08}   # squeeze target (stalls on the object)
HOME = [0.0, 0.0, 0.0, 1.5708, 0.0, 0.0, 0.0]
# Average planning speeds; the smoothstep peak (1.5x) stays below the trusted limits
# (1.0 rad/s joints 1-4 and fingers, 1.5 rad/s joints 5-7).
PLAN_SPEED = np.array([0.5, 0.5, 0.5, 0.5, 0.8, 0.8, 0.8])
FINGER_SPEED = 0.5
LOOKAHEAD = 0.1   # [s] time_from_start of each streamed setpoint
# Position actuators under gravity leave a steady-state error (sag): a motion is done when
# the setpoint has arrived and the joints have settled; move_tcp then corrects the sag in
# gripper (TCP) space.
REACHED_TOL = 0.05        # [rad] joint error accepted as reached without settling
SETTLED_VEL = 0.03        # [rad/s]
MAX_SAG = 0.35            # [rad] larger errors after settling: blocked / limited (the weak
#                           wrist actuators of the MJCF sag up to ~0.3 rad; blocked arms are
#                           caught by the TCP check after the corrections)
TCP_TOL = 0.006           # [m] correct the sag above this TCP error
TCP_MAX_ERROR = 0.02      # [m] report not_reached above this


def _xyz(p):
    return [p['x'], p['y'], p['z']]


class SimRobot:
    def __init__(self, ik_model=None):
        self.lock = threading.Lock()
        self.positions = {}
        self.velocities = {}
        self.js_time = 0.0               # monotonic receipt time of the latest joint_states
        self.objects_ = {}
        self.safety = {}
        self.acks = collections.deque(maxlen=400)
        self.goals = {}            # output id -> (joint names, start, target, t0, duration)
        self.got_state = threading.Event()
        self.got_objects = threading.Event()
        self.paused = threading.Event()   # set: send nothing (simulates a hung application)
        model = ik_model or load_model()
        self.ik = {s: ArmIK(model, s) for s in SIDES}
        self.ik_lock = threading.Lock()

    # ------------------------------------------------------------------ Dora side
    def dora_loop(self, node, stop):
        for event in node:
            if stop.is_set() or event['type'] == 'STOP':
                break
            if event['type'] == 'INPUT':
                self.on_input(node, event)

    def on_input(self, node, event):
        """One Dora input (subclasses add observations, e.g. camera images)."""
        eid = event['id']
        if eid == 'tick':
            self._stream(node)
            return
        msg = event['value'].to_pylist()[0]
        if eid == 'joint_states':
            ROBOT_CLOCK.observe_message(msg)
            with self.lock:
                self.js_time = time.monotonic()
                self.positions.update(zip(msg['name'], msg['position']))
                self.velocities.update(zip(msg['name'], msg['velocity'] or []))
            self.got_state.set()
        elif eid == 'object_states':
            with self.lock:
                for fj in msg['free_joints']:
                    pose = fj['pose']['pose']
                    self.objects_[fj['name']] = {
                        'position': _xyz(pose['position']),
                        'orientation': [pose['orientation'][k] for k in 'xyzw'],
                    }
            self.got_objects.set()
        elif eid == 'safety_status':
            with self.lock:
                self.safety = msg
        elif eid == 'command_ack':
            msg['t'] = time.monotonic()
            with self.lock:
                self.acks.append(msg)

    def _stream(self, node):
        if self.paused.is_set():
            return
        with self.lock:
            goals = dict(self.goals)
        now = time.monotonic()
        for out_id, (names, start, target, t0, duration) in goals.items():
            a = min(max((now + LOOKAHEAD - t0) / duration, 0.0), 1.0) if duration > 0 else 1.0
            h = a * a * (3.0 - 2.0 * a)
            node.send_output(out_id, joint_trajectory(names, start + (target - start) * h,
                                                      LOOKAHEAD))

    def _set_goal(self, out_id, names, target, duration):
        with self.lock:
            cur = np.array([self.positions.get(n, 0.0) for n in names])
            prev = self.goals.get(out_id)
            if prev is not None:   # continue from the current setpoint, not the measurement
                _, s0, s1, t0, d = prev
                a = min(max((time.monotonic() - t0) / d, 0.0), 1.0) if d > 0 else 1.0
                cur = s0 + (s1 - s0) * a * a * (3.0 - 2.0 * a)
            self.goals[out_id] = (names, cur, np.array(target, float), time.monotonic(),
                                  float(duration))

    # ------------------------------------------------------------------ state
    def joint(self, name):
        with self.lock:
            return self.positions.get(name)

    def arm_q(self, side):
        with self.lock:
            return np.array([self.positions.get(j, 0.0) for j in ARM_JOINTS[side]])

    def arm_speed(self, side):
        with self.lock:
            return float(max(abs(self.velocities.get(j, 0.0)) for j in ARM_JOINTS[side]))

    def objects(self):
        with self.lock:
            return {k: dict(v) for k, v in self.objects_.items()}

    def tcp(self, side):
        with self.ik_lock:
            p, _ = self.ik[side].fk(self.arm_q(side))
        return p

    def safety_summary(self, side=None):
        with self.lock:
            s = dict(self.safety)
        events = [e for e in (s.get('events') or [])
                  if side is None or e['joint'].startswith(f'openarm_{side}_')]
        return {'decision': s.get('decision_name'),
                'safe_stop_latched': bool(s.get('safe_stop_latched')),
                'events': [{'joint': e['joint'], 'event': e['code_name']} for e in events][:6]}

    def latched(self):
        """True while the trusted safety controller holds a (latched) safe stop."""
        with self.lock:
            return bool(self.safety.get('safe_stop_latched'))

    def resync(self):
        """Restart every setpoint stream from the measured pose (e.g. during / after a safe
        stop, so that the robot does not jump to stale setpoints once it is released)."""
        for side in SIDES:
            for out_id, names in ((f'{side}_arm_trajectory', ARM_JOINTS[side]),
                                  (f'{side}_gripper_trajectory', [FINGER[side]])):
                with self.lock:
                    cur = np.array([self.positions.get(n, 0.0) for n in names])
                    self.goals[out_id] = (names, cur, cur.copy(), time.monotonic(), 0.0)

    def hold_all(self):
        """Start streaming the current pose of everything that has no goal yet."""
        for side in SIDES:
            for out_id, names in ((f'{side}_arm_trajectory', ARM_JOINTS[side]),
                                  (f'{side}_gripper_trajectory', [FINGER[side]])):
                with self.lock:
                    have = out_id in self.goals
                    cur = [self.positions.get(n, 0.0) for n in names]
                if not have:
                    self._set_goal(out_id, names, cur, 0.0)

    # ------------------------------------------------------------------ motions
    def _window_events(self, side, t_start_robot, collected):
        with self.lock:
            s = dict(self.safety)
        st = (s.get('header') or {}).get('stamp') or {}
        window_end = (st.get('sec') or 0) + (st.get('nanosec') or 0) * 1e-9
        if window_end > t_start_robot + 0.25:  # status windows of this motion only (~2 windows)
            for e in s.get('events') or []:
                if e['joint'].startswith(f'openarm_{side}_') and e['decision'] >= 1:
                    collected[(e['joint'], e['code_name'])] = e
        return bool(s.get('safe_stop_latched'))

    def _acks_since(self, out_id, t_start):
        with self.lock:
            return [a for a in self.acks if a['t'] >= t_start and a['id'] == out_id]

    def move_joints(self, side, q, duration=None, tol=REACHED_TOL, settle=1.5):
        """Move one arm to joint positions q; blocks until reached / limited / stopped."""
        q = [float(x) for x in q]
        current = self.arm_q(side)
        if duration is None:
            duration = max(0.8, float(np.max(np.abs(np.array(q) - current) / PLAN_SPEED)))
        out_id = f'{side}_arm_trajectory'
        self.hold_all()
        t_start, t_robot = time.monotonic(), ROBOT_CLOCK.now()
        self._set_goal(out_id, ARM_JOINTS[side], q, duration)
        events, outcome = {}, 'timeout'
        while time.monotonic() - t_start < duration + 5.0:
            time.sleep(0.05)
            if self._window_events(side, t_robot, events):
                outcome = 'safe_stop'
                break
            err = float(np.max(np.abs(self.arm_q(side) - np.array(q))))
            elapsed = time.monotonic() - t_start
            if elapsed <= duration + LOOKAHEAD:
                continue
            settled = self.arm_speed(side) < SETTLED_VEL
            # Reached only once the arm is at rest: TCP corrections measured on a moving arm
            # would overshoot.
            if settled and err < max(tol, MAX_SAG):
                outcome = 'reached'
                break
            if elapsed > duration + settle and (settled or elapsed > duration + 2 * settle):
                outcome = 'limited' if events else 'not_reached'
                break
        with self.lock:
            feedback_age = time.monotonic() - self.js_time
        if outcome != 'safe_stop' and feedback_age > 1.0:
            outcome = 'no_feedback'   # the observations stopped: the state above is stale
        acks = self._acks_since(out_id, t_start)
        rejected = sorted({a['reason'] for a in acks if a['result'] == 'rejected'})
        if rejected and not any(a['result'] == 'accepted' for a in acks):
            outcome = 'rejected'
        final = self.arm_q(side)
        return {
            'outcome': outcome,
            'max_joint_error': round(float(np.max(np.abs(final - np.array(q)))), 3),
            'rejection_reasons': rejected[:3],
            'safety_events': [{'joint': j, 'event': c, 'requested': round(e['requested'], 3),
                               'applied': round(e['applied'], 3)}
                              for (j, c), e in events.items()][:6],
            'elapsed_s': round(time.monotonic() - t_start, 2),
            'feedback_age_s': round(feedback_age, 2),
        }

    def move_tcp(self, side, pos, duration=None, yaw=0.0):
        """Move the gripper's TCP to `pos` [m, world frame], gripper pointing forward/down."""
        with self.ik_lock:
            q, ep, er, pitch = self.ik[side].solve_grasp(pos, self.arm_q(side), yaw=yaw)
        if ep > 0.005:
            return {'outcome': 'unreachable', 'target': [round(x, 3) for x in pos],
                    'ik_position_error_m': round(ep, 3)}
        res = self.move_joints(side, q, duration)
        # Closed loop in TCP space: compensate the gravity sag (at most four corrections).
        target = np.asarray(pos, float)
        aim = target.copy()   # IK target, accumulates the corrections
        trace = []
        for _ in range(4):
            tcp = self.tcp(side)
            if res['outcome'] != 'reached' or np.linalg.norm(target - tcp) < TCP_TOL:
                break
            with self.ik_lock:
                corr = target - tcp
                corr *= min(1.0, 0.03 / max(float(np.linalg.norm(corr)), 1e-9))  # <= 3 cm
                # Seed with the previous solution: from a measured pose (e.g. where a safe
                # stop froze the arm) the solver can end in a local minimum.
                aim = aim + corr
                q, ep, er, _ = self.ik[side].solve_grasp(
                    aim, q, yaw=yaw,
                    pitches=(pitch, *[p for p in (0.35, 0.2, 0.0, 0.5) if p != pitch]))
            trace.append({'tcp_error': round(float(np.linalg.norm(target - tcp)), 4),
                          'ik_error': round(ep, 4)})
            if ep > 0.005:
                break
            res = self.move_joints(side, q, 0.6)
        tcp = self.tcp(side)
        if res['outcome'] == 'reached' and np.linalg.norm(target - tcp) > TCP_MAX_ERROR:
            res['outcome'] = 'not_reached'   # honest: the gripper is not where it was asked
        res['target'] = [round(float(x), 3) for x in pos]
        res['tcp'] = [round(float(x), 3) for x in tcp]
        res['tcp_error_m'] = round(float(np.linalg.norm(target - tcp)), 4)
        res['pitch_rad'] = pitch
        res['corrections'] = trace
        return res

    def gripper(self, side, close, duration=None):
        """Open or close one gripper; reports whether something is held between the fingers."""
        target = CLOSE[side] if close else OPEN[side]
        out_id = f'{side}_gripper_trajectory'
        self.hold_all()
        if duration is None:
            duration = max(0.6, abs(target - (self.joint(FINGER[side]) or 0.0)) / FINGER_SPEED)
        t_start = time.monotonic()
        self._set_goal(out_id, [FINGER[side]], [target], duration)
        time.sleep(duration)
        # Wait until the fingers stop (reached the target or stalled on an object).
        while time.monotonic() - t_start < duration + 3.0:
            with self.lock:
                v = abs(self.velocities.get(FINGER[side], 0.0))
            if v < 0.02 and time.monotonic() - t_start > duration + 0.3:
                break
            time.sleep(0.05)
        finger = self.joint(FINGER[side]) or 0.0
        acks = self._acks_since(out_id, t_start)
        holding = close and abs(finger) > abs(CLOSE[side]) + 0.08   # stalled on an object
        return {'outcome': 'closed' if close else 'opened',
                'finger_position': round(finger, 3), 'holding_object': bool(holding),
                'commands_accepted': sum(a['result'] == 'accepted' for a in acks)}

    def home(self, side):
        return self.move_joints(side, HOME)


def finite(x):
    return isinstance(x, float) and math.isfinite(x)
