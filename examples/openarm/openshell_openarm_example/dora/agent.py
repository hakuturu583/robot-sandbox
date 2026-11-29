#!/usr/bin/env python3
# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Deterministic demo application (runs in the untrusted Application Sandbox).

A stand-in for an AI agent / VLA controlling the bimanual OpenArm. It only uses the Dora
node API: it receives `joint_states`, `safety_status` (safety_msgs/SafetyStatus: execution
feedback referencing the executed command's stamp) and `command_ack` (admission result of
every command it sent) and sends `left_arm_trajectory` / `right_arm_trajectory`.
Scenario (slow, one effect per step):

  STEP 1 normal      both arms to a ready pose                 -> executed
  STEP 2 limit       right elbow beyond its joint limit        -> clamped at the limit
  STEP 3 velocity    left arm jumps to a new pose in 0.3 s     -> slowed to the speed limit
  STEP 4 invalid     unknown field / NaN messages              -> discarded, no motion
  STEP 5 stop        start moving home, then stop sending      -> safe stop, robot freezes

Every step is appended as a JSON line to $RSB_RESULTS (if set). Test hooks: RSB_CONTROL_DIR
(<dir>/go starts the scenario, <dir>/stream makes the agent stream HOME afterwards).
"""

import json
import math
import os
import time

from dora import Node
import pyarrow as pa
from rsb_dora.schemas import joint_trajectory, now_stamp, SCHEMAS

RIGHT = [f'openarm_right_joint{i}' for i in range(1, 8)]
LEFT = [f'openarm_left_joint{i}' for i in range(1, 8)]
ARM = RIGHT  # backwards compatible name (tests)
HOME = [0.0] * 7
READY_R = [1.0, 0.0, 0.0, 1.5, 0.0, 0.0, 0.0]
READY_L = [-1.0, 0.0, 0.0, 1.5, 0.0, 0.0, 0.0]
LIMIT_R = [1.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0]   # elbow (joint4) lower limit is 0.0
JUMP_L = [-2.3, 0.0, 0.0, 0.4, 0.0, 0.0, 0.0]    # left arm up: requested in 0.3 s
GOAL = READY_R                                   # right arm goal of STEP 1 (tests)


class Agent:

    def __init__(self, node):
        self.node = node
        self.results = os.environ.get('RSB_RESULTS')
        self.control_dir = os.environ.get('RSB_CONTROL_DIR')
        self.positions = {}
        self.safety = {}
        self.decisions_seen = set()
        self.phase = 'observe'
        self.phase_start = time.monotonic()
        self.t0 = time.monotonic()
        self.goal = {'right': (HOME, 0.0), 'left': (HOME, 0.0)}   # side -> (pose, deadline)
        self.obs_latency = []
        self.sent = 0
        self.acks = {'accepted': 0, 'rejected': 0}
        self.rejections = []             # (stage, id, reason) of rejected commands
        self.sent_stamps = set()         # stamps of commands sent in the current phase
        self.matched_status = 0          # safety_status that referenced one of our commands
        self.limit_events = []           # (joint, code, requested, applied) seen
        self.returned = False
        self.velocity_result = {}
        self.last_report = time.monotonic()

    # ----------------------------------------------------------------- io
    def log(self, event, **kw):
        rec = {'t': round(time.monotonic() - self.t0, 3), 'phase': self.phase, 'event': event, **kw}
        print(json.dumps(rec), flush=True)
        if self.results:
            with open(self.results, 'a') as f:
                f.write(json.dumps(rec) + '\n')

    def flag(self, name):
        return bool(self.control_dir) and os.path.exists(os.path.join(self.control_dir, name))

    def on_joint_states(self, value):
        msg = value.to_pylist()[0]
        self.positions = dict(zip(msg['name'], msg['position']))
        st = msg['header']['stamp']
        self.obs_latency.append(time.time() - (st['sec'] + st['nanosec'] * 1e-9))

    def on_safety_status(self, value):
        """safety_msgs/SafetyStatus: decision of the window + events with requested and
        applied values, and the stamp of the command being executed."""
        m = value.to_pylist()[0]
        worst = None
        for e in m.get('events') or []:
            if e['code_name'] != 'LATCHED' and (worst is None or e['decision'] > worst['decision']):
                worst = e
            if e['joint'] and e['code_name'] in ('POSITION_LIMIT', 'VELOCITY_LIMIT'):
                self.limit_events.append((e['joint'], e['code_name'], e['requested'], e['applied']))
        latched = bool(m.get('safe_stop_latched'))
        self.safety = {'decision': m.get('decision_name'),
                       'safe_stop_latched': 'true' if latched else 'false',
                       'last_event': (worst or {}).get('code_name', 'LATCHED' if latched else 'NONE')}
        self.decisions_seen.add(m.get('decision_name'))
        if latched:
            self.decisions_seen.add('LATCHED')
        st = m.get('command_stamp') or {}
        if (st.get('sec'), st.get('nanosec')) in self.sent_stamps:
            self.matched_status += 1

    def on_command_ack(self, value):
        a = value.to_pylist()[0]
        self.acks[a['result']] = self.acks.get(a['result'], 0) + 1
        if a['result'] == 'rejected':
            self.rejections.append((a['stage'], a['id'], a['reason']))

    def set_goal(self, side, pose, seconds):
        self.goal[side] = (pose, time.monotonic() + seconds)

    def stream(self):
        """Send both arm goals (fresh stamp, same absolute goal time: agent-like stream)."""
        for side, names in (('right', RIGHT), ('left', LEFT)):
            pose, deadline = self.goal[side]
            remaining = max(deadline - time.monotonic(), 0.05)
            msg = joint_trajectory(names, pose, remaining)
            st = msg.to_pylist()[0]['header']['stamp']
            self.sent_stamps.add((st['sec'], st['nanosec']))
            self.node.send_output(f'{side}_arm_trajectory', msg)
        self.sent += 1

    def arm(self, names=RIGHT):
        return [self.positions.get(j, float('nan')) for j in names]

    def start_phase(self, name):
        if self.phase not in ('observe',) and (self.acks['accepted'] or self.acks['rejected']):
            self.log('feedback', acks=dict(self.acks), rejections=self.rejections[-5:],
                     status_matching_our_commands=self.matched_status)
        self.phase = name
        self.phase_start = time.monotonic()
        self.decisions_seen = set()
        self.acks = {'accepted': 0, 'rejected': 0}
        self.rejections = []
        self.sent_stamps = set()
        self.matched_status = 0
        self.limit_events = []
        self.log('phase_start')

    def elapsed(self):
        return time.monotonic() - self.phase_start

    def decisions(self):
        return sorted(d for d in self.decisions_seen if d)

    # ----------------------------------------------------------------- scenario
    def tick(self):
        p = self.phase
        if p == 'observe':
            if self.positions and self.flag('stream'):
                self.start_phase('stream')
            elif self.positions and (not self.control_dir or self.flag('go')):
                self.log('observation_received', positions=self.arm())
                self.set_goal('right', READY_R, 3.0)
                self.set_goal('left', READY_L, 3.0)
                self.start_phase('normal')
            elif self.elapsed() > 120:
                self.log('error', reason='no observation')
                self.start_phase('done')
            return
        if p in ('done',):
            if self.elapsed() < 0.06:
                self.log('scenario_complete')
            if self.flag('stream'):
                self.set_goal('right', HOME, 2.0)
                self.set_goal('left', HOME, 2.0)
                self.start_phase('stream')
            return
        if p == 'silence':
            # Simulated agent failure: no more commands. The robot side must stop safely.
            if self.safety.get('safe_stop_latched') == 'true' or 'SAFE_STOP' in self.decisions_seen:
                self.log('safe_stop_observed', latency_s=round(self.elapsed(), 3),
                         last_event=self.safety.get('last_event'))
                self.start_phase('done')
            elif self.elapsed() > 10.0:
                self.log('error', reason='no safe stop observed')
                self.start_phase('done')
            return

        self.stream()
        if p == 'stream':
            self.set_goal('right', HOME, 0.5)
            self.set_goal('left', HOME, 0.5)
        elif p == 'normal' and self.elapsed() > 4.5:
            err = max(abs(a - b) for a, b in zip(self.arm(), READY_R))
            self.log('normal_result', reached=err < 0.01, max_error=err, positions=self.arm())
            self.set_goal('right', LIMIT_R, 3.0)
            self.start_phase('limit')
        elif p == 'limit' and self.elapsed() > 5.0:
            ev = [e for e in self.limit_events
                  if e[0] == 'openarm_right_joint4' and e[1] == 'POSITION_LIMIT']
            self.log('limit_result', joint4=self.positions.get('openarm_right_joint4'),
                     decisions=self.decisions(),
                     limit_event=({'requested': ev[-1][2], 'applied': ev[-1][3]} if ev else None))
            self.set_goal('right', READY_R, 2.0)
            self.set_goal('left', JUMP_L, 0.3)
            self.start_phase('velocity')
        elif p == 'velocity' and self.elapsed() > 3.5 and not self.returned:
            self.velocity_result = dict(left=self.arm(LEFT), decisions=self.decisions())
            self.returned = True
            self.set_goal('left', READY_L, 2.0)
        elif p == 'velocity' and self.elapsed() > 6.5:
            self.log('velocity_result', **self.velocity_result)
            self.start_phase('invalid')
        elif p == 'invalid':
            # Two isolated corrupted messages (a corrupted sender, not a NaN stream: a
            # persistent NaN stream is escalated to SAFE_STOP, see safety_tests):
            # (a) unknown field -> rejected by the trusted command adapter
            # (b) NaN position  -> REJECTed by the SafetyController, never reaches hardware
            # Each burst lasts 0.3 s (< 0.5 s reject escalation of this configuration).
            e = self.elapsed()
            if 0.3 < e < 0.6 or 2.0 < e < 2.3:
                bad = pa.array([{'header': {'stamp': now_stamp(), 'frame_id': ''},
                                 'joint_names': RIGHT, 'points': [], 'evil': 1}])
                self.node.send_output('right_arm_trajectory', bad)
                nan_goal = [float('nan')] + READY_R[1:]
                self.node.send_output('right_arm_trajectory',
                                      joint_trajectory(RIGHT, nan_goal, 1.0))
            if self.elapsed() > 4.0:
                j1 = self.positions.get('openarm_right_joint1')
                self.log('invalid_result', joint1=j1,
                         joint1_finite=j1 is not None and math.isfinite(j1),
                         decisions=self.decisions(), rejections=self.rejections[-4:])
                self.set_goal('right', HOME, 4.0)
                self.set_goal('left', HOME, 4.0)
                self.start_phase('stop_motion')
        elif p == 'stop_motion' and self.elapsed() > 1.3:
            self.log('home_result', positions=self.arm(), latched=self.safety.get('safe_stop_latched'))
            self.start_phase('silence')

    def bench_tick(self):
        """RSB_SCENARIO=bench: stream HOME at the tick rate, report observation latency."""
        self.set_goal('right', HOME, 0.5)
        self.set_goal('left', HOME, 0.5)
        self.stream()
        if time.monotonic() - self.last_report > 5.0 and self.obs_latency:
            lat = sorted(self.obs_latency)
            q = lambda p: round(lat[min(len(lat) - 1, int(p * len(lat)))] * 1e3, 3)  # noqa: E731
            self.log('bench', observations=len(lat), commands_sent=self.sent,
                     window_s=round(time.monotonic() - self.last_report, 2),
                     obs_latency_ms={'p50': q(0.5), 'p95': q(0.95), 'p99': q(0.99),
                                     'max': round(lat[-1] * 1e3, 3)})
            self.obs_latency = []
            self.sent = 0
            self.last_report = time.monotonic()


def main():
    node = Node()
    agent = Agent(node)
    scenario = os.environ.get('RSB_SCENARIO', 'demo')
    agent.log('start', scenario=scenario, schemas=sorted(SCHEMAS))
    for event in node:
        if event['type'] == 'STOP':
            break
        if event['type'] != 'INPUT':
            continue
        if event['id'] == 'joint_states':
            agent.on_joint_states(event['value'])
        elif event['id'] == 'safety_status':
            agent.on_safety_status(event['value'])
        elif event['id'] == 'command_ack':
            agent.on_command_ack(event['value'])
        elif event['id'] == 'tick' and scenario == 'demo':
            agent.tick()
        elif event['id'] == 'tick' and scenario == 'bench':
            agent.bench_tick()


if __name__ == '__main__':
    main()
