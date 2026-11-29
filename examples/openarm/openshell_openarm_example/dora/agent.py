#!/usr/bin/env python3
# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Deterministic demo application (runs in the untrusted Application Sandbox).

A stand-in for an AI agent / VLA: it only uses the Dora node API. It receives
`joint_states` and `safety_status` observations and sends `joint_trajectory` commands,
following a fixed scenario so that the end-to-end test is reproducible:

  observe -> normal motion -> joint limit violation -> malformed / NaN commands ->
  home -> stop sending (simulated agent/link failure) -> observe SAFE_STOP -> idle

Every step is appended as a JSON line to $RSB_RESULTS (if set). Test hooks: see
RSB_CONTROL_DIR in Agent.__init__.
"""

import json
import math
import os
import time

from dora import Node
import pyarrow as pa
from rsb_dora.schemas import joint_trajectory, now_stamp, SCHEMAS

ARM = [f'openarm_right_joint{i}' for i in range(1, 8)]
HOME = [0.0] * 7
GOAL = [0.3, 0.2, 0.1, 0.4, -0.2, 0.1, 0.3]
LIMIT_GOAL = [0.0, 0.0, 0.0, -0.5, 0.0, 0.0, 0.0]   # joint4 lower limit is 0.0


class Agent:

    def __init__(self, node):
        self.node = node
        self.results = os.environ.get('RSB_RESULTS')
        self.positions = {}
        self.safety = {}
        self.decisions_seen = set()
        self.phase = 'observe'
        self.phase_start = time.monotonic()
        self.goal_deadline = 0.0
        self.t0 = time.monotonic()
        # Optional test hooks: wait for <dir>/go before moving; stream HOME afterwards
        # while <dir>/stream exists (used to test agent crash / link loss).
        self.control_dir = os.environ.get('RSB_CONTROL_DIR')
        self.obs_latency = []
        self.sent = 0
        self.last_report = time.monotonic()

    def flag(self, name):
        return bool(self.control_dir) and os.path.exists(os.path.join(self.control_dir, name))

    # ----------------------------------------------------------------- io
    def log(self, event, **kw):
        rec = {'t': round(time.monotonic() - self.t0, 3), 'phase': self.phase, 'event': event, **kw}
        print(json.dumps(rec), flush=True)
        if self.results:
            with open(self.results, 'a') as f:
                f.write(json.dumps(rec) + '\n')

    def on_joint_states(self, value):
        msg = value.to_pylist()[0]
        self.positions = dict(zip(msg['name'], msg['position']))
        st = msg['header']['stamp']
        self.obs_latency.append(time.time() - (st['sec'] + st['nanosec'] * 1e-9))

    def bench_tick(self):
        """RSB_SCENARIO=bench: stream HOME at the tick rate, report observation latency."""
        self.goal_deadline = time.monotonic() + 0.5
        self.send_goal(HOME, None)
        self.sent += 1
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

    def on_safety_status(self, value):
        msg = value.to_pylist()[0]
        if msg['status']:
            kv = {v['key']: v['value'] for v in msg['status'][0]['values']}
            self.safety = kv
            self.decisions_seen.add(kv.get('decision'))
            if kv.get('safe_stop_latched') == 'true':
                self.decisions_seen.add('LATCHED')

    def send_goal(self, goal, duration):
        remaining = max(self.goal_deadline - time.monotonic(), 0.05) if duration is None \
            else duration
        self.node.send_output('joint_trajectory', joint_trajectory(ARM, goal, remaining))

    def start_phase(self, name, goal_duration=None):
        self.phase = name
        self.phase_start = time.monotonic()
        if goal_duration is not None:
            self.goal_deadline = self.phase_start + goal_duration
        self.decisions_seen = set()
        self.log('phase_start')

    def elapsed(self):
        return time.monotonic() - self.phase_start

    def arm(self):
        return [self.positions.get(j, float('nan')) for j in ARM]

    # ----------------------------------------------------------------- scenario
    def tick(self):
        p = self.phase
        if p == 'observe':
            if self.positions and self.flag('stream'):
                self.start_phase('stream', goal_duration=1.0)
            elif self.positions and (not self.control_dir or self.flag('go')):
                self.log('observation_received', positions=self.arm())
                self.start_phase('normal', goal_duration=2.0)
            elif self.elapsed() > 120:
                self.log('error', reason='no observation')
                self.start_phase('done')
        elif p == 'normal':
            self.send_goal(GOAL, None)
            err = max(abs(a - b) for a, b in zip(self.arm(), GOAL))
            if err < 0.01 or self.elapsed() > 8.0:
                self.log('normal_result', reached=err < 0.01, max_error=err, positions=self.arm())
                self.start_phase('limit', goal_duration=1.0)
        elif p == 'limit':
            self.send_goal(LIMIT_GOAL, None)
            if self.elapsed() > 3.0:
                self.log('limit_result', joint4=self.positions.get('openarm_right_joint4'),
                         decisions=sorted(d for d in self.decisions_seen if d))
                self.start_phase('invalid')
        elif p == 'invalid':
            # (a) unknown field -> rejected by the trusted command adapter
            bad = pa.array([{'header': {'stamp': now_stamp(), 'frame_id': ''},
                             'joint_names': ARM, 'points': [], 'evil': 1}])
            self.node.send_output('joint_trajectory', bad)
            # (b) NaN position -> must never reach the hardware
            nan_goal = [float('nan')] + HOME[1:]
            self.node.send_output('joint_trajectory', joint_trajectory(ARM, nan_goal, 1.0))
            # keep a valid stream going so that the watchdog does not trip in this phase
            self.goal_deadline = time.monotonic() + 0.5
            self.send_goal(LIMIT_GOAL, None)
            if self.elapsed() > 1.5:
                j1 = self.positions.get('openarm_right_joint1')
                self.log('invalid_result', joint1=j1, joint1_finite=j1 is not None and
                         math.isfinite(j1), decisions=sorted(d for d in self.decisions_seen if d))
                self.start_phase('home', goal_duration=2.0)
        elif p == 'home':
            self.send_goal(HOME, None)
            if self.elapsed() > 3.5:
                self.log('home_result', positions=self.arm(), latched=self.safety.get(
                    'safe_stop_latched'))
                self.start_phase('silence')
        elif p == 'silence':
            # Simulated agent failure: no more commands. The robot side must stop safely.
            if self.safety.get('safe_stop_latched') == 'true' or 'SAFE_STOP' in self.decisions_seen:
                self.log('safe_stop_observed', latency_s=round(self.elapsed(), 3),
                         last_event=self.safety.get('last_event'))
                self.start_phase('done')
            elif self.elapsed() > 10.0:
                self.log('error', reason='no safe stop observed')
                self.start_phase('done')
        elif p == 'done':
            if self.elapsed() < 0.06:
                self.log('scenario_complete')
            if self.flag('stream'):
                self.start_phase('stream', goal_duration=1.0)
        elif p == 'stream':
            self.goal_deadline = time.monotonic() + 0.5
            self.send_goal(HOME, None)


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
        elif event['id'] == 'tick' and scenario == 'demo':
            agent.tick()
        elif event['id'] == 'tick' and scenario == 'bench':
            agent.bench_tick()


if __name__ == '__main__':
    main()
