#!/usr/bin/env python3
# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Claude controls the bimanual OpenArm - a Dora node built on the Claude Agent SDK.

Runs in the untrusted Application Sandbox. Claude gets three in-process MCP tools
(no shell, no files, no other built-in Claude Code tools):

  get_robot_state   joint positions of both arms, safety decision, recent command acks
  move_arm          move one arm to 7 joint positions over a duration and report the
                    outcome: reached / limited by the safety controller (requested vs
                    applied values) / rejected (with reasons) / safe stop
  hold              keep both arms where they are

The node talks to the robot only through Dora (`left_arm_trajectory`,
`right_arm_trajectory` out; `joint_states`, `safety_status`, `command_ack` in). Everything
safety related is enforced on the trusted side: Claude cannot exceed joint or speed
limits, and if this process dies the commands stop and the watchdog stops the robot.

Environment:
  RSB_TASK              natural language task for Claude (default: a short demo)
  RSB_CLAUDE_MODEL      model id (default claude-fable-5-2)
  RSB_CLAUDE_EFFORT     low | medium | high | xhigh | max (default high)
  RSB_CLAUDE_MAX_TURNS  (default 30)
  RSB_RESULTS           optional JSON lines log of the session
  ANTHROPIC_API_KEY     credentials of the Claude Agent SDK (passed through, never
                        written into the dataflow)
"""

import asyncio
import collections
import json
import math
import os
import threading
import time

from claude_agent_sdk import (
    AssistantMessage, ClaudeAgentOptions, ClaudeSDKClient, create_sdk_mcp_server,
    ResultMessage, TextBlock, tool, ToolUseBlock,
)
from dora import Node
from rsb_dora.schemas import joint_trajectory

JOINTS = {side: [f'openarm_{side}_joint{i}' for i in range(1, 8)] for side in ('left', 'right')}
# URDF limits of OpenArm v2.0 (the trusted side enforces them; told to Claude for planning).
LIMITS = {
    'right': [(-1.3963, 3.4907), (-0.1745, 3.3161), (-1.5708, 1.5708), (0.0, 2.4435),
              (-1.5708, 1.5708), (-0.7854, 0.7854), (-1.5708, 1.5708)],
    'left': [(-3.4907, 1.3963), (-3.3161, 0.1745), (-1.5708, 1.5708), (0.0, 2.4435),
             (-1.5708, 1.5708), (-0.7854, 0.7854), (-1.5708, 1.5708)],
}
SERVER = 'robot'
TOOL_NAMES = [f'mcp__{SERVER}__{n}' for n in ('get_robot_state', 'move_arm', 'hold')]

SYSTEM_PROMPT = f"""You control a real-time bimanual robot (OpenArm v2.0: a body with a left
and a right 7-joint arm) through the tools get_robot_state, move_arm and hold.

Joint order for each arm: joint1 .. joint7, values in radians. Joint limits:
- right arm: {LIMITS['right']}
- left arm:  {LIMITS['left']}
All joints at 0.0 is the home pose (arms hanging down). joint1 swings the arm forward
(positive on the right arm, negative on the left arm); joint4 is the elbow (0.0 = straight,
positive bends it). A "ready" pose is right [1.0, 0, 0, 1.5, 0, 0, 0] and
left [-1.0, 0, 0, 1.5, 0, 0, 0].

A safety controller you cannot change sits between you and the motors: it clamps
positions to the limits, limits speed to about 1 rad/s per joint, rejects invalid
commands and stops the robot if commands stop arriving. move_arm reports what actually
happened; if it says the motion was limited or rejected, adapt your plan instead of
repeating the same command. Check the state before you start and after you finish.
Keep each move simple (one arm, one target pose) and finish by saying what you did."""

DEFAULT_TASK = ('Put both arms in the ready pose, then wave with the right arm twice '
                '(bend and unbend the right elbow), and finally bring both arms home.')


class Robot:
    """State shared between the Dora thread and the agent's tools (thread safe)."""

    def __init__(self):
        self.lock = threading.Lock()
        self.positions = {}
        self.safety = {}
        self.acks = collections.deque(maxlen=200)
        self.goals = {}              # side -> (positions, absolute deadline [monotonic])
        self.got_state = threading.Event()

    def arm(self, side):
        with self.lock:
            return [self.positions.get(j) for j in JOINTS[side]]

    def set_goal(self, side, positions, seconds):
        with self.lock:
            self.goals[side] = (list(positions), time.monotonic() + seconds)

    def snapshot(self):
        with self.lock:
            return dict(self.positions), dict(self.safety), list(self.acks)


def dora_loop(node, robot, stop):
    """Owns the Dora node: receives observations, streams the current goals at 20 Hz."""
    for event in node:
        if stop.is_set() or event['type'] == 'STOP':
            break
        if event['type'] != 'INPUT':
            continue
        eid = event['id']
        if eid == 'joint_states':
            m = event['value'].to_pylist()[0]
            with robot.lock:
                robot.positions.update(zip(m['name'], m['position']))
            robot.got_state.set()
        elif eid == 'safety_status':
            m = event['value'].to_pylist()[0]
            with robot.lock:
                robot.safety = m
        elif eid == 'command_ack':
            a = event['value'].to_pylist()[0]
            a['t'] = time.monotonic()
            with robot.lock:
                robot.acks.append(a)
        elif eid == 'tick':
            with robot.lock:
                goals = dict(robot.goals)
            # Stream every active goal (fresh stamp, same absolute goal time): a live
            # command stream keeps the trusted watchdog satisfied.
            for side, (pose, deadline) in goals.items():
                remaining = max(deadline - time.monotonic(), 0.05)
                node.send_output(f'{side}_arm_trajectory',
                                 joint_trajectory(JOINTS[side], pose, remaining))


def text_result(obj, is_error=False):
    out = {'content': [{'type': 'text', 'text': json.dumps(obj, ensure_ascii=False)}]}
    if is_error:
        out['is_error'] = True
    return out


def make_tools(robot, log):
    def summarize_safety(s, since_side=None):
        events = [{'joint': e['joint'], 'event': e['code_name'], 'decision': e['decision'],
                   'requested': round(e['requested'], 3) if e['requested'] == e['requested'] else None,
                   'applied': round(e['applied'], 3) if e['applied'] == e['applied'] else None}
                  for e in (s.get('events') or [])
                  if not since_side or e['joint'].startswith(f'openarm_{since_side}_')]
        return {'decision': s.get('decision_name'), 'safe_stop_latched': s.get('safe_stop_latched'),
                'events': events[:8]}

    @tool('get_robot_state', 'Current joint positions of both arms (radians), the safety '
          'controller decision and the results of the most recent commands.', {})
    async def get_robot_state(args):
        pos, safety, acks = robot.snapshot()
        arms = {side: [round(pos.get(j, float('nan')), 3) for j in JOINTS[side]]
                for side in JOINTS}
        recent = acks[-20:]
        result = {
            'arms': arms,
            'safety': summarize_safety(safety),
            'recent_commands': {
                'accepted': sum(a['result'] == 'accepted' for a in recent),
                'rejected': [{'id': a['id'], 'stage': a['stage'], 'reason': a['reason']}
                             for a in recent if a['result'] == 'rejected'][-3:],
            },
        }
        log('tool', name='get_robot_state', result=result)
        return text_result(result)

    @tool('move_arm', 'Move one arm to a target pose of 7 joint positions (radians) over '
          'duration_s seconds and wait until the motion ends. Returns what actually '
          'happened, including any limiting or rejection by the safety controller.', {
              'type': 'object',
              'properties': {
                  'arm': {'type': 'string', 'enum': ['left', 'right']},
                  'positions': {'type': 'array', 'items': {'type': 'number'},
                                'minItems': 7, 'maxItems': 7},
                  'duration_s': {'type': 'number', 'minimum': 0.2, 'maximum': 20},
              },
              'required': ['arm', 'positions', 'duration_s'],
          })
    async def move_arm(args):
        side, target, duration = args['arm'], [float(x) for x in args['positions']], \
            float(args['duration_s'])
        if not robot.got_state.is_set():
            return text_result({'error': 'no robot state yet'}, is_error=True)
        t_start = time.monotonic()
        t_start_wall = time.time()
        # Hold the other arm where it is (both arms are streamed once a move started).
        other = 'left' if side == 'right' else 'right'
        with robot.lock:
            if other not in robot.goals:
                robot.goals[other] = ([robot.positions.get(j, 0.0) for j in JOINTS[other]],
                                      time.monotonic())
        robot.set_goal(side, target, duration)
        limited_events = {}
        outcome = 'timeout'
        while time.monotonic() - t_start < duration + 4.0:
            await asyncio.sleep(0.05)
            pos, safety, acks = robot.snapshot()
            st = (safety.get('header') or {}).get('stamp') or {}
            window_end = (st.get('sec') or 0) + (st.get('nanosec') or 0) * 1e-9
            # Only status windows that ended after this move started belong to it
            # (window = 0.1 s; the previous goal can still be in flight for one tick, so
            # skip ~2 windows).
            events = (safety.get('events') or []) if window_end > t_start_wall + 0.25 else []
            for e in events:
                if e['joint'].startswith(f'openarm_{side}_') and e['decision'] >= 1:
                    limited_events[(e['joint'], e['code_name'])] = e
            if safety.get('safe_stop_latched'):
                outcome = 'safe_stop'
                break
            current = [pos.get(j, float('nan')) for j in JOINTS[side]]
            err = max(abs(a - b) for a, b in zip(current, target))
            settled = time.monotonic() - t_start > duration
            if err < 0.01:
                outcome = 'reached'
                break
            if settled and time.monotonic() - t_start > duration + 1.5:
                # The arm stopped short of the target: limited by the safety controller.
                outcome = 'limited' if limited_events else 'not_reached'
                break
        my_acks = [a for a in acks if a['t'] >= t_start and a['id'] == f'{side}_arm_trajectory']
        rejected = [a['reason'] for a in my_acks if a['result'] == 'rejected']
        if rejected and not any(a['result'] == 'accepted' for a in my_acks):
            outcome = 'rejected'
        final = [round(x, 3) for x in robot.arm(side)]
        result = {
            'outcome': outcome,
            'arm': side,
            'requested': [round(x, 3) for x in target],
            'final_positions': final,
            'max_error': round(max(abs(a - b) for a, b in zip(final, target)), 3)
            if all(isinstance(x, float) and math.isfinite(x) for x in final) else None,
            'commands_accepted': sum(a['result'] == 'accepted' for a in my_acks),
            'rejection_reasons': sorted(set(rejected))[:3],
            'safety_events': [{'joint': j, 'event': c,
                               'requested': round(e['requested'], 3),
                               'applied': round(e['applied'], 3)}
                              for (j, c), e in limited_events.items()][:8],
            'elapsed_s': round(time.monotonic() - t_start, 2),
        }
        log('tool', name='move_arm', args=args, result=result)
        return text_result(result)

    @tool('hold', 'Keep both arms at their current positions.', {})
    async def hold(args):
        for side in JOINTS:
            robot.set_goal(side, [p if p is not None else 0.0 for p in robot.arm(side)], 0.5)
        result = {'holding': {side: [round(x or 0.0, 3) for x in robot.arm(side)] for side in JOINTS}}
        log('tool', name='hold', result=result)
        return text_result(result)

    return [get_robot_state, move_arm, hold]


async def run_agent(robot, log):
    server = create_sdk_mcp_server(name=SERVER, version='1.0.0', tools=make_tools(robot, log))
    options = ClaudeAgentOptions(
        model=os.environ.get('RSB_CLAUDE_MODEL', 'claude-fable-5-2'),
        effort=os.environ.get('RSB_CLAUDE_EFFORT', 'high'),
        system_prompt=SYSTEM_PROMPT,
        mcp_servers={SERVER: server},
        tools=[],                     # no built-in Claude Code tools (no shell, no files)
        allowed_tools=TOOL_NAMES,     # robot tools run without approval prompts
        permission_mode='dontAsk',    # anything else is denied
        setting_sources=[],           # ignore settings / hooks on disk
        max_turns=int(os.environ.get('RSB_CLAUDE_MAX_TURNS', '30')),
        cwd='/tmp',
    )
    task = os.environ.get('RSB_TASK', DEFAULT_TASK)
    log('task', task=task, model=options.model)
    async with ClaudeSDKClient(options=options) as client:
        await client.query(task)
        async for message in client.receive_response():
            if isinstance(message, AssistantMessage):
                for block in message.content:
                    if isinstance(block, TextBlock) and block.text.strip():
                        log('claude', text=block.text)
                    elif isinstance(block, ToolUseBlock):
                        log('tool_call', name=block.name, input=block.input)
            elif isinstance(message, ResultMessage):
                log('result', subtype=message.subtype, is_error=message.is_error,
                    turns=message.num_turns, cost_usd=message.total_cost_usd,
                    result=message.result)


def main():
    results = os.environ.get('RSB_RESULTS')
    t0 = time.monotonic()

    def log(event, **kw):
        rec = {'t': round(time.monotonic() - t0, 2), 'event': event, **kw}
        print(json.dumps(rec, ensure_ascii=False), flush=True)
        if results:
            with open(results, 'a') as f:
                f.write(json.dumps(rec, ensure_ascii=False) + '\n')

    robot = Robot()
    stop = threading.Event()
    node = Node()
    threading.Thread(target=dora_loop, args=(node, robot, stop), daemon=True).start()
    if not robot.got_state.wait(timeout=120):
        log('error', reason='no joint_states received')
        return
    try:
        asyncio.run(run_agent(robot, log))
    except Exception as e:  # noqa: BLE001 - report and keep holding the robot
        log('error', reason=f'{type(e).__name__}: {e}')
    # Task finished: keep streaming the last goals (the robot holds its pose). When this
    # process ends, the stream stops and the trusted watchdog performs a safe stop.
    log('agent_done')
    while not stop.is_set():
        time.sleep(1.0)


if __name__ == '__main__':
    main()
