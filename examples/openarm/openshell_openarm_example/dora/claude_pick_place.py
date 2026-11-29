#!/usr/bin/env python3
# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Claude does pick-and-place in the MuJoCo simulation - Claude Agent SDK Dora node.

Runs in the untrusted Application Sandbox. Claude gets in-process MCP tools only (no shell,
files, web or other built-in Claude Code tools):

  get_scene        object positions, goal regions, gripper positions / opening, safety
  move_gripper_to  move one gripper's tool centre point to x, y, z (IK on this side);
                   reports reached / unreachable / limited / rejected / safe_stop
  set_gripper      open or close one gripper; reports whether it is holding something
  go_home          bring one arm back to its home pose

Commands reach the robot only through Dora; joint and speed limits, command validation
and the watchdog are enforced on the trusted side. Claude cannot reach the simulator's
services (reset, teleport objects, pause): they are not bridged.

Environment: RSB_TASK, RSB_CLAUDE_MODEL (default claude-fable-5-2), RSB_CLAUDE_EFFORT
(default high), RSB_CLAUDE_MAX_TURNS (default 60), RSB_RESULTS, ANTHROPIC_API_KEY
(passed through, never written into the dataflow).
"""

import asyncio
import json
import os
import threading
import time

from claude_agent_sdk import (
    AssistantMessage, ClaudeAgentOptions, ClaudeSDKClient, create_sdk_mcp_server,
    ResultMessage, TextBlock, tool, ToolUseBlock,
)
from dora import Node
from sim_robot import FINGER, SIDES, SimRobot

SERVER = 'robot'
TOOL_NAMES = [f'mcp__{SERVER}__{n}'
              for n in ('get_scene', 'move_gripper_to', 'set_gripper', 'go_home')]
GOALS = {'red_goal': [0.30, -0.30], 'blue_goal': [0.30, 0.30]}

SYSTEM_PROMPT = """You control a bimanual robot (OpenArm v2.0: a body with a left and a
right 7-joint arm, each with a two-finger gripper) in a physics simulation, through tools.

World frame (metres): x forward from the robot, y to the robot's left, z up. A table top
is at z = 0.40, roughly x 0.06..0.88, y -0.55..0.55. Objects are 40 mm cubes resting on
the table (centre z ~ 0.42). The right arm works at y < 0.05, the left arm at y > -0.05;
comfortable reach is x 0.25..0.50.

move_gripper_to moves the gripper's tool centre point (between the fingertips) to a
point. The gripper always points forward (+x), tilted slightly down, fingers closing
sideways. Keep the tool centre point at z >= 0.447: below that the palm and fingertips
hit the table, so a cube is grasped on its upper half. Grasp an object from behind:
  1. open the gripper,
  2. move above and behind the object: (x - 0.10, y, 0.50),
  3. move to (x - 0.08, y, 0.467), then straight forward to (x, y, 0.447),
  4. close the gripper and check holding_object,
  5. lift by about 0.12 m, and re-check the object position with get_scene,
  6. move over the target, lower until the object's bottom is ~1 cm above the table
     (account for the object's offset from the gripper), open,
  7. move straight up to z = 0.56, then back to (0.25, +-0.15, 0.56), then go home -
     moving low near the object would drag it.

A safety controller you cannot change sits between you and the motors. Every tool
reports what actually happened: if a move is limited, rejected or unreachable, adapt
instead of repeating it. Use get_scene to verify the result; finish by stating where each
object ended up."""

DEFAULT_TASK = ('Put the red cube on the red goal with the right arm and the blue cube on '
                'the blue goal with the left arm. Check the final positions.')


def text_result(obj, is_error=False):
    out = {'content': [{'type': 'text', 'text': json.dumps(obj, ensure_ascii=False)}]}
    if is_error:
        out['is_error'] = True
    return out


def r3(v):
    return [round(float(x), 3) for x in v]


def make_tools(robot, log):
    @tool('get_scene', 'Object positions (m), goal regions, both grippers (tool centre '
          'point, finger opening, holding) and the safety controller state.', {})
    async def get_scene(args):
        objs = robot.objects()
        result = {
            'objects': {k: {'position': r3(v['position'])} for k, v in objs.items()},
            'goals': {k: {'center_xy': v, 'radius': 0.045} for k, v in GOALS.items()},
            'grippers': {s: {'tcp': r3(robot.tcp(s)),
                             'finger_position': round(robot.joint(FINGER[s]) or 0.0, 3)}
                         for s in SIDES},
            'safety': robot.safety_summary(),
        }
        log('tool', name='get_scene', result=result)
        return text_result(result)

    @tool('move_gripper_to', 'Move one gripper\'s tool centre point to x, y, z (metres, '
          'world frame) and wait until the motion ends. duration_s is optional (default: '
          'from the distance). Returns what actually happened.', {
              'type': 'object',
              'properties': {
                  'arm': {'type': 'string', 'enum': ['left', 'right']},
                  'x': {'type': 'number'}, 'y': {'type': 'number'}, 'z': {'type': 'number'},
                  'duration_s': {'type': 'number', 'minimum': 0.5, 'maximum': 10},
              },
              'required': ['arm', 'x', 'y', 'z'],
          })
    async def move_gripper_to(args):
        side = args['arm']
        res = await asyncio.to_thread(
            robot.move_tcp, side, [float(args['x']), float(args['y']), float(args['z'])],
            args.get('duration_s'))
        log('tool', name='move_gripper_to', args=args, result=res)
        return text_result(res)

    @tool('set_gripper', 'Open or close one gripper. Returns the finger position and '
          'whether an object is held between the fingers.', {
              'type': 'object',
              'properties': {'arm': {'type': 'string', 'enum': ['left', 'right']},
                             'state': {'type': 'string', 'enum': ['open', 'close']}},
              'required': ['arm', 'state'],
          })
    async def set_gripper(args):
        res = await asyncio.to_thread(robot.gripper, args['arm'], args['state'] == 'close')
        log('tool', name='set_gripper', args=args, result=res)
        return text_result(res)

    @tool('go_home', 'Bring one arm back to its home pose.', {
        'type': 'object', 'properties': {'arm': {'type': 'string', 'enum': ['left', 'right']}},
        'required': ['arm']})
    async def go_home(args):
        res = await asyncio.to_thread(robot.home, args['arm'])
        log('tool', name='go_home', args=args, result=res)
        return text_result(res)

    return [get_scene, move_gripper_to, set_gripper, go_home]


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
        max_turns=int(os.environ.get('RSB_CLAUDE_MAX_TURNS', '60')),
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
    from pick_place_agent import make_logger
    log = make_logger()
    robot = SimRobot()
    stop = threading.Event()
    node = Node()
    threading.Thread(target=robot.dora_loop, args=(node, stop), daemon=True).start()
    if not (robot.got_state.wait(120) and robot.got_objects.wait(60)):
        log('error', reason='no joint_states / object_states received')
        return
    time.sleep(1.0)
    robot.hold_all()
    try:
        asyncio.run(run_agent(robot, log))
    except Exception as e:  # noqa: BLE001 - report and keep holding the robot
        log('error', reason=f'{type(e).__name__}: {e}')
    log('objects', objects={k: r3(v['position']) for k, v in robot.objects().items()})
    log('agent_done')
    while not stop.is_set():
        time.sleep(1.0)


if __name__ == '__main__':
    main()
