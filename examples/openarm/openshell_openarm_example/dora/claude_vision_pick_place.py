#!/usr/bin/env python3
# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Claude does pick-and-place from CAMERA IMAGES - Claude Agent SDK Dora node.

Like claude_pick_place.py, but without the object ground truth: runtime_claude_vision_sim.yaml
does not bridge /sim/object_states, only the robot's head camera (camera_head_left of the
official OpenArm v2.0 model, 1280x720 RGB). Claude has to find the cubes in the images.

Tools (in-process MCP only; no shell, files or web):

  get_camera_image  the latest head camera image (PNG) + how to read it
  pixel_to_table    pixel (u, v) -> world point on the horizontal plane z (default 0.42, the
                    centre height of a cube on the table), from the camera's pose and field
                    of view in the robot model (calibration; no object information)
  get_scene         goal regions, both grippers (tool centre point, finger opening) and the
                    safety controller state - no object positions
  move_gripper_to / set_gripper / go_home   as in claude_pick_place.py

Environment: as claude_pick_place.py, plus RSB_CAMERA_DIR (default /tmp/rsb_camera: every
image given to Claude is also written there, for the demo video).
"""

import asyncio
import base64
import json
import os
import struct
import threading
import time
import zlib

import numpy as np
from claude_agent_sdk import (
    AssistantMessage, ClaudeAgentOptions, ClaudeSDKClient, create_sdk_mcp_server,
    ResultMessage, TextBlock, tool, ToolUseBlock,
)
from dora import Node
import mujoco
from claude_pick_place import DEFAULT_TASK, GOALS, make_tools as make_motion_tools, r3, text_result
from openarm_ik import load_model
from sim_robot import FINGER, SIDES, SimRobot

SERVER = 'robot'
TOOL_NAMES = [f'mcp__{SERVER}__{n}' for n in (
    'get_camera_image', 'pixel_to_table', 'get_scene', 'move_gripper_to', 'set_gripper',
    'go_home')]
CAMERA = 'camera_head_left'
CUBE_CENTRE_Z = 0.42

SYSTEM_PROMPT = """You control a bimanual robot (OpenArm v2.0: a body with a left and a
right 7-joint arm, each with a two-finger gripper) in a physics simulation, through tools.

You are NOT told where the objects are. You see the scene only through the robot's head
camera (get_camera_image): it looks forward and down at the table from above the arms.
Image left is the robot's left (+y), image right is the robot's right (-y), the top of the
image is far from the robot (+x). Both grippers are usually visible at the bottom.

To turn what you see into coordinates, call pixel_to_table(u, v) with the pixel (u = column
from the left, v = row from the top, image 1280x720) of the CENTRE of an object's visible
top face: it returns the world point on the plane z = 0.42 (the centre height of a cube
resting on the table) along that pixel's ray. Be careful to pick the centre: a few pixels
are about a centimetre on the table. Goals are flat discs on the table; their centres are
given by get_scene, you do not need to measure them.

World frame (metres): x forward from the robot, y to the robot's left, z up. A table top
is at z = 0.40, roughly x 0.06..0.88, y -0.55..0.55. Objects are 40 mm cubes resting on
the table (centre z ~ 0.42). The right arm works at y < 0.05, the left arm at y > -0.05;
comfortable reach is x 0.25..0.50.

move_gripper_to moves the gripper's tool centre point (between the fingertips) to a
point. The gripper always points forward (+x), tilted slightly down, fingers closing
sideways. Keep the tool centre point at z >= 0.447: below that the palm and fingertips
hit the table, so a cube is grasped on its upper half. Grasp an object from behind:
  1. look with the camera and measure the object's position with pixel_to_table,
  2. open the gripper,
  3. move above and behind the object: (x - 0.10, y, 0.50),
  4. move to (x - 0.08, y, 0.467), then straight forward to (x, y, 0.447),
  5. close the gripper and check holding_object (the fingers stalled on something),
  6. lift by about 0.12 m, and look again with the camera to check the object came along,
  7. move over the target, lower until the object's bottom is ~1 cm above the table,
     open,
  8. move straight up to z = 0.56, then back to (0.25, +-0.15, 0.56), then go home -
     moving low near the object would drag it.
A gripper can hide an object from the camera; move it away (e.g. go home) and look again
if you cannot see it.

A safety controller you cannot change sits between you and the motors. Every tool
reports what actually happened: if a move is limited, rejected or unreachable, adapt
instead of repeating it. Verify the result with the camera; finish by stating where each
object ended up (as measured from the image)."""


def png_bytes(rgb):
    """Minimal PNG encoder (RGB8), the application image has no imaging library."""
    h, w, _ = rgb.shape
    raw = b''.join(b'\x00' + rgb[y].tobytes() for y in range(h))

    def chunk(tag, data):
        c = struct.pack('>I', len(data)) + tag + data
        return c + struct.pack('>I', zlib.crc32(tag + data) & 0xffffffff)

    return (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0))
            + chunk(b'IDAT', zlib.compress(raw, 6)) + chunk(b'IEND', b''))


class Camera:
    """Head camera model from the official robot model (pose is fixed: body, no joints)."""

    def __init__(self, name=CAMERA):
        m = load_model()
        d = mujoco.MjData(m)
        mujoco.mj_kinematics(m, d)
        mujoco.mj_camlight(m, d)
        c = m.camera(name).id
        self.pos = d.cam_xpos[c].copy()
        self.rot = d.cam_xmat[c].reshape(3, 3).copy()   # columns: camera x, y, z in world
        self.fovy = float(m.cam_fovy[c])
        self.width, self.height = (int(x) for x in m.cam_resolution[c])

    def ray(self, u, v):
        f = (self.height / 2) / np.tan(np.radians(self.fovy) / 2)
        d = np.array([(u - self.width / 2) / f, -(v - self.height / 2) / f, -1.0])
        return self.rot @ d

    def pixel_to_plane(self, u, v, z):
        d = self.ray(u, v)
        if d[2] >= -1e-6:
            return None
        t = (z - self.pos[2]) / d[2]
        return self.pos + t * d


class VisionRobot(SimRobot):
    """SimRobot that also keeps the latest head camera frame (no object observations)."""

    def __init__(self):
        super().__init__()
        self.frame = None            # (monotonic receive time, HxWx3 uint8)
        self.got_camera = threading.Event()

    def on_input(self, node, event):
        if event['id'] == 'head_camera':
            self._on_image(event['value'])
        else:
            super().on_input(node, event)

    def _on_image(self, value):
        try:
            h = value.field('height')[0].as_py()
            w = value.field('width')[0].as_py()
            enc = value.field('encoding')[0].as_py()
            data = value.field('data')[0].values.to_numpy(zero_copy_only=False)
        except (KeyError, AttributeError):
            msg = value.to_pylist()[0]
            h, w, enc = msg['height'], msg['width'], msg['encoding']
            data = np.asarray(msg['data'], dtype=np.uint8)
        if enc not in ('rgb8', 'bgr8') or data.size != h * w * 3:
            return
        img = data.astype(np.uint8, copy=False).reshape(h, w, 3)
        if enc == 'bgr8':
            img = img[:, :, ::-1]
        with self.lock:
            self.frame = (time.monotonic(), img.copy())
        self.got_camera.set()


def make_tools(robot, camera, log):
    motion = {t.name: t for t in make_motion_tools(robot, log)}
    out_dir = os.environ.get('RSB_CAMERA_DIR', '/tmp/rsb_camera')
    os.makedirs(out_dir, exist_ok=True)
    counter = {'n': 0}

    @tool('get_camera_image', 'The latest image of the robot\'s head camera (RGB, 1280x720, '
          'looking forward and down at the table). Use pixel_to_table to measure positions.',
          {})
    async def get_camera_image(args):
        with robot.lock:
            frame = robot.frame
        if frame is None:
            return text_result({'error': 'no camera image received yet'}, is_error=True)
        t_rx, img = frame
        png = png_bytes(img)
        counter['n'] += 1
        path = os.path.join(out_dir, f'{counter["n"]:03d}.png')
        with open(path, 'wb') as f:
            f.write(png)
        info = {'camera': CAMERA, 'width': img.shape[1], 'height': img.shape[0],
                'age_s': round(time.monotonic() - t_rx, 2),
                'note': 'image left = robot left (+y), top = far (+x); use pixel_to_table'}
        log('tool', name='get_camera_image', result={**info, 'file': path, 'index': counter['n']})
        return {'content': [
            {'type': 'image', 'data': base64.b64encode(png).decode(), 'mimeType': 'image/png'},
            {'type': 'text', 'text': json.dumps(info)},
        ]}

    @tool('pixel_to_table', 'World point (metres) where the ray through image pixel (u, v) of '
          'the head camera meets the horizontal plane z (default 0.42 = centre height of a cube '
          'on the table). u: column from the left, v: row from the top.', {
              'type': 'object',
              'properties': {'u': {'type': 'number'}, 'v': {'type': 'number'},
                             'z': {'type': 'number'}},
              'required': ['u', 'v'],
          })
    async def pixel_to_table(args):
        u, v = float(args['u']), float(args['v'])
        z = float(args.get('z', CUBE_CENTRE_Z))
        if not (0 <= u <= camera.width and 0 <= v <= camera.height):
            res = {'error': f'pixel outside the image ({camera.width}x{camera.height})'}
        else:
            p = camera.pixel_to_plane(u, v, z)
            res = {'error': 'the ray does not reach that plane'} if p is None else \
                {'point': r3(p), 'pixel': [u, v], 'plane_z': z}
        log('tool', name='pixel_to_table', args=args, result=res)
        return text_result(res, is_error='error' in res)

    @tool('get_scene', 'Goal regions, both grippers (tool centre point, finger opening) and '
          'the safety controller state. Object positions are NOT available: use the camera.',
          {})
    async def get_scene(args):
        result = {
            'goals': {k: {'center_xy': v, 'radius': 0.045} for k, v in GOALS.items()},
            'grippers': {s: {'tcp': r3(robot.tcp(s)),
                             'finger_position': round(robot.joint(FINGER[s]) or 0.0, 3)}
                         for s in SIDES},
            'safety': robot.safety_summary(),
        }
        log('tool', name='get_scene', result=result)
        return text_result(result)

    return [get_camera_image, pixel_to_table, get_scene, motion['move_gripper_to'],
            motion['set_gripper'], motion['go_home']]


async def run_agent(robot, camera, log):
    server = create_sdk_mcp_server(name=SERVER, version='1.0.0',
                                   tools=make_tools(robot, camera, log))
    options = ClaudeAgentOptions(
        model=os.environ.get('RSB_CLAUDE_MODEL', 'claude-fable-5-2'),
        effort=os.environ.get('RSB_CLAUDE_EFFORT', 'high'),
        system_prompt=SYSTEM_PROMPT,
        mcp_servers={SERVER: server},
        tools=[],                     # no built-in Claude Code tools (no shell, no files)
        allowed_tools=TOOL_NAMES,     # robot tools run without approval prompts
        permission_mode='dontAsk',    # anything else is denied
        setting_sources=[],           # ignore settings / hooks on disk
        max_turns=int(os.environ.get('RSB_CLAUDE_MAX_TURNS', '80')),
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
    robot = VisionRobot()
    camera = Camera()
    stop = threading.Event()
    node = Node()
    threading.Thread(target=robot.dora_loop, args=(node, stop), daemon=True).start()
    if not (robot.got_state.wait(120) and robot.got_camera.wait(60)):
        log('error', reason='no joint_states / head_camera received')
        return
    time.sleep(1.0)
    robot.hold_all()
    try:
        asyncio.run(run_agent(robot, camera, log))
    except Exception as e:  # noqa: BLE001 - report and keep holding the robot
        log('error', reason=f'{type(e).__name__}: {e}')
    log('agent_done')
    while not stop.is_set():
        time.sleep(1.0)


if __name__ == '__main__':
    main()
