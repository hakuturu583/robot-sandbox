#!/usr/bin/env python3
# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Bimanual pick-and-place in the MuJoCo simulation (Application Sandbox, untrusted).

Task (default): the right arm puts the red cube on the red goal, the left arm puts the
blue cube on the blue goal - both arms at the same time. The agent only sees what the
trusted side bridges: joint states, object poses, safety status and command acks.

Per arm (closed loop on the observed object pose):
  1. above/behind the object         4. lift
  2. approach (fingers around it)    5. carry over the goal, corrected by the observed
  3. close; check the object is held    object-in-gripper offset; lower; open
                                     6. retreat, home; check the object is on the goal
Every step reports what the robot actually did (reached / limited / rejected / safe stop).

Environment: RSB_RESULTS (optional JSON lines log), RSB_PICK_PLACE (JSON
{"<object>": {"arm": "right", "goal": [x, y]}}) to change the task.
RSB_SCENARIO=safety_demo shows the safety controller (for the video): while both arms
move, the application hangs -> watchdog safe stop; it comes back and keeps pushing ->
ignored while latched; it holds and waits; the operator resets on the trusted side; both
arms resume the interrupted step. Afterwards: a too fast and a beyond-limit command.
"""

import json
import os
import threading
import time

from dora import Node
import numpy as np
from sim_robot import SimRobot

TABLE_Z = 0.40
CUBE_HALF = 0.02
# The hand needs the tool centre point >= ~4.5 cm above the table (fingertips / palm),
# so the cube is grasped on its upper half.
MIN_TCP_Z = TABLE_Z + 0.047
DEFAULT_TASK = {
    'red_cube': {'arm': 'right', 'goal': [0.30, -0.30]},
    'blue_cube': {'arm': 'left', 'goal': [0.30, 0.30]},
}
GOAL_TOLERANCE = 0.03   # [m] object centre within this distance of the goal centre


def make_logger():
    results = os.environ.get('RSB_RESULTS')
    t0 = time.monotonic()
    lock = threading.Lock()

    def log(event, **kw):
        rec = {'t': round(time.monotonic() - t0, 2), 'event': event, **kw}
        line = json.dumps(rec, ensure_ascii=False)
        with lock:
            print(line, flush=True)
            if results:
                with open(results, 'a') as f:
                    f.write(line + '\n')
    return log


def pick_and_place(robot, side, obj, goal, log, demo=None):
    def step(name, action):
        log('step_start', arm=side, object=obj, step=name)
        if demo is not None and name == 'above':
            demo['above'].set()
        res = action()
        if res.get('outcome') == 'safe_stop':
            log('step', arm=side, object=obj, step=name, **res)
            # The trusted side stopped the robot. A well-behaved application keeps its
            # request at the measured pose and waits: only the operator can release it.
            if demo is not None:
                demo['pushed'].wait(10.0)          # (demo: the AI kept pushing meanwhile)
            robot.resync()
            log('waiting_for_reset', arm=side)
            if not wait_until(lambda: not robot.latched(), 120.0):
                raise RuntimeError('safe stop was not reset by the operator')
            robot.resync()
            log('resumed', arm=side, step=name)
            log('step_start', arm=side, object=obj, step=name)
            res = action()
        log('step', arm=side, object=obj, step=name, **res)
        if res.get('outcome') not in ('reached', 'opened', 'closed'):
            raise RuntimeError(f'{name}: {res.get("outcome")}')
        return res

    o = np.array(robot.objects()[obj]['position'])
    log('object', arm=side, object=obj, position=[round(x, 3) for x in o])
    z_grasp = max(o[2] + 0.027, MIN_TCP_Z)
    step('open', lambda: robot.gripper(side, close=False))
    step('above', lambda: robot.move_tcp(side, [o[0] - 0.10, o[1], 0.50]))
    step('pre_grasp', lambda: robot.move_tcp(side, [o[0] - 0.08, o[1], z_grasp + 0.02]))
    step('approach', lambda: robot.move_tcp(side, [o[0], o[1], z_grasp], duration=1.2))
    grip = step('close', lambda: robot.gripper(side, close=True))
    if not grip['holding_object']:
        raise RuntimeError('grasp failed: nothing between the fingers')
    step('lift', lambda: robot.move_tcp(side, [o[0], o[1], z_grasp + 0.12], duration=1.5))

    # Closed loop: where is the object relative to the gripper now?
    held = np.array(robot.objects()[obj]['position'])
    offset = held - robot.tcp(side)
    log('in_hand', arm=side, object=obj, offset=[round(x, 3) for x in offset],
        lifted_m=round(float(held[2] - o[2]), 3))
    if held[2] - o[2] < 0.05:
        raise RuntimeError('object not lifted (slipped)')
    gx, gy = goal[0] - offset[0], goal[1] - offset[1]
    place_z = max(TABLE_Z + CUBE_HALF + 0.008 - offset[2], MIN_TCP_Z)
    step('carry', lambda: robot.move_tcp(side, [gx, gy, place_z + 0.10], duration=2.0))
    step('lower', lambda: robot.move_tcp(side, [gx, gy, place_z], duration=1.2))
    step('release', lambda: robot.gripper(side, close=False))
    # Leave without touching the object: straight up, back at a safe height, then home.
    tcp = robot.tcp(side)
    step('retreat', lambda: robot.move_tcp(side, [tcp[0], tcp[1], 0.56], duration=1.2))
    step('back', lambda: robot.move_tcp(side, [0.25, -0.15 if side == 'right' else 0.15, 0.56]))
    step('home', lambda: robot.home(side))

    final = np.array(robot.objects()[obj]['position'])
    err = float(np.linalg.norm(final[:2] - np.array(goal)))
    ok = bool(err < GOAL_TOLERANCE and abs(final[2] - (TABLE_Z + CUBE_HALF)) < 0.01)
    log('placed', arm=side, object=obj, final=[round(x, 3) for x in final],
        goal=goal, error_m=round(err, 4), success=ok)
    return ok


def wait_until(cond, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.05)
    return False


def freeze_during_pick_place(robot, log, demo):
    """Demo: the application hangs while both arms move, then keeps pushing its motion."""
    demo['above'].wait(60.0)
    time.sleep(0.5)
    log('scene', name='freeze')
    robot.paused.set()                                  # the AI stops sending anything
    t0 = time.monotonic()
    latched = wait_until(robot.latched, 3.0)
    log('safe_stop_observed', after_s=round(time.monotonic() - t0, 2), latched=latched,
        safety=robot.safety_summary())
    frozen = {s: robot.arm_q(s) for s in ('left', 'right')}
    time.sleep(1.5)
    log('scene', name='latched')     # the AI comes back and pushes a large motion (arms up)
    robot._set_goal('right_arm_trajectory', robot.ik['right'].joints,
                    [1.0, 0.0, 0.0, 0.6, 0.0, 0.0, 0.0], 2.0)
    robot._set_goal('left_arm_trajectory', robot.ik['left'].joints,
                    [-1.0, 0.0, 0.0, 0.6, 0.0, 0.0, 0.0], 2.0)
    robot.paused.clear()
    time.sleep(3.0)
    moved = max(float(np.max(np.abs(robot.arm_q(s) - frozen[s]))) for s in frozen)
    log('latched_result', moved_rad=round(moved, 4), latched=robot.latched())
    log('scene', name='waiting_for_reset')
    demo['pushed'].set()
    wait_until(lambda: not robot.latched(), 120.0)
    log('scene', name='resume')


def safety_scenes(robot, log):
    """Demo scenes with the right arm after the task: too fast, beyond the joint limit."""
    r = 'right'
    log('scene', name='too_fast')                       # 0.25 s for a large motion
    res = robot.move_joints(r, [1.1, 0.0, 0.0, 0.5, 0.0, 0.0, 0.0], duration=0.25)
    log('scene_result', name='too_fast', **res)
    log('move', name='home', **robot.home(r), safety=robot.safety_summary(r))
    # Upper-arm rotation (joint3, limit +-1.57 rad) asked to turn to 2.6 rad with the arm
    # raised: the forearm swings outwards, clear of the table, the body and the placed
    # cubes (checked with the MuJoCo model; lowering the elbow instead hits the table edge
    # and the tracking-error filter stops the robot, as it should).
    log('move', name='raise', **robot.move_joints(r, [1.2, 0.0, 0.0, 1.2, 0.0, 0.0, 0.0]))
    log('scene', name='beyond_limit')
    res = robot.move_joints(r, [1.2, 0.0, 2.6, 1.2, 0.0, 0.0, 0.0], duration=4.5, settle=1.0)
    log('scene_result', name='beyond_limit', **res)
    robot.home(r)
    log('scene', name='end')
    return res['outcome'] == 'limited'


def main():
    log = make_logger()
    task = json.loads(os.environ['RSB_PICK_PLACE']) if os.environ.get('RSB_PICK_PLACE') \
        else DEFAULT_TASK
    robot = SimRobot()
    stop = threading.Event()
    node = Node()
    threading.Thread(target=robot.dora_loop, args=(node, stop), daemon=True).start()
    if not (robot.got_state.wait(120) and robot.got_objects.wait(60)):
        log('error', reason='no joint_states / object_states received')
        return
    time.sleep(1.0)   # let the robot clock estimate settle
    time.sleep(float(os.environ.get('RSB_START_DELAY_S', '0')))   # e.g. viewers starting
    robot.hold_all()
    log('start', task=task, objects={k: [round(x, 3) for x in v['position']]
                                     for k, v in robot.objects().items()})
    results = {}
    demo = None
    if os.environ.get('RSB_SCENARIO') == 'safety_demo':
        demo = {'above': threading.Event(), 'pushed': threading.Event()}
        threading.Thread(target=freeze_during_pick_place, args=(robot, log, demo),
                         daemon=True).start()
        log('scene', name='pick_place')

    def worker(obj, spec):
        try:
            results[obj] = pick_and_place(robot, spec['arm'], obj, spec['goal'], log, demo)
        except Exception as e:  # noqa: BLE001 - report, keep the arm holding
            log('failed', arm=spec['arm'], object=obj, reason=str(e),
                safety=robot.safety_summary(spec['arm']))
            results[obj] = False

    threads = [threading.Thread(target=worker, args=item) for item in task.items()]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    if demo is not None and all(results.values()):
        try:
            results['safety_scenes'] = safety_scenes(robot, log)
        except Exception as e:  # noqa: BLE001
            log('failed', object='safety_scenes', reason=str(e), safety=robot.safety_summary())
            results['safety_scenes'] = False
    log('done', success=all(results.values()), results=results,
        objects={k: [round(x, 3) for x in v['position']] for k, v in robot.objects().items()})
    # Keep streaming the final pose (the robot holds); when this process exits the trusted
    # watchdog performs a safe stop.
    while not stop.is_set():
        time.sleep(1.0)


if __name__ == '__main__':
    main()
