# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""End-to-end (containers) test of the MuJoCo pick-and-place sample (runtime_sim.yaml).

Application Sandbox (pick_place_agent.py, no network, no ROS) -> Dora link ->
SafetyController -> mujoco_ros2_control (official OpenArm v2.0 MJCF + 2 cubes).
Both arms pick their cube and place it on its goal at the same time.
Run with tests/run_e2e.sh (needs images ghcr.io/hakuturu583/robot-sandbox/openarm-robotics:jazzy and
ghcr.io/hakuturu583/robot-sandbox/openarm-application-sim:latest).
"""

import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), 'e2e'))
from support import image, PKG, require_docker, sh, Stack  # noqa: E402

GRIPPERS = ['left_gripper_controller', 'right_gripper_controller']


@pytest.fixture(scope='module')
def run(tmp_path_factory):
    require_docker()
    if sh(['docker', 'image', 'inspect', image('openarm-application-sim:latest')],
          check=False).returncode != 0:
        pytest.skip(f"image {image('openarm-application-sim:latest')} not built")
    s = Stack(tmp_path_factory.mktemp('sim'), name='openarm-sim-test',
              config=PKG / 'config' / 'runtime_sim.yaml')
    s.down()
    s.up()
    try:
        s.wait_event('done', timeout=150)
        services = s.ros('ros2', 'service', 'list', '--no-daemon', '--spin-time', '5',
                         timeout=60).stdout.split()
        yield {'events': s.agent_events(), 'query': s.query(), 'status': s.status(),
               'services': services, 'stack': s}
    finally:
        s.down()


def by(run, event):
    return [e for e in run['events'] if e['event'] == event]


def test_both_cubes_placed_on_their_goals(run):
    done = by(run, 'done')[-1]
    assert done['success'], run['events'][-6:]
    placed = {e['object']: e for e in by(run, 'placed')}
    assert set(placed) == {'red_cube', 'blue_cube'}
    for e in placed.values():
        assert e['success'] and e['error_m'] < 0.03, e
        assert e['final'][2] == pytest.approx(0.42, abs=0.01)   # resting on the table


def test_grasp_is_checked_from_feedback(run):
    closes = [e for e in by(run, 'step') if e['step'] == 'close']
    assert len(closes) == 2 and all(e['holding_object'] for e in closes), closes
    for e in by(run, 'in_hand'):
        assert e['lifted_m'] > 0.05, e   # the object moved up with the gripper


def test_every_step_executed_without_safety_stop(run):
    steps = by(run, 'step')
    assert len(steps) == 2 * 12
    assert all(e['outcome'] in ('reached', 'opened', 'closed') for e in steps), \
        [e for e in steps if e['outcome'] not in ('reached', 'opened', 'closed')]
    assert all(e.get('commands_accepted', 1) > 0 for e in steps)
    assert not by(run, 'failed')
    q = run['query']
    assert q['safety']['safe_stop_latched'] == 'false'
    for c in ['safety_controller', 'left_arm_controller', 'right_arm_controller', *GRIPPERS]:
        assert q['controllers'][c] == 'active', q['controllers']


def test_simulator_controls_stay_on_the_trusted_side(run):
    # The simulator's services exist on the trusted side ...
    assert '/mujoco_ros2_control_node/set_free_joint_state' in run['services']
    assert '/mujoco_ros2_control_node/reset_world' in run['services']
    # ... but the application has no network and no ROS: only the Dora link.
    s = run['stack']
    mode = sh(['docker', 'inspect', '-f', '{{.HostConfig.NetworkMode}}',
               s.container('application')]).stdout.strip()
    assert mode == 'none'
    r = s.exec('application', 'python3', '-c', 'import rclpy', check=False)
    assert r.returncode != 0
