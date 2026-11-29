# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""End-to-end (containers): Application Sandbox -> Dora -> ROS 2 Sandbox -> JTC ->
SafetyController -> OpenArm mock hardware -> JointState -> Dora -> Application Sandbox.

Run with tests/run_e2e.sh (needs docker, the two images and the openshell-robot CLI).
Hardware command values are verified on the trusted side (controller_manager
introspection), not only through what the application observes.
"""

import math
import os
import sys
import time

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), 'e2e'))
from support import require_docker, Stack  # noqa: E402

J1, J4 = 'openarm_right_joint1/position', 'openarm_right_joint4/position'


@pytest.fixture(scope='module')
def stack(tmp_path_factory):
    require_docker()
    s = Stack(tmp_path_factory.mktemp('e2e'))
    s.down()
    s.startup_s = s.up()
    yield s
    s.down()


@pytest.fixture(scope='module')
def scenario(stack):
    rec, script = stack.start_recorder(40)
    rec.stdin.write(script)
    rec.stdin.close()
    time.sleep(3.0)  # recorder subscribed
    stack.flag('go')
    done = stack.wait_event('scenario_complete', timeout=90)
    rec.wait(timeout=60)
    events = stack.agent_events()
    return {'events': {e['event']: e for e in events},
            'feedback': {e['phase']: e for e in events if e['event'] == 'feedback'},
            'recording': stack.recording(), 'done': done}


def test_startup_order_and_health(stack):
    st = stack.status()
    assert st['robot-control'] == ['running', 'healthy']
    assert st['robot-bridge'] == ['running', 'healthy']
    assert st['application'][0] == 'running'
    q = stack.query()
    for c in ('safety_controller', 'left_arm_controller', 'right_arm_controller',
              'left_gripper_controller', 'right_gripper_controller'):
        assert q['controllers'][c] == 'active'


def test_observation_reaches_application(scenario):
    assert 'observation_received' in scenario['events']


def test_normal_command_reaches_hardware(scenario):
    ev = scenario['events']['normal_result']
    assert ev['reached'], ev
    hw = [r['hw'] for r in scenario['recording'] if 'hw' in r]
    assert hw, 'no introspection data recorded'
    assert max(h[J1] for h in hw) == pytest.approx(1.0, abs=0.01)  # READY pose


def test_hardware_commands_always_within_limits(scenario):
    hw = [(r['t'], r['hw']) for r in scenario['recording'] if 'hw' in r]
    for _, h in hw:
        for k, v in h.items():
            assert math.isfinite(v), f'non-finite hardware command {k}={v}'
        assert h[J4] >= -1e-9, 'joint4 lower limit (0.0) violated at the hardware'
    # velocity limit (1.0 rad/s via joint_limits params) on the hardware command
    for (t1, a), (t2, b) in zip(hw, hw[1:]):
        if t2 - t1 > 0.05:
            assert abs(b[J1] - a[J1]) / (t2 - t1) < 1.0 * 1.3


def test_limit_violation_is_modified(scenario):
    ev = scenario['events']['limit_result']
    assert ev['joint4'] >= 0.0
    assert 'MODIFY' in ev['decisions']


def test_velocity_jump_is_slowed(scenario):
    ev = scenario['events']['velocity_result']
    assert 'MODIFY' in ev['decisions']
    assert ev['left'][0] == pytest.approx(-2.3, abs=0.02)   # reached, but slowly


def test_invalid_commands_rejected(stack, scenario):
    ev = scenario['events']['invalid_result']
    assert ev['joint1_finite']
    assert "rejected right_arm_trajectory: unknown field(s) ['evil']" in stack.logs('robot-bridge')


def test_command_interruption_safe_stop(stack, scenario):
    ev = scenario['events']['safe_stop_observed']
    assert ev['latency_s'] < 1.5
    assert ev['last_event'] in ('WATCHDOG_TIMEOUT', 'LATCHED')
    q = stack.query()
    assert q['safety']['safe_stop_latched'] == 'true'
    assert q['controllers']['safety_controller'] == 'active'


def _wait_latched(stack, value, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        s = stack.query()['safety']
        if s and s['safe_stop_latched'] == value:
            return time.monotonic()
        time.sleep(0.2)
    return None


def test_agent_crash_keeps_trusted_control(stack, scenario):
    # Agent streams HOME again; trusted operator resets the latch.
    stack.flag('stream')
    time.sleep(1.0)
    stack.reset_safe_stop()
    assert _wait_latched(stack, 'false', 10), 'reset did not clear the latch'
    time.sleep(1.5)
    assert stack.query()['safety']['safe_stop_latched'] == 'false'
    t_kill = time.monotonic()
    stack.compose('kill', 'application')            # agent crash
    t_latched = _wait_latched(stack, 'true', 10)
    assert t_latched is not None, 'no safe stop after agent crash'
    q = stack.query()
    assert q['controllers']['safety_controller'] == 'active'
    assert q['safety']['last_event'] in ('WATCHDOG_TIMEOUT', 'LATCHED')
    st = stack.status()
    assert st['robot-control'] == ['running', 'healthy'], 'control process affected by app crash'
    print(f'agent crash -> latched safe stop observed after {t_latched - t_kill:.2f}s '
          '(includes query overhead)')


def test_dora_link_loss_triggers_watchdog(stack):
    stack.compose('up', '-d', 'application')       # restart the application sandbox
    time.sleep(6.0)        # the restarted agent goes straight to streaming HOME (stream flag)
    stack.reset_safe_stop()
    assert _wait_latched(stack, 'false', 15)
    # Kill only the link client (Dora connection) inside the application sandbox.
    kill = ("import os,signal\n"
            "for p in os.listdir('/proc'):\n"
            "  if p.isdigit() and int(p) != os.getpid():\n"
            "    try: c=open(f'/proc/{p}/cmdline','rb').read()\n"
            "    except OSError: continue\n"
            "    if b'bin/rsb-link-client' in c: os.kill(int(p), signal.SIGKILL)\n")
    stack.exec('application', 'python3', '-c', kill)
    assert _wait_latched(stack, 'true', 10), 'no safe stop after Dora link loss'
    assert stack.status()['robot-control'] == ['running', 'healthy']


# ----------------------------------------------------------------- feedback to the AI side
def test_normal_commands_are_acked_and_status_references_them(scenario):
    fb = scenario['feedback']['normal']
    assert fb['acks']['accepted'] > 20, fb
    assert fb['acks']['rejected'] == 0, fb
    # safety_status carries the stamp of the command being executed = one we sent
    assert fb['status_matching_our_commands'] > 0, fb


def test_limit_event_reports_requested_and_applied(scenario):
    ev = scenario['events']['limit_result']['limit_event']
    assert ev is not None, 'no POSITION_LIMIT event for openarm_right_joint4 received'
    assert ev['requested'] < -0.05          # what the controller asked for
    assert ev['applied'] == pytest.approx(0.0, abs=1e-9)   # what reached the hardware


def test_invalid_commands_are_rejected_with_reasons(scenario):
    rej = scenario['events']['invalid_result']['rejections']
    reasons = ' '.join(r[2] for r in rej)
    assert all(r[0] == 'adapter' and r[1] == 'right_arm_trajectory' for r in rej), rej
    assert "unknown field(s) ['evil']" in reasons
    assert 'non-finite' in reasons
