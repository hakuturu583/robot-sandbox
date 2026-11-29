# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""End-to-end (containers) test of the safety demo in the MuJoCo simulation.

runtime_sim.yaml with RSB_SCENARIO=safety_demo: while both arms pick and place, the
application stops sending (hangs) -> the watchdog stops the robot; the application comes
back and pushes a large motion -> ignored while the safe stop is latched; the application
waits; the operator (this test, on the trusted side) resets; both arms resume the
interrupted step and finish. Then: a too fast command (velocity limited) and a command
beyond the joint limit (clamped).
"""

import os
import sys
import time

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), 'e2e'))
from support import image, PKG, require_docker, sh, Stack  # noqa: E402


@pytest.fixture(scope='module')
def run(tmp_path_factory):
    require_docker()
    if sh(['docker', 'image', 'inspect', image('openarm-application-sim:latest')],
          check=False).returncode != 0:
        pytest.skip(f"image {image('openarm-application-sim:latest')} not built")
    s = Stack(tmp_path_factory.mktemp('demo'), name='openarm-safety-demo-test',
              config=PKG / 'config' / 'runtime_sim.yaml', env={'RSB_SCENARIO': 'safety_demo'})
    s.down()
    s.up()
    reset = {}
    try:
        s.wait_event('waiting_for_reset', timeout=120)
        reset['latched_before'] = s.query()['safety']['safe_stop_latched']
        time.sleep(1.0)
        reset['t'] = time.monotonic()
        s.reset_safe_stop()                      # the operator, on the trusted side
        s.wait_event('done', timeout=150)
        yield {'events': s.agent_events(), 'query': s.query(), 'reset': reset}
    finally:
        s.down()


def by(run, event, **kw):
    return [e for e in run['events'] if e['event'] == event
            and all(e.get(k) == v for k, v in kw.items())]


def test_hang_is_stopped_by_the_watchdog(run):
    e = by(run, 'safe_stop_observed')[0]
    assert e['latched'] and e['after_s'] < 1.0, e
    stopped = [x for x in by(run, 'step') if x['outcome'] == 'safe_stop']
    assert {x['arm'] for x in stopped} == {'left', 'right'}, stopped


def test_commands_are_ignored_while_latched(run):
    e = by(run, 'latched_result')[0]
    assert e['latched'] is True
    # The application pushed a ~1 rad motion for 3 s; the arms did not follow it.
    assert e['moved_rad'] < 0.05, e
    assert run['reset']['latched_before'] == 'true'


def test_operator_reset_resumes_and_finishes_the_task(run):
    assert len(by(run, 'resumed')) == 2
    placed = {e['object']: e for e in by(run, 'placed')}
    assert set(placed) == {'red_cube', 'blue_cube'}
    assert all(e['success'] for e in placed.values()), placed


def test_too_fast_and_beyond_limit_commands_are_limited(run):
    fast = by(run, 'scene_result', name='too_fast')[0]
    assert {'VELOCITY_LIMIT'} <= {x['event'] for x in fast['safety_events']}, fast
    beyond = by(run, 'scene_result', name='beyond_limit')[0]
    assert beyond['outcome'] == 'limited', beyond
    ev = [x for x in beyond['safety_events']
          if x['joint'] == 'openarm_right_joint3' and x['event'] == 'POSITION_LIMIT']
    assert ev and ev[0]['applied'] == pytest.approx(1.5708, abs=1e-3), beyond
    done = by(run, 'done')[0]
    assert done['success'], done
    q = run['query']
    assert q['safety']['safe_stop_latched'] == 'false'
