# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""End-to-end (containers) test of the Claude pick-and-place node, without credentials.

claude_pick_place.py runs with the real claude-agent-sdk in the Application Sandbox of
runtime_claude_sim.yaml, but ANTHROPIC_BASE_URL points at the scripted mock of the
Messages API (test/claude_mock, MOCK_SCRIPT=pick_place). The mock replays fixed tool
calls (pick the red cube, place it on the red goal); this checks the tools, the IK and
the feedback path end to end in the MuJoCo scene - not Claude's planning.
"""

import json
import os
import pathlib
import sys
import time

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), 'e2e'))
from support import image, PKG, require_docker, sh, Stack  # noqa: E402

MOCK_DIR = pathlib.Path(__file__).resolve().parent / 'claude_mock'


def tweak(cfg, stack):
    app = cfg['application']
    app['network'] = 'none'           # the mock runs inside the container (loopback)
    app['secret_env'] = []
    app['environment'].update({
        'ANTHROPIC_BASE_URL': 'http://127.0.0.1:8787',
        'ANTHROPIC_API_KEY': 'mock-key-not-a-secret',
        'CLAUDE_CODE_DISABLE_NONESSENTIAL_TRAFFIC': '1',
        'MOCK_SCRIPT': 'pick_place',
        'MOCK_LOG': '/results/mock_requests.jsonl',
        'RSB_RESULTS': '/results/claude.jsonl',
    })
    app['volumes'] = [f'{stack.results}:/results', f'{MOCK_DIR}:/opt/rsb/test:ro']
    app['command'] = ['sh', '-c', 'python3 /opt/rsb/test/mock_messages_api.py & '
                      'cp /etc/rsb/app_dataflow.yaml /tmp/dataflow.yaml && '
                      'exec dora run /tmp/dataflow.yaml']


def read_jsonl(path):
    return [json.loads(ln) for ln in path.read_text().splitlines() if ln.strip()] \
        if path.exists() else []


@pytest.fixture(scope='module')
def run(tmp_path_factory):
    require_docker()
    if sh(['docker', 'image', 'inspect', image('openarm-application-claude-sim:latest')],
          check=False).returncode != 0:
        pytest.skip(f"image {image('openarm-application-claude-sim:latest')} not built")
    s = Stack(tmp_path_factory.mktemp('claude_sim'), name='openarm-claude-sim-test',
              config=PKG / 'config' / 'runtime_claude_sim.yaml', tweak=tweak)
    s.down()
    s.up()
    try:
        end = time.monotonic() + 240
        while time.monotonic() < end:
            if any(e['event'] in ('agent_done', 'error')
                   for e in read_jsonl(s.results / 'claude.jsonl')):
                break
            time.sleep(1.0)
        yield {'agent': read_jsonl(s.results / 'claude.jsonl'),
               'requests': read_jsonl(s.results / 'mock_requests.jsonl'),
               'query': s.query()}
    finally:
        s.down()


def tool_results(run):
    out = {}
    for r in run['requests']:
        if r['last_tool_result'] and r['k'] not in out:
            out[r['k']] = json.loads(r['last_tool_result'])
    return [out[k] for k in sorted(out)]


def test_session_completed(run):
    assert 'error' not in [e['event'] for e in run['agent']], run['agent'][-5:]
    res = [e for e in run['agent'] if e['event'] == 'result']
    assert res and not res[-1]['is_error'], res


def test_only_robot_tools_are_exposed(run):
    robot = [r for r in run['requests'] if any(t.startswith('mcp__robot__') for t in r['tools'])]
    assert robot
    tools = set(robot[0]['tools'])
    assert {f'mcp__robot__{n}' for n in
            ('get_scene', 'move_gripper_to', 'set_gripper', 'go_home')} <= tools
    builtin = {'Bash', 'Read', 'Write', 'Edit', 'Glob', 'Grep', 'WebFetch', 'WebSearch'}
    assert not tools & builtin, f'built-in tools exposed: {tools & builtin}'


def test_tool_results_carry_scene_and_motion_feedback(run):
    r = tool_results(run)
    assert len(r) == 15, len(r)
    scene0 = r[0]
    assert set(scene0['objects']) == {'red_cube', 'blue_cube'}
    assert scene0['goals']['red_goal']['center_xy'] == [0.30, -0.30]
    moves = [x for x in r if 'tcp_error_m' in x]
    assert moves and all(x['outcome'] == 'reached' for x in moves), moves
    assert all(x['tcp_error_m'] < 0.01 for x in moves)
    close = r[5]
    assert close['outcome'] == 'closed' and close['holding_object'] is True, close
    lifted = r[7]['objects']['red_cube']['position']
    assert lifted[2] > 0.47, lifted        # the cube went up with the gripper


def test_red_cube_ends_on_the_red_goal(run):
    final = tool_results(run)[-1]
    x, y, z = final['objects']['red_cube']['position']
    assert ((x - 0.30) ** 2 + (y + 0.30) ** 2) ** 0.5 < 0.03, final['objects']
    assert z == pytest.approx(0.42, abs=0.01)
    blue = final['objects']['blue_cube']['position']
    assert blue[:2] == pytest.approx([0.45, 0.10], abs=0.01)   # untouched
    assert run['query']['safety']['safe_stop_latched'] == 'false'
