# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""End-to-end (containers) test of the Claude Agent SDK Dora node, without credentials.

The real claude-agent-sdk (and its bundled Claude Code CLI) runs in the Application
Sandbox, but ANTHROPIC_BASE_URL points at a scripted mock of the Messages API
(test/claude_mock). This checks the integration - tool exposure, the MCP tool path,
Dora commands, feedback from the trusted side - not Claude's planning.
Run with tests/run_e2e.sh (needs image ghcr.io/hakuturu583/robot-sandbox/openarm-application-claude:latest).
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
    if sh(['docker', 'image', 'inspect', image('openarm-application-claude:latest')],
          check=False).returncode != 0:
        pytest.skip(f"image {image('openarm-application-claude:latest')} not built")
    s = Stack(tmp_path_factory.mktemp('claude'), name='openarm-claude-test',
              config=PKG / 'config' / 'runtime_claude.yaml', tweak=tweak)
    s.down()
    s.up()
    try:
        end = time.monotonic() + 240
        while time.monotonic() < end:
            if any(e['event'] in ('agent_done', 'error')
                   for e in read_jsonl(s.results / 'claude.jsonl')):
                break
            time.sleep(1.0)
        time.sleep(2.0)
        yield {'agent': read_jsonl(s.results / 'claude.jsonl'),
               'requests': read_jsonl(s.results / 'mock_requests.jsonl'),
               'query': s.query(), 'status': s.status(), 'stack': s}
    finally:
        s.down()


def tool_results(run):
    """Tool results the model received, in order (parsed JSON)."""
    out = {}
    for r in run['requests']:
        if r['last_tool_result'] and r['k'] not in out:
            out[r['k']] = json.loads(r['last_tool_result'])
    return [out[k] for k in sorted(out)]


def test_session_completed(run):
    events = [e['event'] for e in run['agent']]
    assert 'error' not in events, run['agent'][-5:]
    res = [e for e in run['agent'] if e['event'] == 'result']
    assert res and not res[-1]['is_error'], res


def test_only_robot_tools_are_exposed(run):
    robot = [r for r in run['requests'] if any(t.startswith('mcp__robot__') for t in r['tools'])]
    assert robot, 'the robot MCP tools never reached the model'
    tools = set(robot[0]['tools'])
    assert {'mcp__robot__get_robot_state', 'mcp__robot__move_arm', 'mcp__robot__hold'} <= tools
    builtin = {'Bash', 'Read', 'Write', 'Edit', 'Glob', 'Grep', 'WebFetch', 'WebSearch'}
    assert not tools & builtin, f'built-in tools exposed: {tools & builtin}'


def test_tool_results_carry_robot_feedback(run):
    results = tool_results(run)
    assert len(results) >= 4, results
    state, ready, limited, home = results[0], results[1], results[2], results[3]
    assert len(state['arms']['right']) == 7
    assert ready['outcome'] == 'reached', ready
    assert ready['commands_accepted'] > 10
    # Beyond the elbow limit: the safety controller clamps it; Claude is told so.
    assert limited['outcome'] == 'limited', limited
    ev = [e for e in limited['safety_events']
          if e['joint'] == 'openarm_right_joint4' and e['event'] == 'POSITION_LIMIT']
    assert ev and ev[0]['requested'] < 0 and ev[0]['applied'] == pytest.approx(0.0, abs=1e-3), limited
    assert limited['final_positions'][3] == pytest.approx(0.0, abs=1e-3)
    assert home['outcome'] == 'reached', home
    # The previous move's POSITION_LIMIT must not leak into this one (a small velocity
    # limit at the start of this move itself is possible and fine).
    assert not [e for e in home['safety_events'] if e['event'] == 'POSITION_LIMIT'], \
        'events of the previous move leaked into this one'


def test_trusted_side_unaffected(run):
    assert run['status']['robot-control'] == ['running', 'healthy']
    assert run['query']['controllers']['safety_controller'] == 'active'
    # The agent keeps streaming its last goals after the task: no watchdog safe stop.
    assert run['query']['safety']['safe_stop_latched'] == 'false'
