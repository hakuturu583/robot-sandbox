#!/usr/bin/env python3
# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""TEST ONLY: a scripted stand-in for the Claude Messages API.

Lets the Claude Agent SDK node run end to end without credentials: the SDK's bundled
Claude Code CLI is pointed at this server with ANTHROPIC_BASE_URL. Instead of a model,
the server replays a fixed sequence of tool calls (by counting tool results in the
conversation) and records every request so tests can check what Claude would have seen
(tool names, tool results). It does not judge or plan anything.

Scripts (MOCK_SCRIPT):
  joint (default, claude_agent.py): get_robot_state -> right arm ready -> right elbow
      beyond its limit -> home -> get_robot_state.
  pick_place (claude_pick_place.py, MuJoCo scene): pick the red cube with the right arm,
      place it on the red goal, go home, get_scene. Fixed coordinates for the default
      scene - it does not look at the tool results.
"""

import json
import os
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

LOG = os.environ.get('MOCK_LOG', '/results/mock_requests.jsonl')
PORT = int(os.environ.get('MOCK_PORT', '8787'))

SCRIPTS = {}
SCRIPTS['joint'] = [
    ('get_robot_state', {}),
    ('move_arm', {'arm': 'right', 'positions': [1.0, 0, 0, 1.5, 0, 0, 0], 'duration_s': 2.0}),
    ('move_arm', {'arm': 'right', 'positions': [1.0, 0, 0, -0.8, 0, 0, 0], 'duration_s': 2.0}),
    ('move_arm', {'arm': 'right', 'positions': [0, 0, 0, 0, 0, 0, 0], 'duration_s': 2.0}),
    ('get_robot_state', {}),
]
R = 'right'
SCRIPTS['pick_place'] = [
    ('get_scene', {}),
    ('set_gripper', {'arm': R, 'state': 'open'}),
    ('move_gripper_to', {'arm': R, 'x': 0.35, 'y': -0.10, 'z': 0.50}),
    ('move_gripper_to', {'arm': R, 'x': 0.37, 'y': -0.10, 'z': 0.467}),
    ('move_gripper_to', {'arm': R, 'x': 0.45, 'y': -0.10, 'z': 0.447, 'duration_s': 1.2}),
    ('set_gripper', {'arm': R, 'state': 'close'}),
    ('move_gripper_to', {'arm': R, 'x': 0.45, 'y': -0.10, 'z': 0.567, 'duration_s': 1.5}),
    ('get_scene', {}),
    ('move_gripper_to', {'arm': R, 'x': 0.298, 'y': -0.30, 'z': 0.552, 'duration_s': 2.0}),
    ('move_gripper_to', {'arm': R, 'x': 0.298, 'y': -0.30, 'z': 0.452, 'duration_s': 1.2}),
    ('set_gripper', {'arm': R, 'state': 'open'}),
    ('move_gripper_to', {'arm': R, 'x': 0.298, 'y': -0.30, 'z': 0.56, 'duration_s': 1.2}),
    ('move_gripper_to', {'arm': R, 'x': 0.25, 'y': -0.15, 'z': 0.56}),
    ('go_home', {'arm': R}),
    ('get_scene', {}),
]
FINAL = {
    'joint': ('Done. The right arm reached the ready pose; the elbow command beyond its '
              'limit was clamped by the safety controller at 0.0 rad; both arms are home.'),
    'pick_place': 'Done. The red cube is on the red goal; the right arm is home.',
}
SCRIPT = SCRIPTS[os.environ.get('MOCK_SCRIPT', 'joint')]
FINAL_TEXT = FINAL[os.environ.get('MOCK_SCRIPT', 'joint')]


def count_tool_results(messages):
    n = 0
    for m in messages:
        if m.get('role') == 'user' and isinstance(m.get('content'), list):
            n += sum(1 for b in m['content'] if isinstance(b, dict) and b.get('type') == 'tool_result')
    return n


def last_tool_result(messages):
    for m in reversed(messages):
        if m.get('role') == 'user' and isinstance(m.get('content'), list):
            for b in m['content']:
                if isinstance(b, dict) and b.get('type') == 'tool_result':
                    c = b.get('content')
                    if isinstance(c, list):
                        c = ''.join(x.get('text', '') for x in c if isinstance(x, dict))
                    return c
    return None


class Handler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'

    def log_message(self, *a):
        pass

    def _json(self, code, obj):
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header('content-type', 'application/json')
        self.send_header('content-length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        self._json(200, {'data': [], 'has_more': False})

    def do_POST(self):
        req = json.loads(self.rfile.read(int(self.headers.get('content-length') or 0)) or b'{}')
        if not self.path.startswith('/v1/messages') or self.path.endswith('count_tokens'):
            self._json(200, {'input_tokens': 100})
            return
        tools = [t.get('name') for t in req.get('tools') or []]
        robot_tools = {n.split('__')[-1]: n for n in tools if n.startswith('mcp__')}
        messages = req.get('messages') or []
        k = count_tool_results(messages)
        with open(LOG, 'a') as f:
            f.write(json.dumps({'tools': tools, 'k': k, 'model': req.get('model'),
                                'last_tool_result': last_tool_result(messages)}) + '\n')
        if robot_tools and k < len(SCRIPT):
            name, args = SCRIPT[k]
            block = {'type': 'tool_use', 'id': f'toolu_mock_{k}', 'name': robot_tools[name],
                     'input': args}
            stop = 'tool_use'
        else:
            block = {'type': 'text', 'text': FINAL_TEXT if robot_tools else 'ok'}
            stop = 'end_turn'
        msg = {'id': f'msg_mock_{k}', 'type': 'message', 'role': 'assistant',
               'model': req.get('model') or 'mock', 'content': [block], 'stop_reason': stop,
               'stop_sequence': None, 'usage': {'input_tokens': 100, 'output_tokens': 20}}
        if not req.get('stream'):
            self._json(200, msg)
            return
        self.send_response(200)
        self.send_header('content-type', 'text/event-stream')
        self.send_header('cache-control', 'no-cache')
        self.end_headers()

        def ev(name, data):
            self.wfile.write(f'event: {name}\ndata: {json.dumps(data)}\n\n'.encode())

        start = dict(msg, content=[], stop_reason=None)
        ev('message_start', {'type': 'message_start', 'message': start})
        if block['type'] == 'tool_use':
            ev('content_block_start', {'type': 'content_block_start', 'index': 0,
                                       'content_block': dict(block, input={})})
            ev('content_block_delta', {'type': 'content_block_delta', 'index': 0,
                                       'delta': {'type': 'input_json_delta',
                                                 'partial_json': json.dumps(block['input'])}})
        else:
            ev('content_block_start', {'type': 'content_block_start', 'index': 0,
                                       'content_block': {'type': 'text', 'text': ''}})
            ev('content_block_delta', {'type': 'content_block_delta', 'index': 0,
                                       'delta': {'type': 'text_delta', 'text': block['text']}})
        ev('content_block_stop', {'type': 'content_block_stop', 'index': 0})
        ev('message_delta', {'type': 'message_delta',
                             'delta': {'stop_reason': stop, 'stop_sequence': None},
                             'usage': {'output_tokens': 20}})
        ev('message_stop', {'type': 'message_stop'})
        self.wfile.flush()
        self.close_connection = True


if __name__ == '__main__':
    print(f'mock Messages API on 127.0.0.1:{PORT}', file=sys.stderr, flush=True)
    ThreadingHTTPServer(('127.0.0.1', PORT), Handler).serve_forever()
