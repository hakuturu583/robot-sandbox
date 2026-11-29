#!/usr/bin/env python3
# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Run the OpenArm demo scenario in containers and record everything needed for a video:
hardware command values, references (JTC output), joint states, safety status (trusted side),
agent events (application side) and the rendered URDF. Usage: record_demo.py <out_dir>"""

import json
import pathlib
import sys
import tempfile
import time

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'examples/openarm/openshell_openarm_example/test/e2e'))
from support import Stack  # noqa: E402

out = pathlib.Path(sys.argv[1])
out.mkdir(parents=True, exist_ok=True)
s = Stack(tempfile.mkdtemp(), name='openarm-demo')
s.down()
s.up()
try:
    urdf = s.ros('xacro', '/opt/rsb/ws/install/openshell_openarm_example/share/'
                 'openshell_openarm_example/description/openarm_wrapper.urdf.xacro').stdout
    (out / 'openarm.urdf').write_text(urdf)
    rec, script = s.start_recorder(28)
    rec.stdin.write(script)
    rec.stdin.close()
    time.sleep(3.0)
    s.flag('go')
    s.wait_event('scenario_complete', timeout=90)
    rec.wait(timeout=60)
    (out / 'recording.jsonl').write_text('\n'.join(json.dumps(r) for r in s.recording()))
    (out / 'agent.jsonl').write_text('\n'.join(json.dumps(e) for e in s.agent_events()))
    (out / 'status.txt').write_text(s.compose('ps').stdout)
finally:
    s.down()
print(out)
