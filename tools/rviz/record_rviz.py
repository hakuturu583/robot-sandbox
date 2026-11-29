#!/usr/bin/env python3
# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Screen-record RViz2 while the real Dora demo scenario runs, then add captions.

Needs: Xvfb on :99 (1600x900), ffmpeg, images rsb/openarm-{robotics,application,viz}.
Usage: record_rviz.py <out_dir>
"""

import json
import os
import pathlib
import subprocess
import sys
import tempfile
import time

ROOT = pathlib.Path(__file__).resolve().parents[2]
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / 'examples/openarm/openshell_openarm_example/test/e2e'))
from support import sh, Stack  # noqa: E402

OUT = pathlib.Path(sys.argv[1])
OUT.mkdir(parents=True, exist_ok=True)
DISPLAY = os.environ.get('DISPLAY_NUM', ':99')
FONT = '/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc'

PHASE = {
    None: '準備完了: エージェント (Application Sandbox) の開始待ち',
    'normal': 'エージェント → 通常の目標姿勢を Dora で送信',
    'limit': 'エージェント → joint4 を -0.5 rad へ (下限 0.0 rad を超える要求)',
    'invalid': 'エージェント → 不正な指令 (未知フィールド / NaN) を送信',
    'home': 'エージェント → ホーム姿勢へ',
    'silence': 'エージェント → 送信停止 (クラッシュ / 通信断を模擬)',
    'done': 'エージェント停止中: ロボットは安全停止して姿勢を保持',
}
DECISION = {
    'ALLOW': ('ALLOW  指令をそのまま通過', '0x2e9d47'),
    'MODIFY': ('MODIFY  安全な値に制限して通過', '0x2f6fd6'),
    'REJECT': ('REJECT  指令を破棄 (直前の安全な指令を保持)', '0xe8912d'),
    'SAFE_STOP': ('SAFE STOP  停止して姿勢を保持 (ラッチ)', '0xd63a2f'),
}

raw = OUT / 'rviz_raw.mp4'
RECORD = not (os.environ.get('RECOMPOSE') and (OUT / 'timeline.json').exists())
if RECORD:
    s = Stack(tempfile.mkdtemp(), name='openarm-rviz')
    s.down()
    s.up()
    viz = 'rsb-openarm-rviz-viewer'
    sh(['docker', 'rm', '-f', viz], check=False)
    ctl = s.container('robot-control')
try:
    if RECORD:
        # RViz joins the ROS 2 Sandbox (trusted side) network + IPC namespace, never the app's.
        sh(['docker', 'run', '-d', '--name', viz, '--network', f'container:{ctl}',
            '--ipc', f'container:{ctl}', '-e', f'DISPLAY={DISPLAY}', '-e', 'LIBGL_ALWAYS_SOFTWARE=1',
            '-v', '/tmp/.X11-unix:/tmp/.X11-unix', '-v', f'{HERE}:/viz:ro',
            'rsb/openarm-viz:jazzy', 'ros2', 'launch', '/viz/viz.launch.py'])
        time.sleep(15)
        rec, script = s.start_recorder(40)
        rec.stdin.write(script)
        rec.stdin.close()
        raw = OUT / 'rviz_raw.mp4'
        ff = subprocess.Popen(['ffmpeg', '-loglevel', 'error', '-y', '-f', 'x11grab', '-draw_mouse', '0',
                               '-framerate', '25', '-video_size', '1600x900', '-i', DISPLAY,
                               '-c:v', 'libx264', '-preset', 'veryfast', '-pix_fmt', 'yuv420p',
                               str(raw)], stdin=subprocess.PIPE)
        t_rec0 = time.time() + 0.2
        time.sleep(3.0)
        s.flag('go')
        seen, phases = 0, []
        end = time.time() + 90
        done_at = None
        while time.time() < end:
            ev = s.agent_events()
            for e in ev[seen:]:
                if e['event'] == 'phase_start':
                    phases.append((time.time() - t_rec0, e['phase']))
                if e['event'] == 'scenario_complete' and done_at is None:
                    done_at = time.time()
            seen = len(ev)
            if done_at and time.time() - done_at > 4.0:
                break
            time.sleep(0.05)
        ff.communicate(b'q', timeout=30)
        rec.wait(timeout=60)
        safety = [(r['t'] - t_rec0, r['safety']) for r in s.recording() if 'safety' in r]
        (OUT / 'timeline.json').write_text(json.dumps({'phases': phases, 'safety': safety}))
finally:
    if RECORD:
        sh(['docker', 'rm', '-f', viz], check=False)
        s.down()
tl = json.loads((OUT / 'timeline.json').read_text())
phases, safety = tl['phases'], tl['safety']

# ------------------------------------------------------------------ captions
dur = float(sh(['ffprobe', '-v', 'error', '-show_entries', 'format=duration', '-of', 'csv=p=0',
                str(raw)]).stdout.strip())
txt = OUT / 'captions'
txt.mkdir(exist_ok=True)
filters = ['pad=1600:1100:0:140:color=0x1e2228']
n = 0


def text(label, x, y, size, color, start, stop, box=None):
    global n
    f = txt / f'c{n}.txt'
    f.write_text(label)
    n += 1
    en = f"enable='between(t,{start:.2f},{stop:.2f})'"
    if box:
        filters.append(f"drawbox=x={x - 14}:y={y - 12}:w=1544:h={size + 26}:color={box}@1:t=fill:{en}")
    filters.append(f"drawtext=fontfile={FONT}:textfile={f}:x={x}:y={y}:fontsize={size}:"
                   f"fontcolor={color}:{en}")


bounds = [(0.0, None)] + [(t, p) for t, p in phases]
for i, (t0, p) in enumerate(bounds):
    t1 = bounds[i + 1][0] if i + 1 < len(bounds) else dur
    text(PHASE.get(p, p), 28, 22, 34, 'white', t0, t1)
segs = []
for t, st in safety:
    d = 'SAFE_STOP' if st.get('safe_stop_latched') == 'true' else st.get('decision', 'ALLOW')
    ev = st.get('last_event', '')
    if not segs or segs[-1][1] != d:
        segs.append([t, d, ev])
    elif ev not in ('NONE', '', 'LATCHED'):
        segs[-1][2] = ev
segs = [[0.0, segs[0][1], segs[0][2]]] + segs[1:] if segs else []
for i, (t0, d, ev) in enumerate(segs):
    t1 = segs[i + 1][0] if i + 1 < len(segs) else dur
    label, color = DECISION.get(d, (d, '0x888888'))
    extra = f'   ({ev})' if d != 'ALLOW' and ev not in ('NONE', '', 'LATCHED') else ''
    text('SafetyController: ' + label + extra, 42, 84, 30, 'white', max(t0, 0), t1, box=color)
text('実体 = SafetyController 通過後にハードウェアへ書かれた指令    半透明 = JointTrajectoryController の要求',
     28, 1056, 26, 'white', 0, dur, box=None)
(OUT / 'filters.txt').write_text(',\n'.join(filters))
final = OUT / 'openarm_rviz_demo.mp4'
sh(['ffmpeg', '-loglevel', 'error', '-y', '-i', str(raw), '-filter_complex_script',
    str(OUT / 'filters.txt'), '-c:v', 'libx264', '-preset', 'medium', '-crf', '22',
    '-pix_fmt', 'yuv420p', str(final)], timeout=900)
print(final, f'{dur:.1f}s', 'phases:', phases)
