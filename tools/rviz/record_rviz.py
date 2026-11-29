#!/usr/bin/env python3
# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Record an explanatory demo video: RViz2 (bimanual OpenArm) + step panel.

Runs the real scenario (Application Sandbox -> Dora -> SafetyController -> OpenArm mock),
screen-records RViz2 (Xvfb), timestamps agent steps and safety decisions on the host clock
and composes a 1920x1080 video with a title card, a step/decision panel and an end card.

Needs: Xvfb on $DISPLAY_NUM (default :99, 1920x1080), ffmpeg, Pillow, images
rsb/openarm-{robotics,application,viz}. Usage: record_rviz.py <out_dir>
Set RECOMPOSE=1 to only re-compose from an existing recording in <out_dir>.
"""

import json
import os
import pathlib
import subprocess
import sys
import tempfile
import time

from PIL import Image, ImageDraw, ImageFont

ROOT = pathlib.Path(__file__).resolve().parents[2]
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / 'examples/openarm/openshell_openarm_example/test/e2e'))
from support import sh, Stack  # noqa: E402

OUT = pathlib.Path(sys.argv[1])
OUT.mkdir(parents=True, exist_ok=True)
DISPLAY = os.environ.get('DISPLAY_NUM', ':99')
FONT = '/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc'
W, H = 1920, 1080
PANEL_X = 1180                     # RViz on the left (1180 px), panel on the right
CROP = (520, 100, 1180, 950)       # x, y, w, h of the RViz 3D view in the 1920x1080 screen
FPS = 25

STEPS = [
    ('normal', 'STEP 1  通常の動作',
     ['AI: 両腕を「構え」の姿勢へ', '→ 安全な指令なので そのまま実行']),
    ('limit', 'STEP 2  関節の可動範囲を超える指令',
     ['AI: 右ひじを 可動範囲外 (-1.0 rad) まで', '      曲げようとする',
      '→ 安全コントローラが 限界 (0.0 rad) で止める', '   オレンジ = AI の要求 / 実体 = 実際']),
    ('velocity', 'STEP 3  速すぎる指令',
     ['AI: 左腕を 0.3 秒で 大きく振り上げる', '→ 速度上限 (1 rad/s) に抑えて', '   ゆっくり追従させる',
      '   (その後 構えに戻す)']),
    ('invalid', 'STEP 4  壊れた指令',
     ['AI: 壊れたメッセージを 2 回送る', '   (未知フィールド付き / 値が NaN)', '→ 判定「拒否」: 破棄して直前の姿勢を保持',
      '   ハードウェアには届かない (動かない)']),
    ('stop', 'STEP 5  AI が突然止まる (通信断)',
     ['AI: ホームへ戻る途中で 送信を停止', '→ 0.5 秒で検知して その場で安全停止',
      '   オレンジ = AI の最後の要求 (続きを動こうとする)']),
]
STEP_OF = {'normal': 'normal', 'limit': 'limit', 'velocity': 'velocity', 'invalid': 'invalid',
           'stop_motion': 'stop', 'silence': 'stop', 'done': 'stop'}
DECISION = {
    'ALLOW': ('許可  指令をそのまま実行', (46, 157, 71)),
    'MODIFY': ('修正  安全な値に制限して実行', (47, 111, 214)),
    'REJECT': ('拒否  指令を破棄', (232, 145, 45)),
    'SAFE_STOP': ('安全停止  その場で停止・保持', (214, 58, 47)),
}


def font(size):
    return ImageFont.truetype(FONT, size)


# ------------------------------------------------------------------------- recording
raw = OUT / 'rviz_raw.mp4'
if not (os.environ.get('RECOMPOSE') and (OUT / 'timeline.json').exists()):
    s = Stack(tempfile.mkdtemp(), name='openarm-rviz')
    s.down()
    s.up()
    viz = 'rsb-openarm-rviz-viewer'
    sh(['docker', 'rm', '-f', viz], check=False)
    ctl = s.container('robot-control')
    try:
        # RViz joins the ROS 2 Sandbox (trusted side) network + IPC namespace only.
        sh(['docker', 'run', '-d', '--name', viz, '--network', f'container:{ctl}',
            '--ipc', f'container:{ctl}', '-e', f'DISPLAY={DISPLAY}', '-e', 'LIBGL_ALWAYS_SOFTWARE=1',
            '-v', '/tmp/.X11-unix:/tmp/.X11-unix', '-v', f'{HERE}:/viz:ro',
            'rsb/openarm-viz:jazzy', 'ros2', 'launch', '/viz/viz.launch.py'])
        time.sleep(20)
        rec, script = s.start_recorder(60)
        rec.stdin.write(script)
        rec.stdin.close()
        ff = subprocess.Popen(
            ['ffmpeg', '-loglevel', 'error', '-y', '-f', 'x11grab', '-draw_mouse', '0',
             '-framerate', str(FPS), '-video_size', f'{W}x{H}', '-i', DISPLAY,
             '-c:v', 'libx264', '-preset', 'veryfast', '-pix_fmt', 'yuv420p', str(raw)],
            stdin=subprocess.PIPE)
        t_rec0 = time.time() + 0.2
        time.sleep(2.0)
        s.flag('go')
        seen, phases, done_at = 0, [], None
        end = time.time() + 120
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
        rec.wait(timeout=90)
        safety = [(r['t'] - t_rec0, r['safety']) for r in s.recording() if 'safety' in r]
        (OUT / 'timeline.json').write_text(json.dumps({'phases': phases, 'safety': safety}))
        (OUT / 'agent.jsonl').write_text('\n'.join(json.dumps(e) for e in s.agent_events()))
    finally:
        sh(['docker', 'rm', '-f', viz], check=False)
        s.down()

tl = json.loads((OUT / 'timeline.json').read_text())
phases, safety = tl['phases'], tl['safety']
dur = float(sh(['ffprobe', '-v', 'error', '-show_entries', 'format=duration', '-of', 'csv=p=0',
                str(raw)]).stdout.strip())

# ------------------------------------------------------------------------- timeline
def decision_at(t):  # noqa: E302
    d = 'ALLOW'
    for ts, st in safety:
        if ts > t:
            break
        d = 'SAFE_STOP' if st.get('safe_stop_latched') == 'true' else st.get('decision', 'ALLOW')
    return d


def step_at(t):
    cur = None
    for ts, p in phases:
        if ts <= t:
            cur = STEP_OF.get(p, cur)
    return cur


# Panel state per 0.1 s, merged into segments (decision blips < 0.2 s are smoothed).
samples = []
t = 0.0
while t < dur:
    samples.append((round(t, 2), step_at(t), decision_at(t)))
    t += 0.1
segs = []
for t, st, d in samples:
    if segs and segs[-1][1] == st and segs[-1][2] == d:
        continue
    segs.append([t, st, d])
merged = []
for i, sgm in enumerate(segs):
    nxt = segs[i + 1][0] if i + 1 < len(segs) else dur
    if merged and nxt - sgm[0] < 0.2 and merged[-1][1] == sgm[1]:
        continue
    merged.append(sgm)


# ------------------------------------------------------------------------- drawing
def panel(step, decision):
    img = Image.new('RGB', (W - PANEL_X, H), (24, 28, 36))
    d = ImageDraw.Draw(img)
    d.text((40, 36), 'OpenShell Robot Runtime', font=font(40), fill=(255, 255, 255))
    d.text((40, 92), 'AI エージェント → Dora → 安全コントローラ → OpenArm',
           font=font(24), fill=(170, 180, 195))
    y = 160
    for key, title, lines in STEPS:
        active = key == step
        if active:
            d.rounded_rectangle((24, y - 8, W - PANEL_X - 24, y + 46 + 40 * len(lines)),
                                radius=14, fill=(48, 56, 72))
        d.text((44, y), title, font=font(30 if active else 26),
               fill=(255, 255, 255) if active else (120, 128, 140))
        y += 48
        if active:
            for ln in lines:
                d.text((64, y), ln, font=font(26), fill=(225, 230, 238))
                y += 40
        y += 14
    # decision badge
    label, color = DECISION.get(decision, (decision, (90, 90, 90)))
    by = H - 260
    d.text((40, by - 44), '安全コントローラの判定', font=font(24), fill=(170, 180, 195))
    d.rounded_rectangle((32, by, W - PANEL_X - 32, by + 90), radius=16, fill=color)
    d.text((60, by + 22), label, font=font(38), fill=(255, 255, 255))
    # legend
    ly = H - 130
    d.rectangle((44, ly + 6, 84, ly + 36), fill=(255, 140, 13))
    d.text((100, ly + 2), 'オレンジ半透明 = AI が要求した姿勢', font=font(26), fill=(235, 235, 235))
    d.rectangle((44, ly + 56, 84, ly + 86), fill=(70, 72, 78))
    d.text((100, ly + 52), '実体 = 安全フィルタを通って実際に動いた姿勢', font=font(26),
           fill=(235, 235, 235))
    return img


def card(lines, path):
    img = Image.new('RGB', (W, H), (24, 28, 36))
    d = ImageDraw.Draw(img)
    y = 230
    for text, size, color in lines:
        d.text((140, y), text, font=font(size), fill=color)
        y += int(size * 1.7)
    img.save(path)


frames = OUT / 'panels'
frames.mkdir(exist_ok=True)
concat = []
for i, (t0, st, d) in enumerate(merged):
    t1 = merged[i + 1][0] if i + 1 < len(merged) else dur
    p = frames / f'p{i:03d}.png'
    panel(st, d).save(p)
    concat.append(f"file '{p}'\nduration {max(t1 - t0, 0.04):.3f}")
concat.append(f"file '{frames / f'p{len(merged) - 1:03d}.png'}'")
(OUT / 'panels.txt').write_text('\n'.join(concat) + '\n')

card([('OpenShell Robot Runtime デモ', 64, (255, 255, 255)),
      ('AI エージェントを隔離したまま 実ロボットの安全を守る', 38, (200, 210, 225)),
      ('', 20, (0, 0, 0)),
      ('■ AI エージェント (Application Sandbox, 隔離)', 34, (255, 170, 80)),
      ('      ↓  Dora (許可された指令だけ通す)', 34, (220, 225, 235)),
      ('■ ROS 2 Sandbox: 軌道コントローラ → 安全コントローラ', 34, (120, 200, 255)),
      ('      ↓', 34, (220, 225, 235)),
      ('■ OpenArm 両腕 (今回はモックハードウェア)', 34, (140, 220, 150))],
     OUT / 'intro.png')
ev = {}
for ln in (OUT / 'agent.jsonl').read_text().splitlines() if (OUT / 'agent.jsonl').exists() else []:
    e = json.loads(ln)
    ev[e['event']] = e
lat = ev.get('safe_stop_observed', {}).get('latency_s')
card([('結果', 64, (255, 255, 255)),
      ('STEP 1  通常の指令 → そのまま実行', 36, (140, 220, 150)),
      ('STEP 2  可動範囲外 → 限界で停止 (右ひじ 0.0 rad を維持)', 36, (120, 170, 255)),
      ('STEP 3  速すぎる指令 → 1 rad/s に減速', 36, (120, 170, 255)),
      ('STEP 4  壊れた指令 → 破棄 (ハードウェアに届かない)', 36, (255, 190, 110)),
      (f'STEP 5  AI 停止 → {lat if lat else "<1"} 秒で安全停止・姿勢保持', 36, (255, 120, 110)),
      ('', 20, (0, 0, 0)),
      ('AI 側からは ROS 2 / ハードウェア / 安全設定に直接触れられない', 32, (200, 210, 225))],
     OUT / 'outro.png')

# ------------------------------------------------------------------------- compose
cx, cy, cw, ch = CROP
scene = OUT / 'scene.mp4'
sh(['ffmpeg', '-loglevel', 'error', '-y', '-i', str(raw), '-f', 'concat', '-safe', '0',
    '-i', str(OUT / 'panels.txt'), '-filter_complex',
    f'[0:v]crop={cw}:{ch}:{cx}:{cy},scale={PANEL_X}:-2,pad={PANEL_X}:{H}:0:(oh-ih)/2:color=0xeceef2[l];'
    f'[1:v]fps={FPS},scale={W - PANEL_X}:{H}[r];[l][r]hstack=inputs=2,format=yuv420p[v]',
    '-map', '[v]', '-t', f'{dur:.2f}', '-r', str(FPS), '-c:v', 'libx264', '-preset', 'medium',
    '-crf', '20', str(scene)], timeout=1200)
for name, secs in (('intro', 6), ('outro', 7)):
    sh(['ffmpeg', '-loglevel', 'error', '-y', '-loop', '1', '-i', str(OUT / f'{name}.png'),
        '-t', str(secs), '-r', str(FPS), '-c:v', 'libx264', '-pix_fmt', 'yuv420p',
        str(OUT / f'{name}.mp4')])
(OUT / 'parts.txt').write_text(''.join(f"file '{OUT / n}.mp4'\n" for n in ('intro', 'scene', 'outro')))
final = OUT / 'openarm_bimanual_demo.mp4'
sh(['ffmpeg', '-loglevel', 'error', '-y', '-f', 'concat', '-safe', '0', '-i', str(OUT / 'parts.txt'),
    '-c', 'copy', str(final)])
print(final, f'scene {dur:.1f}s', 'phases:', phases)
