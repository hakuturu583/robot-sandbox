#!/usr/bin/env python3
# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Record a Claude (Agent SDK) pick-and-place run in MuJoCo and render a video.

1. Runs the real stack (default runtime_claude_vision_sim.yaml; runtime_claude_sim.yaml also
   works) and records the trusted-side state with scene_recorder.py (joint states, object
   poses, safety decision) plus the application's log (Claude's messages, tool calls).
2. Replays the recording in MuJoCo offscreen and composes 1920x1080 frames: the scene on the
   left, the cubes' distance to their goals and the safety decision below, and on the right
   the head camera now, the last image Claude requested (highlighted when new, then "N s
   ago"), Claude's latest message and its tool calls.

Images Claude requested are copied from the application container (RSB_CAMERA_DIR); if they
are missing they are re-rendered from the recorded state (marked in the video).

Needs: docker, the images of the runtime config, ANTHROPIC_API_KEY, ffmpeg, Python
mujoco==3.15.0 + Pillow + PyYAML, a checkout of enactic/openarm_mujoco ($OPENARM_MUJOCO_DIR),
an offscreen GL (MUJOCO_GL=egl) and a CJK font ($RSB_FONT / $RSB_FONT_BOLD, default Noto
Sans CJK).

Usage: record_claude.py <out_dir> [runtime.yaml]
  RERENDER=1      compose only (from <out_dir>/recording.jsonl, events.json)
  RANGE=a,b       compose only seconds a..b of the run (layout checks)
"""

import bisect
import datetime
import json
import os
import pathlib
import subprocess
import sys
import textwrap
import time

import yaml

ROOT = pathlib.Path(__file__).resolve().parents[2]
PKG = ROOT / 'examples/openarm/openshell_openarm_example'
CLI = ROOT / 'openshell-robot/target/debug/openshell-robot'
CONF = pathlib.Path(sys.argv[2]).resolve() if len(sys.argv) > 2 else \
    PKG / 'config/runtime_claude_vision_sim.yaml'
PROJECT = 'rsb-' + yaml.safe_load(CONF.read_text())['name']
OUT = pathlib.Path(sys.argv[1]).resolve()
OUT.mkdir(parents=True, exist_ok=True)
FONT = os.environ.get('RSB_FONT', '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
FONT_B = os.environ.get('RSB_FONT_BOLD', '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc')
W, H, VW, VH = 1920, 1080, 1200, 900
FPS = 25


def sh(cmd, **kw):
    return subprocess.run(cmd, check=True, text=True, capture_output=True, **kw)


def app_events():
    logs = subprocess.run(['docker', 'logs', '-t', f'{PROJECT}-application-1'],
                          capture_output=True, text=True)
    events = []
    for line in (logs.stdout + logs.stderr).splitlines():
        if 'stdout app: {' not in line:
            continue
        ts = datetime.datetime.fromisoformat(line.split(' ', 1)[0].replace('Z', '+00:00'))
        ev = json.loads(line.split('stdout app: ', 1)[1])
        ev['wall'] = ts.timestamp()
        events.append(ev)
    return events


def record():
    subprocess.run([str(CLI), 'down', str(CONF)], capture_output=True)
    sh([str(CLI), 'up', str(CONF)], timeout=600)
    ctrl = f'{PROJECT}-robot-control-1'
    try:
        src = (ROOT / 'tools/sim_video/scene_recorder.py').read_text().replace(
            'while time.time() < end:',
            "import os\nwhile time.time() < end and not os.path.exists('/tmp/stop_rec'):")
        rec = subprocess.Popen(['docker', 'exec', '-i', ctrl, '/opt/rsb/entrypoint.sh',
                                'python3', '-', '/tmp/video.jsonl', '900'],
                               stdin=subprocess.PIPE, text=True)
        rec.stdin.write(src)
        rec.stdin.close()
        end = time.time() + 840
        while time.time() < end:
            if any(e['event'] in ('agent_done', 'error') for e in app_events()):
                time.sleep(3.0)
                break
            time.sleep(2.0)
        sh(['docker', 'exec', ctrl, 'touch', '/tmp/stop_rec'])
        rec.wait(timeout=60)
        (OUT / 'recording.jsonl').write_text(
            sh(['docker', 'exec', ctrl, 'cat', '/tmp/video.jsonl']).stdout)
        (OUT / 'events.json').write_text(json.dumps(app_events(), indent=1))
        subprocess.run(['rm', '-rf', str(OUT / 'camera')])
        (OUT / 'camera').mkdir(exist_ok=True)   # /tmp is a tmpfs: docker cp cannot read it
        subprocess.run(f'docker exec {PROJECT}-application-1 tar -C /tmp/rsb_camera -cf - . '
                       f'| tar -x -C {OUT / "camera"}', shell=True)
    finally:
        subprocess.run([str(CLI), 'down', str(CONF)], capture_output=True)


DECISION = {
    'ALLOW': ('許可', 'そのまま実行', (46, 157, 71)),
    'MODIFY': ('修正', '安全な値に制限して実行', (47, 111, 214)),
    'REJECT': ('拒否', '指令を破棄', (232, 145, 45)),
    'SAFE_STOP': ('安全停止', 'その場で停止・保持', (214, 58, 47)),
}
EVENT_JA = {
    'VELOCITY_LIMIT': '速度制限', 'POSITION_LIMIT': '可動範囲制限', 'EFFORT_LIMIT': '力制限',
    'ACCELERATION_LIMIT': '加速度制限', 'JERK_LIMIT': '躍度制限', 'WATCHDOG': '指令途絶',
    'STALE_COMMAND': '古い指令', 'INVALID_COMMAND': '不正な指令', 'CYCLE_OVERRUN': '周期超過',
}
GOALS = {'red_cube': (0.30, -0.30), 'blue_cube': (0.30, 0.30)}
BG = (24, 26, 32)


def series(rec, key):
    items = [(r['t'], r) for r in rec if key in r]
    return [t for t, _ in items], [v for _, v in items]


def at(ts, vs, t):
    i = bisect.bisect_right(ts, t) - 1
    return vs[max(i, 0)] if vs else None


def fmt_call(e):
    name = e['name'].split('__')[-1]
    a = e.get('input', {})
    if name == 'move_gripper_to':
        return f"move_gripper_to({a['arm']}, {a['x']:.3f}, {a['y']:.3f}, {a['z']:.3f})"
    if name == 'set_gripper':
        return f"set_gripper({a['arm']}, {a['state']})"
    if name == 'go_home':
        return f"go_home({a['arm']})"
    if name == 'pixel_to_table':
        return f"pixel_to_table({a['u']:.0f}, {a['v']:.0f})"
    if name == 'get_camera_image':
        return 'get_camera_image()  [画像]'
    return f'{name}()'


def compose():
    import mujoco
    from PIL import Image, ImageDraw, ImageFont

    rec = [json.loads(ln) for ln in (OUT / 'recording.jsonl').read_text().splitlines() if ln]
    events = json.loads((OUT / 'events.json').read_text())
    f = {s: ImageFont.truetype(FONT, s) for s in (18, 20, 22, 24, 28, 30, 34, 40, 56)}
    fb = {s: ImageFont.truetype(FONT_B, s) for s in (24, 28, 34, 40, 56)}

    v2 = pathlib.Path(os.environ['OPENARM_MUJOCO_DIR']) / 'v2'
    scene = OUT / 'scene.xml'
    scene.write_text((PKG / 'sim/openarm_pick_place.xml.in').read_text()
                     .replace('@OPENARM_MUJOCO_V2@', str(v2)))
    m = mujoco.MjModel.from_xml_path(str(scene))
    m.vis.global_.offwidth, m.vis.global_.offheight = 1280, VH
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    renderer = mujoco.Renderer(m, VH, VW)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = [0.36, 0.0, 0.46]
    cam.azimuth, cam.elevation, cam.distance = 155, -32, 1.25
    qadr = {m.joint(i).name: m.joint(i).qposadr[0] for i in range(m.njnt) if m.joint(i).name}
    js_t, js_v = series(rec, 'js')
    ob_t, ob_v = series(rec, 'obj')
    sf_t, sf_v = series(rec, 'safety')

    task = next(e for e in events if e['event'] == 'task')
    result = next((e for e in events if e['event'] == 'result'), None)
    start = task['wall'] - 0.5
    end = min(next(e['wall'] for e in events if e['event'] == 'agent_done') + 2.0, js_t[-1])
    if os.environ.get('RANGE'):          # debug: compose only seconds a..b of the run
        a, b = (float(x) for x in os.environ['RANGE'].split(','))
        start, end = start + a, start + b
    calls = [e for e in events if e['event'] == 'tool_call']
    tools = [e for e in events if e['event'] == 'tool']
    says = [e for e in events if e['event'] == 'claude']
    shots = [(e['wall'], e['result']['index']) for e in events
             if e['event'] == 'tool' and e['name'] == 'get_camera_image']
    thumbs = {}

    CW, CH = 512, 288                     # camera views in the panel (16:9)
    head = mujoco.Renderer(m, CH, CW)
    shot_wall = {i: w for w, i in shots}
    replayed = set()

    def set_state(t):
        q = (at(js_t, js_v, t) or {}).get('js', {})
        for name, val in q.items():
            if name in qadr:
                d.qpos[qadr[name]] = val
                if name.endswith('finger_joint1'):
                    d.qpos[qadr[name.replace('joint1', 'joint2')]] = val
        objs = (at(ob_t, ob_v, t) or {}).get('obj', {})
        for name, pose in objs.items():
            adr = m.jnt_qposadr[m.body(name).jntadr[0]]
            d.qpos[adr:adr + 7] = pose
        mujoco.mj_forward(m, d)
        return objs

    def thumb(idx):
        """The image Claude got; if it was not saved, the head camera re-rendered from the
        recorded state at the time of the call."""
        if idx not in thumbs:
            p = OUT / 'camera' / f'{idx:03d}.png'
            if p.exists():
                im = Image.open(p).convert('RGB')
            else:
                set_state(shot_wall[idx])
                head.update_scene(d, camera='camera_head_left')
                im = Image.fromarray(head.render())
                replayed.add(idx)
            thumbs[idx] = im.resize((CW, CH))
        return thumbs[idx]

    def outcome(c):   # the tool result logged right after this call (same tool name)
        short = c['name'].split('__')[-1]
        for e in tools:
            if e['wall'] >= c['wall'] and e['name'] == short:
                r = e.get('result') or {}
                if not isinstance(r, dict):
                    return None
                if 'point' in r:
                    return '→ ({:.3f}, {:.3f})'.format(*r['point'][:2])
                return r.get('outcome')
        return None

    out = OUT / 'claude_pick_place.mp4'
    ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
                           '-s', f'{W}x{H}', '-r', str(FPS), '-i', '-', '-c:v', 'libx264',
                           '-pix_fmt', 'yuv420p', '-crf', '22', str(out)], stdin=subprocess.PIPE)

    def emit(img, count=1):
        b = img.tobytes()
        for _ in range(count):
            ff.stdin.write(b)

    def wrap(dr, text, font, width):
        lines = []
        for para in text.split('\n'):
            cur = ''
            for word in para.split(' '):
                cand = (cur + ' ' + word).strip()
                if dr.textlength(cand, font=font) <= width:
                    cur = cand
                else:
                    lines.append(cur)
                    cur = word
            lines.append(cur)
        return lines

    def fit(dr, text, fonts, width):
        """Largest font in which text fits width; else the smallest, truncated with an ellipsis."""
        for fo in fonts:
            if dr.textlength(text, font=fo) <= width:
                return text, fo
        fo = fonts[-1]
        while text and dr.textlength(text + '…', font=fo) > width:
            text = text[:-1]
        return text + '…', fo

    def card(lines):
        img = Image.new('RGB', (W, H), BG)
        dr = ImageDraw.Draw(img)
        y = 200
        for text, font, color in lines:
            dr.text((140, y), text, font=font, fill=color)
            y += int(font.size * 1.8)
        return img

    vision = bool(shots)
    emit(card([('Claude がカメラ画像だけを見て両腕でピック&プレース' if vision else
                'Claude が両腕ロボットでピック&プレース', fb[56], (255, 255, 255)),
               ('Claude Agent SDK  +  OpenShell Robot Runtime  +  MuJoCo', f[40], (190, 200, 220)),
               (f"モデル: {task.get('model')}", f[34], (210, 210, 210)),
               ('タスク (Claude への指示):', f[34], (210, 210, 210)),
               *[('  ' + ln, f[28], (255, 200, 120)) for ln in
                 wrap(ImageDraw.Draw(Image.new('RGB', (1, 1))), task['task'], f[28], W - 320)],
               ('物体の位置 (シミュレータの真値) は Claude には渡さない。見えるのはロボットの頭部カメラの画像だけ。' if vision else
                'Claude は隔離された Application Sandbox で動き、使えるのはロボット用のツールだけ。', f[28],
                (190, 190, 190)),
               ('すべての指令は信頼側の安全コントローラ (ros2_control) を通ってから MuJoCo へ届く。', f[28],
                (190, 190, 190))]), FPS * 6)

    PX = VW + 24          # right panel x
    PW = W - PX - 24
    t = start
    while t <= end:
        seen = [i for w, i in shots if w <= t]
        cur_thumb = thumb(seen[-1]) if seen else None
        q = (at(js_t, js_v, t) or {}).get('js', {})
        for name, val in q.items():
            if name in qadr:
                d.qpos[qadr[name]] = val
                if name.endswith('finger_joint1'):
                    d.qpos[qadr[name.replace('joint1', 'joint2')]] = val
        objs = (at(ob_t, ob_v, t) or {}).get('obj', {})
        for name, pose in objs.items():
            adr = m.jnt_qposadr[m.body(name).jntadr[0]]
            d.qpos[adr:adr + 7] = pose
        mujoco.mj_forward(m, d)
        renderer.update_scene(d, camera=cam)
        head.update_scene(d, camera='camera_head_left')
        live = Image.fromarray(head.render())
        img = Image.new('RGB', (W, H), BG)
        img.paste(Image.fromarray(renderer.render()), (0, 0))
        dr = ImageDraw.Draw(img)
        dr.rectangle((0, 0, VW, 44), fill=BG)
        dr.text((16, 6), 'MuJoCo 物理シミュレーション  (OpenArm v2.0 両腕)', font=f[24], fill=(235, 235, 235))
        dr.text((VW - 220, 6), f'経過 {t - start:6.1f} s', font=f[24], fill=(170, 170, 180))

        # bottom: cubes + safety decision
        y0 = VH + 16
        for i, (obj, label, col) in enumerate((('red_cube', '赤キューブ → 赤ゴール (右腕)', (230, 80, 65)),
                                              ('blue_cube', '青キューブ → 青ゴール (左腕)', (80, 130, 235)))):
            x = 24 + i * 400
            dr.rounded_rectangle((x, y0, x + 380, y0 + 140), 12, outline=col, width=3)
            dr.text((x + 14, y0 + 10), label, font=f[22], fill=col)
            p = objs.get(obj)
            if p:
                dist = ((p[0] - GOALS[obj][0]) ** 2 + (p[1] - GOALS[obj][1]) ** 2) ** 0.5
                ok = dist <= 0.045 and p[2] < 0.44
                dr.text((x + 14, y0 + 50), f'ゴールまで {dist * 100:5.1f} cm', font=fb[34],
                        fill=(120, 220, 130) if ok else 'white')
                if ok:
                    dr.text((x + 14, y0 + 100), 'ゴール内', font=f[22], fill=(120, 220, 130))
        sf = at(sf_t, sf_v, t) or {}
        dec = 'SAFE_STOP' if sf.get('latched') else sf.get('safety', 'ALLOW')
        name, desc, col = DECISION.get(dec, (dec, '', (90, 90, 90)))
        bx0, bx1 = 830, VW - 24                      # badge (must stay left of the panel)
        dr.text((bx0 + 4, y0), '安全コントローラの判定', font=f[22], fill=(180, 180, 190))
        dr.rounded_rectangle((bx0, y0 + 32, bx1, y0 + 140), 14, fill=col)
        inner = bx1 - bx0 - 32
        nf = fit(dr, name, [fb[40], fb[34], fb[28], fb[24]], inner)
        dr.text((bx0 + 16, y0 + 34), nf[0], font=nf[1], fill='white')
        df = fit(dr, desc, [f[22], f[20], f[18]], inner)
        dr.text((bx0 + 16, y0 + 84), df[0], font=df[1], fill='white')
        ev = []
        for e in (sf.get('events') or []):
            if e != 'LATCHED' and EVENT_JA.get(e, e) not in ev:
                ev.append(EVENT_JA.get(e, e))
        if ev:
            et = fit(dr, '発生: ' + '、'.join(ev), [f[18]], inner)
            dr.text((bx0 + 16, y0 + 110), et[0], font=et[1], fill=(255, 235, 200))

        # right panel: Claude
        dr.rectangle((VW, 0, W, H), fill=(32, 34, 42))
        dr.text((PX, 14), 'Claude', font=fb[40], fill=(232, 150, 100))
        dr.text((PX + 150, 28), str(task.get('model')), font=f[22], fill=(170, 170, 180))
        def label(y, text, sub=None, sub_col=(170, 170, 180)):
            dr.text((PX, y), text, font=f[20], fill=(200, 200, 210))
            if sub:
                dr.text((PX + 8 + dr.textlength(text, font=f[20]), y), sub, font=f[20], fill=sub_col)

        # live head camera (what the robot sees right now; Claude does not get this stream)
        label(72, '頭部カメラ (いま)', '— Claude には常時は届かない')
        img.paste(live, (PX, 102))
        # the last image Claude actually requested
        y1 = 102 + CH + 16
        if cur_thumb is not None:
            w_shot = shot_wall[seen[-1]]
            age = t - w_shot
            fresh = age < 1.5
            label(y1, f'Claude が最後に見た画像 ({len(seen)} 枚目)',
                  'いま取得' if fresh else f'{age:.0f} 秒前に取得',
                  (255, 170, 60) if fresh else (170, 170, 180))
            img.paste(cur_thumb, (PX, y1 + 34))
            if fresh:
                dr.rectangle((PX - 5, y1 + 29, PX + CW + 5, y1 + 34 + CH + 5), outline=(255, 160, 40), width=5)
                dr.rounded_rectangle((PX + CW - 84, y1 + 42, PX + CW - 10, y1 + 74), 8, fill=(255, 160, 40))
                dr.text((PX + CW - 74, y1 + 44), 'NEW', font=fb[24], fill='white')
            if seen[-1] in replayed:
                note = '※ 記録した状態から再描画'
                nw = dr.textlength(note, font=f[18])
                dr.rectangle((PX, y1 + 34 + CH - 30, PX + nw + 16, y1 + 34 + CH), fill=(0, 0, 0))
                dr.text((PX + 8, y1 + 34 + CH - 28), note, font=f[18], fill=(255, 255, 255))
        else:
            label(y1, 'Claude が最後に見た画像', 'まだなし')
            dr.rectangle((PX, y1 + 34, PX + CW, y1 + 34 + CH), outline=(70, 70, 80), width=2)
        TH = y1 + 34 + CH + 4 - 104   # keeps the layout below in place
        y = 104 + TH + 14
        dr.text((PX, y), 'Claude の発言', font=f[20], fill=(170, 170, 180))
        y += 30
        said = [s for s in says if s['wall'] <= t]
        if said:
            txt = said[-1]['text'].split('\n\n')[0]
            for ln in wrap(dr, txt, f[20], PW)[:3]:
                dr.text((PX, y), ln, font=f[20], fill=(240, 240, 240))
                y += 28
        y = max(y + 8, 104 + TH + 14 + 30 + 3 * 28 + 8)
        done_calls = [c for c in calls if c['wall'] <= t]
        dr.text((PX, y), f'ツール呼び出し  ({len(done_calls)} 回)', font=f[22], fill=(170, 170, 180))
        y += 38
        for c in done_calls[-((H - y - 50) // 31):]:
            o = outcome(c)
            dr.text((PX, y), fmt_call(c), font=f[20], fill=(210, 225, 255))
            if o:
                dr.text((PX + PW - dr.textlength(o, font=f[18]), y + 2), o, font=f[18],
                        fill=(120, 220, 130) if o in ('reached', 'opened', 'closed') else (240, 170, 90))
            y += 31
        emit(img)
        t += 1.0 / FPS

    objs = (at(ob_t, ob_v, end) or {}).get('obj', {})
    lines = [('結果', fb[56], (255, 255, 255))]
    for obj, label in (('red_cube', '赤キューブ (右腕)'), ('blue_cube', '青キューブ (左腕)')):
        p = objs.get(obj)
        if p:
            dist = ((p[0] - GOALS[obj][0]) ** 2 + (p[1] - GOALS[obj][1]) ** 2) ** 0.5
            lines.append((f'{label}: ゴール中心から {dist * 1000:.0f} mm  '
                          f'({"ゴール内" if dist <= 0.045 else "ゴール外"}, 半径 45 mm)', f[40], (220, 220, 220)))
    if result:
        lines.append((f"ターン数 {result.get('turns')}   API 料金 ${result.get('cost_usd', 0):.2f}   "
                      f"所要 {end - start:.0f} s", f[34], (200, 200, 200)))
    lines.append(('Claude はツールの結果とシーンの観測を見ながら、自分で計画・確認・やり直しをする。', f[30],
                  (190, 190, 190)))
    emit(card(lines), FPS * 6)

    ff.stdin.close()
    ff.wait()
    print(out)


if __name__ == '__main__':
    if not os.environ.get('RERENDER'):
        t0 = time.time()
        record()
        print(f'recorded in {time.time() - t0:.0f} s', flush=True)
    compose()
