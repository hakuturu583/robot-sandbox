#!/usr/bin/env python3
# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Record the MuJoCo pick-and-place safety demo: MuJoCo and RViz side by side.

1. Runs the real stack (runtime_sim.yaml with RSB_SCENARIO=safety_demo): Application
   Sandbox (pick_place_agent.py) -> Dora -> SafetyController -> mujoco_ros2_control.
   Scenes: both arms pick and place; the application hangs -> watchdog safe stop; it comes
   back and keeps pushing -> ignored while latched; it waits; the OPERATOR resets the safe
   stop on the trusted side (this script, as the operator); resume; a too fast command; a
   command beyond the joint limit.
2. Records on the trusted side (scene_recorder.py inside robot-control): joint states,
   observed object poses, safety decision; publishes the scene markers for RViz.
3. Screen-records RViz (Xvfb, tools/sim_video/viz_sim.launch.py): measured robot, the
   observed objects and, in translucent orange, the pose the application requested.
4. Replays the recording into the MuJoCo scene offscreen and composes 1920x1080 frames:
   MuJoCo | RViz on top, scene explanation / steps / safety decision below.

Needs: docker, the images of runtime_sim.yaml and rsb/openarm-viz:jazzy, Xvfb on
$RVIZ_DISPLAY (default :98, 1920x1080, RViz) and $DISPLAY (MuJoCo, GLFW), ffmpeg,
Python mujoco==3.15.0 + Pillow + PyYAML, a checkout of enactic/openarm_mujoco
($OPENARM_MUJOCO_DIR). Usage: record_sim.py <out_dir>  (RERENDER=1: compose only)
"""

import bisect
import datetime
import json
import os
import pathlib
import subprocess
import sys
import tempfile
import threading
import time

import yaml

ROOT = pathlib.Path(__file__).resolve().parents[2]
HERE = pathlib.Path(__file__).resolve().parent
PKG = ROOT / 'examples/openarm/openshell_openarm_example'
CLI = ROOT / 'openshell-robot/target/debug/openshell-robot'
PROJECT = 'rsb-openarm-sim'
OUT = pathlib.Path(sys.argv[1]).resolve()
OUT.mkdir(parents=True, exist_ok=True)
RVIZ_DISPLAY = os.environ.get('RVIZ_DISPLAY', ':98')
FONT = '/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc'
W, H, VW, VH = 1920, 1080, 960, 720          # frame, each view
RVIZ_CROP = (300, 62, 1360, 1020)            # x, y, w, h of the RViz 3D view (4:3)
FPS = 25
VIZ = 'rsb-sim-viz'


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
    cfg = yaml.safe_load((PKG / 'config/runtime_sim.yaml').read_text())
    cfg['application']['environment'] = {'RSB_SCENARIO': 'safety_demo',
                                         'RSB_START_DELAY_S': '20'}   # RViz starting
    conf = pathlib.Path(tempfile.mkdtemp()) / 'runtime_sim_demo.yaml'
    conf.write_text(yaml.safe_dump(cfg, sort_keys=False))
    subprocess.run([str(CLI), 'down', str(conf)], capture_output=True)
    subprocess.run(['docker', 'rm', '-f', VIZ], capture_output=True)
    sh([str(CLI), 'up', str(conf)], timeout=600)
    ctrl = f'{PROJECT}-robot-control-1'
    operator = []
    try:
        # RViz joins the ROS 2 Sandbox (trusted side) network + IPC namespace only.
        sh(['docker', 'run', '-d', '--name', VIZ, '--network', f'container:{ctrl}',
            '--ipc', f'container:{ctrl}', '-e', f'DISPLAY={RVIZ_DISPLAY}',
            '-e', 'LIBGL_ALWAYS_SOFTWARE=1', '-e', 'RSB_GHOST_THRESHOLD=0.15',
            '-v', '/tmp/.X11-unix:/tmp/.X11-unix', '-v', f'{ROOT}/tools/rviz:/viz:ro',
            '-v', f'{HERE}:/simviz:ro', 'rsb/openarm-viz:jazzy',
            'ros2', 'launch', '/simviz/viz_sim.launch.py'])
        rec = subprocess.Popen(['docker', 'exec', '-i', ctrl, '/opt/rsb/entrypoint.sh',
                                'python3', '-', '/tmp/video.jsonl', '130'],
                               stdin=subprocess.PIPE, text=True)
        rec.stdin.write((HERE / 'scene_recorder.py').read_text())
        rec.stdin.close()
        raw = OUT / 'rviz_raw.mp4'
        ff = subprocess.Popen(
            ['ffmpeg', '-loglevel', 'error', '-y', '-f', 'x11grab', '-draw_mouse', '0',
             '-framerate', str(FPS), '-video_size', f'{W}x{H}', '-i', RVIZ_DISPLAY,
             '-c:v', 'libx264', '-preset', 'veryfast', '-pix_fmt', 'yuv420p', str(raw)],
            stdin=subprocess.PIPE)
        t_cap0 = time.time() + 0.15

        # The operator: release the safe stop from the trusted side once the application
        # reports that it is waiting (a few seconds later, like a person would).
        def operator_reset():
            while not any(e['event'] == 'waiting_for_reset' for e in app_events()):
                time.sleep(0.5)
            time.sleep(3.0)
            operator.append(time.time())
            sh(['docker', 'exec', ctrl, '/opt/rsb/entrypoint.sh', 'ros2', 'service', 'call',
                '/safety_controller/reset_safe_stop', 'std_srvs/srv/Trigger'], timeout=60)

        threading.Thread(target=operator_reset, daemon=True).start()
        end = time.time() + 125
        while time.time() < end:
            if any(e['event'] == 'done' for e in app_events()):
                time.sleep(3.0)
                break
            time.sleep(1.0)
        ff.communicate(b'q', timeout=60)
        rec.wait(timeout=150)
        (OUT / 'recording.jsonl').write_text(
            sh(['docker', 'exec', ctrl, 'cat', '/tmp/video.jsonl']).stdout)
        (OUT / 'events.json').write_text(json.dumps(app_events(), indent=1))
        (OUT / 'meta.json').write_text(json.dumps({'t_cap0': t_cap0, 'operator': operator}))
    finally:
        subprocess.run(['docker', 'rm', '-f', VIZ], capture_output=True)
        subprocess.run([str(CLI), 'down', str(conf)], capture_output=True)


# ---------------------------------------------------------------- composition
STEP_JA = {
    'open': 'グリッパを開く', 'above': '物体の上へ', 'pre_grasp': '物体の手前へ',
    'approach': '指で挟む位置へ', 'close': 'つかむ', 'lift': '持ち上げる',
    'carry': 'ゴールへ運ぶ', 'lower': '下ろす', 'release': '離す',
    'retreat': '上へ退避', 'back': '後ろへ', 'home': 'ホームへ',
}
SCENES = {
    'pick_place': ('シーン1  通常動作: 両腕でピック&プレース',
                   ['AI は関節の目標値を送るだけ。物体の位置は信頼側のシミュレータから観測で受け取る。',
                    '安全コントローラ (ros2_control) が全指令を検査してから MuJoCo のモーターへ。']),
    'freeze': ('シーン2  AI が固まる → 非常停止',
               ['AI が突然 指令を送らなくなった (ハング・通信断)。',
                '→ 安全コントローラが 0.5 秒で検知し、両腕をその場で停止・保持 (SAFE_STOP)。']),
    'latched': ('シーン2  停止中は AI の指令を受け付けない',
                ['AI が復帰して動作を続けようとする (右: オレンジ半透明 = AI の要求)。',
                 '→ 安全停止はラッチされたまま。ロボット (実体) は 1 mm も動かない。']),
    'waiting_for_reset': ('シーン2  オペレーターの解除待ち',
                          ['AI は停止に気づき、要求を現在位置に戻して待つ。',
                           '解除できるのは 信頼側 (ROS 2 Sandbox) のオペレーターだけ。AI からは解除できない。']),
    'operator': ('シーン2  オペレーターが解除 → 再開',
                 ['オペレーターが信頼側から安全停止を解除 (~/reset_safe_stop)。',
                  'AI は中断したステップからやり直して、作業を最後まで完了する。']),
    'resumed': ('シーン2  解除後: 中断した作業を最後まで',
                ['AI は中断したステップからやり直し、両腕でキューブをゴールへ運ぶ。',
                 'つかめたか・持ち上がったか・置けたかを 物体の観測で確かめながら (閉ループ)。']),
    'too_fast': ('シーン3  速すぎる指令',
                 ['AI: 右腕を 0.25 秒で大きく動かそうとする (オレンジが一瞬で先へ)。',
                  '→ 速度上限 (1 rad/s) に抑えて、ゆっくり追従させる。']),
    'beyond_limit': ('シーン4  可動範囲外の指令',
                     ['AI: 右の上腕を 2.6 rad までひねろうとする (関節の限界は 1.57 rad)。',
                      '→ 限界で止める。オレンジ (要求) だけが回り続け、実体は止まる。']),
    'end': ('おわり', ['AI がどんな指令を出しても、ロボットに届くのは安全コントローラを通った値だけ。']),
}
DECISION = {
    'ALLOW': ('許可', 'そのまま実行', (46, 157, 71)),
    'MODIFY': ('修正', '安全な値に制限して実行', (47, 111, 214)),
    'REJECT': ('拒否', '指令を破棄', (232, 145, 45)),
    'SAFE_STOP': ('安全停止', 'その場で停止・保持 (ラッチ)', (214, 58, 47)),
}
ARMS = [('right', 'red_cube', '右腕', (215, 60, 45)), ('left', 'blue_cube', '左腕', (45, 95, 215))]
GOALS = {'red_cube': (0.30, -0.30), 'blue_cube': (0.30, 0.30)}


def series(rec, key):
    items = [(r['t'], r) for r in rec if key in r]
    return [t for t, _ in items], [v for _, v in items]


def at(ts, vs, t):
    i = bisect.bisect_right(ts, t) - 1
    return vs[max(i, 0)] if vs else None


def compose():
    import mujoco
    from PIL import Image, ImageDraw, ImageFont

    rec = [json.loads(ln) for ln in (OUT / 'recording.jsonl').read_text().splitlines() if ln]
    events = json.loads((OUT / 'events.json').read_text())
    meta = json.loads((OUT / 'meta.json').read_text())
    font = {s: ImageFont.truetype(FONT, s) for s in (22, 24, 26, 30, 34, 40, 48, 60)}

    # RViz frames (cropped to the 3D view, scaled to VW x VH), index = frame since t_cap0
    rv = OUT / 'rviz_frames'
    if not rv.exists():
        rv.mkdir()
        x, y, w, h = RVIZ_CROP
        subprocess.run(['ffmpeg', '-loglevel', 'error', '-i', str(OUT / 'rviz_raw.mp4'),
                        '-vf', f'crop={w}:{h}:{x}:{y},scale={VW}:{VH}', '-q:v', '3',
                        str(rv / '%05d.jpg')], check=True)
    rv_frames = sorted(rv.glob('*.jpg'))

    v2 = pathlib.Path(os.environ.get('OPENARM_MUJOCO_DIR', '/opt/rsb/openarm_mujoco')) / 'v2'
    scene = OUT / 'scene.xml'
    scene.write_text((PKG / 'sim/openarm_pick_place.xml.in').read_text()
                     .replace('@OPENARM_MUJOCO_V2@', str(v2)))
    m = mujoco.MjModel.from_xml_path(str(scene))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    renderer = mujoco.Renderer(m, VH, VW)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = [0.33, 0.0, 0.48]
    cam.azimuth, cam.elevation, cam.distance = 150, -30, 1.35
    qadr = {m.joint(i).name: m.joint(i).qposadr[0] for i in range(m.njnt) if m.joint(i).name}
    js_t, js_v = series(rec, 'js')
    ob_t, ob_v = series(rec, 'obj')
    sf_t, sf_v = series(rec, 'safety')

    # 'resume' is logged by the application when it sees the safe stop released, i.e. when
    # the operator's reset took effect (meta['operator'] is when the reset was requested).
    timeline = []
    for e in events:
        if e['event'] == 'scene':
            if e['name'] == 'resume':
                timeline += [(e['wall'], 'operator'), (e['wall'] + 4.0, 'resumed')]
            else:
                timeline.append((e['wall'], e['name']))
    timeline.sort()
    start = next(e['wall'] for e in events if e['event'] == 'scene') - 1.0
    end = next(e['wall'] for e in events if e['event'] == 'done') + 2.0
    end = min(end, js_t[-1])

    def scene_at(t):
        cur = 'pick_place'
        for ts, name in timeline:
            if ts <= t:
                cur = name
        return cur

    def arm_step(side, t):
        cur = None
        for e in events:
            if e['wall'] > t or e.get('arm') != side:
                continue
            if e['event'] == 'step_start':
                cur = e['step']
            elif e['event'] == 'step' and e['step'] == cur and e['outcome'] != 'safe_stop':
                cur = None
        return cur

    frames = OUT / 'frames'
    frames.mkdir(exist_ok=True)
    for f in frames.glob('*.png'):
        f.unlink()
    n = 0

    def emit(img, count=1):
        nonlocal n
        for _ in range(count):
            img.save(frames / f'{n:05d}.png')
            n += 1

    def card(lines):
        img = Image.new('RGB', (W, H), (24, 26, 32))
        dr = ImageDraw.Draw(img)
        y = 260
        for text, size, color in lines:
            dr.text((140, y), text, font=font[size], fill=color)
            y += int(size * 1.8)
        return img

    emit(card([('OpenArm ピック&プレース と 安全コントローラ', 60, (255, 255, 255)),
               ('MuJoCo 物理シミュレーション + OpenShell Robot Runtime', 40, (190, 200, 220)),
               ('左: MuJoCo (物理シミュレーション)', 34, (210, 210, 210)),
               ('右: RViz — 信頼側の ROS 2 から見た状態。オレンジ半透明 = AI が要求した姿勢', 34,
                (255, 170, 70)),
               ('AI は隔離された Application Sandbox で動き、指令はすべて安全コントローラを通る', 30,
                (190, 190, 190))]), FPS * 5)

    t = start
    while t <= end:
        q = (at(js_t, js_v, t) or {}).get('js', {})
        for name, val in q.items():
            if name in qadr:
                d.qpos[qadr[name]] = val
                if name.endswith('finger_joint1'):   # mimic joint (equality in the MJCF)
                    d.qpos[qadr[name.replace('joint1', 'joint2')]] = val
        objs = (at(ob_t, ob_v, t) or {}).get('obj', {})
        for name, pose in objs.items():
            adr = m.jnt_qposadr[m.body(name).jntadr[0]]
            d.qpos[adr:adr + 7] = pose
        mujoco.mj_forward(m, d)
        renderer.update_scene(d, camera=cam)
        img = Image.new('RGB', (W, H), (24, 26, 32))
        img.paste(Image.fromarray(renderer.render()), (0, 0))
        k = int(round((t - meta['t_cap0']) * FPS))
        if 0 <= k < len(rv_frames):
            img.paste(Image.open(rv_frames[k]), (VW, 0))
        dr = ImageDraw.Draw(img)
        for x0, label in ((0, 'MuJoCo  物理シミュレーション'), (VW, 'RViz  信頼側の ROS 2')):
            dr.rectangle((x0, 0, x0 + VW, 40), fill=(24, 26, 32))
            dr.text((x0 + 16, 6), label, font=font[24], fill=(235, 235, 235))
        lx = VW + 16 + dr.textlength('RViz  信頼側の ROS 2', font=font[24]) + 30
        dr.rectangle((lx, 12, lx + 18, 30), fill=(255, 140, 13))
        dr.text((lx + 28, 6), 'オレンジ半透明 = AI が要求した姿勢', font=font[24], fill=(255, 190, 120))

        sf = at(sf_t, sf_v, t) or {}
        dec = 'SAFE_STOP' if sf.get('latched') else sf.get('safety', 'ALLOW')
        sc = scene_at(t)
        title, lines = SCENES.get(sc, SCENES['pick_place'])
        y0 = VH + 14
        dr.text((30, y0), title, font=font[40], fill='white')
        for i, ln in enumerate(lines):
            dr.text((34, y0 + 66 + i * 42), ln, font=font[26], fill=(215, 220, 228))
        # arms
        for i, (side, obj, arm_ja, color) in enumerate(ARMS):
            x = 30 + i * 560
            yb = y0 + 170
            dr.rounded_rectangle((x, yb, x + 530, yb + 150), 12, outline=color, width=3)
            step = arm_step(side, t)
            dr.text((x + 16, yb + 10), arm_ja, font=font[30], fill=color)
            dr.text((x + 110, yb + 12), STEP_JA.get(step, '待機 / 保持'), font=font[30],
                    fill='white')
            p = objs.get(obj)
            if p:
                dist = ((p[0] - GOALS[obj][0]) ** 2 + (p[1] - GOALS[obj][1]) ** 2) ** 0.5
                dr.text((x + 16, yb + 70), f'キューブ: ゴールまで {dist * 100:5.1f} cm',
                        font=font[26], fill=(220, 220, 220))
        # decision badge
        name, desc, col = DECISION.get(dec, (dec, '', (90, 90, 90)))
        dr.text((1180, y0 + 4), '安全コントローラの判定', font=font[24], fill=(180, 180, 190))
        dr.rounded_rectangle((1170, y0 + 40, W - 30, y0 + 160), 16, fill=col)
        dr.text((1200, y0 + 56), name, font=font[48], fill='white')
        dr.text((1200, y0 + 118), desc, font=font[24], fill='white')
        ev = [e for e in (sf.get('events') or []) if e not in ('LATCHED',)]
        if ev:
            dr.text((1180, y0 + 175), 'イベント: ' + ', '.join(ev[:3]), font=font[24],
                    fill=(220, 220, 220))
        dr.text((1180, y0 + 215), f'経過 {t - start:5.1f} s', font=font[24], fill=(150, 150, 160))
        emit(img)
        t += 1.0 / FPS

    placed = [e for e in events if e['event'] == 'placed']
    lines = [('結果', 60, (255, 255, 255))]
    for e in placed[:2]:
        arm = '右腕' if e['arm'] == 'right' else '左腕'
        lines.append((f'{arm}: キューブをゴールへ  誤差 {e["error_m"] * 1000:.1f} mm  '
                      f'{"成功" if e["success"] else "失敗"}', 40, (220, 220, 220)))
    lat = next((e for e in events if e['event'] == 'safe_stop_observed'), None)
    moved = next((e for e in events if e['event'] == 'latched_result'), None)
    if lat:
        lines.append((f'AI 停止から安全停止まで {lat["after_s"]:.2f} s', 34, (230, 120, 110)))
    if moved:
        lines.append((f'停止中に AI が指令を送り続けても 実際の移動量 {moved["moved_rad"]:.3f} rad',
                      34, (230, 120, 110)))
    lines.append(('解除は信頼側のオペレーターだけ。AI は待って、解除後に作業を完了。', 30,
                  (190, 190, 190)))
    emit(card(lines), FPS * 6)

    out = OUT / 'pick_place_safety.mp4'
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', str(FPS), '-i',
                    str(frames / '%05d.png'), '-c:v', 'libx264', '-pix_fmt', 'yuv420p',
                    '-crf', '22', str(out)], check=True)
    print(out)


if __name__ == '__main__':
    if not os.environ.get('RERENDER'):
        t0 = time.time()
        record()
        print(f'recorded in {time.time() - t0:.0f} s', flush=True)
    compose()
