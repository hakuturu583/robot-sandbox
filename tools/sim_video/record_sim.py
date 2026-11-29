#!/usr/bin/env python3
# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Record a video of the MuJoCo pick-and-place sample (runtime_sim.yaml).

1. Runs the real stack: Application Sandbox (pick_place_agent.py) -> Dora ->
   SafetyController -> mujoco_ros2_control (OpenArm v2.0 + cubes).
2. Records joint states, object poses and the safety decision on the trusted side
   (rclpy inside robot-control, host wall clock) and the agent's step events (app logs).
3. Replays the recording into the same MuJoCo scene offscreen (Xvfb + GLFW) and composes
   1920x1080 frames with a step panel, then encodes an MP4 with ffmpeg.

Needs: docker, the images of runtime_sim.yaml, Xvfb on $DISPLAY_NUM (default :97), ffmpeg,
Python packages mujoco==3.15.0 and Pillow, a checkout of enactic/openarm_mujoco
($OPENARM_MUJOCO_DIR, pinned in examples/openarm/openarm.repos).
Usage: record_sim.py <out_dir>    (RERENDER=1: only render from an existing recording)
"""

import bisect
import datetime
import json
import os
import pathlib
import subprocess
import sys
import time

ROOT = pathlib.Path(__file__).resolve().parents[2]
PKG = ROOT / 'examples/openarm/openshell_openarm_example'
CFG = PKG / 'config/runtime_sim.yaml'
CLI = ROOT / 'openshell-robot/target/debug/openshell-robot'
PROJECT = 'rsb-openarm-sim'
OUT = pathlib.Path(sys.argv[1]).resolve()
OUT.mkdir(parents=True, exist_ok=True)
FONT = '/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc'
W, H, VIEW_W = 1920, 1080, 1400
FPS = 25

RECORDER = r'''
import json, sys, time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from mujoco_ros2_control_msgs.msg import FreeJointStateArray
from safety_msgs.msg import SafetyStatus
out, duration = sys.argv[1], float(sys.argv[2])
rclpy.init(); node = rclpy.create_node('rsb_video_recorder'); f = open(out, 'w')
def js(m):
    f.write(json.dumps({'t': time.time(), 'js': dict(zip(m.name, m.position))}) + '\n')
def objs(m):
    f.write(json.dumps({'t': time.time(), 'obj': {o.name: [o.pose.pose.position.x,
        o.pose.pose.position.y, o.pose.pose.position.z, o.pose.pose.orientation.w,
        o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z]
        for o in m.free_joints}}) + '\n')
def safety(m):
    f.write(json.dumps({'t': time.time(), 'safety': m.decision_name,
                        'events': sorted({e.code_name for e in m.events})}) + '\n')
node.create_subscription(JointState, '/joint_states', js, qos_profile_sensor_data)
node.create_subscription(FreeJointStateArray, '/sim/object_states', objs, 10)
node.create_subscription(SafetyStatus, '/safety_controller/safety_status', safety, 10)
end = time.time() + duration
while time.time() < end:
    rclpy.spin_once(node, timeout_sec=0.05)
f.close()
'''


def sh(cmd, **kw):
    return subprocess.run(cmd, check=True, text=True, capture_output=True, **kw)


def record():
    subprocess.run([str(CLI), 'down', str(CFG)], capture_output=True)
    sh([str(CLI), 'up', str(CFG)], timeout=600)
    ctrl = f'{PROJECT}-robot-control-1'
    rec = subprocess.Popen(['docker', 'exec', '-i', ctrl, '/opt/rsb/entrypoint.sh', 'python3',
                            '-', '/tmp/video.jsonl', '50'], stdin=subprocess.PIPE, text=True)
    rec.stdin.write(RECORDER)
    rec.stdin.close()
    rec.wait(timeout=120)
    # /tmp is a tmpfs in the container (read-only rootfs): docker cp cannot read it.
    (OUT / 'recording.jsonl').write_text(sh(['docker', 'exec', ctrl, 'cat',
                                             '/tmp/video.jsonl']).stdout)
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
    (OUT / 'events.json').write_text(json.dumps(events, indent=1))
    subprocess.run([str(CLI), 'down', str(CFG)], capture_output=True)


# ---------------------------------------------------------------- rendering
STEP_JA = {
    'open': 'グリッパを開く', 'above': '物体の上へ', 'pre_grasp': '物体の手前へ',
    'approach': '指で挟む位置へ', 'close': 'つかむ (把持を確認)', 'lift': '持ち上げる',
    'carry': 'ゴールへ運ぶ (ずれを補正)', 'lower': '下ろす', 'release': '離す',
    'retreat': '真上へ退避', 'back': '後ろへ', 'home': 'ホームへ戻る',
}
ORDER = list(STEP_JA)
ARMS = [('right', 'red_cube', '右腕', '赤キューブ', (215, 60, 45)),
        ('left', 'blue_cube', '左腕', '青キューブ', (45, 95, 215))]
GOALS = {'red_cube': (0.30, -0.30), 'blue_cube': (0.30, 0.30)}


def load():
    rec = [json.loads(ln) for ln in (OUT / 'recording.jsonl').read_text().splitlines() if ln]
    events = json.loads((OUT / 'events.json').read_text())
    return rec, events


def series(rec, key):
    items = [(r['t'], r[key]) for r in rec if key in r]
    return [t for t, _ in items], [v for _, v in items]


def at(ts, vs, t):
    i = bisect.bisect_right(ts, t) - 1
    return vs[max(i, 0)] if vs else None


def render():
    import mujoco
    from PIL import Image, ImageDraw, ImageFont

    rec, events = load()
    v2 = pathlib.Path(os.environ.get('OPENARM_MUJOCO_DIR', '/opt/rsb/openarm_mujoco')) / 'v2'
    scene = OUT / 'scene.xml'
    scene.write_text((PKG / 'sim/openarm_pick_place.xml.in').read_text()
                     .replace('@OPENARM_MUJOCO_V2@', str(v2)))
    m = mujoco.MjModel.from_xml_path(str(scene))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    renderer = mujoco.Renderer(m, H, VIEW_W)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = [0.35, 0.0, 0.46]
    cam.azimuth, cam.elevation, cam.distance = 150, -30, 1.25
    qadr = {m.joint(i).name: m.joint(i).qposadr[0] for i in range(m.njnt) if m.joint(i).name}
    js_t, js_v = series(rec, 'js')
    ob_t, ob_v = series(rec, 'obj')
    sf_t, sf_v = series(rec, 'safety')
    font = {s: ImageFont.truetype(FONT, s) for s in (24, 28, 34, 44, 60)}

    start = next(e['wall'] for e in events if e['event'] == 'start') - 1.0
    done = [e['wall'] for e in events if e['event'] in ('done', 'failed')]
    end = min((max(done) if done else js_t[-1]) + 2.5, js_t[-1])
    placed = {e['object']: e for e in events if e['event'] == 'placed'}

    def arm_state(side, t):
        cur, finished = None, []
        for e in events:
            if e['wall'] > t or e.get('arm') != side:
                continue
            if e['event'] == 'step_start':
                cur = e['step']
            elif e['event'] == 'step':
                finished.append(e['step'])
                if cur == e['step']:
                    cur = None
        return cur, finished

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

    # title card
    card = Image.new('RGB', (W, H), (24, 26, 32))
    dr = ImageDraw.Draw(card)
    dr.text((120, 300), 'OpenArm ピック&プレース', font=font[60], fill='white')
    dr.text((120, 400), 'MuJoCo 物理シミュレーション + OpenShell Robot Runtime', font=font[44],
            fill=(190, 200, 220))
    for i, line in enumerate([
            'AI (Application Sandbox) は Dora 経由で 関節の目標値 を送るだけ',
            '物体の位置・ロボットの状態・安全判定 は 信頼側 (ROS 2 Sandbox) から受け取る',
            '安全コントローラ (ros2_control) が 全ての指令を検査してから MuJoCo のモータへ']):
        dr.text((120, 520 + i * 56), line, font=font[34], fill=(200, 200, 200))
    emit(card, FPS * 4)

    t = start
    while t <= end:
        q = at(js_t, js_v, t) or {}
        for name, val in q.items():
            if name in qadr:
                d.qpos[qadr[name]] = val
                if name.endswith('finger_joint1'):   # mimic joint (equality in the MJCF)
                    d.qpos[qadr[name.replace('joint1', 'joint2')]] = val
        objs = at(ob_t, ob_v, t) or {}
        for name, pose in objs.items():
            adr = m.jnt_qposadr[m.body(name).jntadr[0]]
            d.qpos[adr:adr + 7] = pose
        mujoco.mj_forward(m, d)
        renderer.update_scene(d, camera=cam)
        img = Image.new('RGB', (W, H), (24, 26, 32))
        img.paste(Image.fromarray(renderer.render()), (0, 0))
        dr = ImageDraw.Draw(img)
        x0 = VIEW_W + 30
        dr.text((x0, 30), 'ピック&プレース', font=font[44], fill='white')
        dr.text((x0, 90), f'経過 {t - start:5.1f} s   (両腕を同時に実行)', font=font[24],
                fill=(170, 170, 180))
        y = 150
        for side, obj, arm_ja, obj_ja, color in ARMS:
            cur, finished = arm_state(side, t)
            dr.rounded_rectangle((x0 - 10, y - 8, W - 20, y + 360), 12, outline=color, width=3)
            dr.text((x0, y), f'{arm_ja}: {obj_ja} → ゴール', font=font[34], fill=color)
            yy = y + 52
            for s in ORDER:
                if s in finished:
                    mark, fill = '●', (120, 200, 120)
                elif s == cur:
                    mark, fill = '▶', 'white'
                else:
                    mark, fill = '・', (110, 110, 120)
                if s == cur or s in finished[-3:] or (not finished and s in ORDER[:4]) or (
                        cur and ORDER.index(s) - ORDER.index(cur) in (1, 2)):
                    dr.text((x0 + 10, yy), f'{mark} {STEP_JA[s]}', font=font[24], fill=fill)
                    yy += 34
            p = objs.get(obj)
            if p:
                dist = ((p[0] - GOALS[obj][0]) ** 2 + (p[1] - GOALS[obj][1]) ** 2) ** 0.5
                dr.text((x0, y + 318), f'ゴールまで {dist * 100:5.1f} cm   高さ {p[2] - 0.42:+.2f} m',
                        font=font[24], fill=(220, 220, 220))
            y += 390
        dec = at(sf_t, sf_v, t) or 'ALLOW'
        col = {'ALLOW': (80, 170, 90), 'MODIFY': (220, 160, 40)}.get(dec, (210, 60, 50))
        dr.rounded_rectangle((x0 - 10, 935, W - 20, 1050), 12, fill=(40, 42, 50))
        dr.text((x0, 945), '安全コントローラの判定', font=font[24], fill=(180, 180, 190))
        dr.text((x0, 985), dec, font=font[44], fill=col)
        emit(img)
        t += 1.0 / FPS

    # end card with results
    card = Image.new('RGB', (W, H), (24, 26, 32))
    dr = ImageDraw.Draw(card)
    dr.text((120, 250), '結果', font=font[60], fill='white')
    for i, (side, obj, arm_ja, obj_ja, color) in enumerate(ARMS):
        e = placed.get(obj)
        txt = (f'{arm_ja}: {obj_ja} をゴールに配置  誤差 {e["error_m"] * 1000:.1f} mm  '
               f'{"成功" if e["success"] else "失敗"}') if e else f'{arm_ja}: 未完了'
        dr.text((120, 380 + i * 80), txt, font=font[44], fill=color)
    dr.text((120, 600), '物体の位置は 信頼側のシミュレータから観測として受け取り、つかんだ後の',
            font=font[34], fill=(200, 200, 200))
    dr.text((120, 656), '手の中のずれを補正して置いている (閉ループ)。', font=font[34],
            fill=(200, 200, 200))
    dr.text((120, 740), 'シミュレータの操作 (リセット・物体の瞬間移動) は アプリから届かない。',
            font=font[34], fill=(200, 200, 200))
    emit(card, FPS * 5)

    out = OUT / 'pick_place.mp4'
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', str(FPS), '-i',
                    str(frames / '%05d.png'), '-c:v', 'libx264', '-pix_fmt', 'yuv420p',
                    '-crf', '22', str(out)], check=True)
    print(out)


if __name__ == '__main__':
    if not os.environ.get('RERENDER'):
        t0 = time.time()
        record()
        print(f'recorded in {time.time() - t0:.0f} s')
    render()
