#!/usr/bin/env python3
# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Performance measurements for the OpenArm example (mock hardware, containers).

  1. Full stack (Dora bench scenario: agent streams commands at 20 Hz):
     Dora one-way command latency (app -> ROS 2), observation latency (ROS 2 -> app),
     observation throughput, SafetyController + per-filter execution time, control
     period, overruns, CPU / memory per container.
  2. Control loop with vs without the SafetyController (standalone, no Dora):
     /joint_states period jitter, safety update time.
  3. Dora link micro benchmark (framing + Arrow IPC over a Unix socket) for 1 KiB..4 MiB.

Writes docs/perf/results.json. Usage: python3 tests/perf/run_perf.py
"""

import json
import os
import pathlib
import sys
import tempfile
import time

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'examples/openarm/openshell_openarm_example/test/e2e'))
from support import sh, Stack  # noqa: E402

IMAGE = 'ghcr.io/hakuturu583/robot-sandbox/openarm-robotics:jazzy'
RECORD_S = 30


def pct(xs, p):
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(p * len(xs)))] if xs else None


def summary(xs, scale=1.0, nd=3):
    if not xs:
        return None
    return {'n': len(xs), 'mean': round(sum(xs) / len(xs) * scale, nd),
            'p50': round(pct(xs, 0.5) * scale, nd), 'p95': round(pct(xs, 0.95) * scale, nd),
            'p99': round(pct(xs, 0.99) * scale, nd), 'max': round(max(xs) * scale, nd)}


def periods(stamps):
    s = sorted(set(stamps))
    return [b - a for a, b in zip(s, s[1:])]


def docker_stats(names):
    out = sh(['docker', 'stats', '--no-stream', '--format', '{{json .}}', *names]).stdout
    res = {}
    for ln in out.splitlines():
        d = json.loads(ln)
        res[d['Name']] = {'cpu': d['CPUPerc'], 'mem': d['MemUsage']}
    return res


def safety_timing(status):
    keys = [k for k in status if k.endswith('_us') or k in ('cycle_overruns', 'cycles')]
    return {k: status[k] for k in sorted(keys)}


def record_in(container, seconds, mode='full'):
    rec = (ROOT / 'examples/openarm/openshell_openarm_example/test/e2e/recorder.py').read_text()
    sh(['docker', 'exec', '-i', container, '/opt/rsb/entrypoint.sh', 'python3', '-',
        '/tmp/rec.jsonl', str(seconds), mode], input=rec, timeout=seconds + 60)
    out = sh(['docker', 'exec', container, 'cat', '/tmp/rec.jsonl']).stdout
    return [json.loads(ln) for ln in out.splitlines() if ln.strip()]


def full_stack(work):
    s = Stack(work, name='openarm-perf', env={'RSB_SCENARIO': 'bench'})
    s.down()
    startup = s.up()
    try:
        time.sleep(8)
        rec = record_in(s.container('robot-control'), RECORD_S, 'latency')
        names = [s.container(x) for x in ('robot-control', 'robot-bridge', 'application')]
        stats = [docker_stats(names) for _ in range(3)]
        q = s.query()
        bench = [e for e in s.agent_events() if e['event'] == 'bench']
    finally:
        s.down()
    cmd = [r['cmd_latency'] for r in rec if 'cmd_latency' in r]
    win = [r['safety'] for r in rec if 'safety' in r and 'ingress_latency_max_ms' in r['safety']]
    win_max = [float(w['ingress_latency_max_ms']) for w in win if int(w['ingress_count']) > 0]
    late = sum(int(w['ingress_late_100ms']) for w in win)
    total = sum(int(w['ingress_count']) for w in win)
    js = periods([r['js'] for r in rec if 'js' in r])
    return {
        'startup_to_healthy_s': round(startup, 2),
        # Measured by the C++ SafetyController ingress monitor (receipt - header.stamp):
        # distribution of the per-diagnostics-window (100 ms) maximum.
        'dora_command_latency_window_max_ms': summary(win_max, 1.0, 2),
        'dora_commands_later_than_100ms': {'late': late, 'total': total},
        # Same path measured by a Python rclpy subscriber (includes rclpy executor delay).
        'rclpy_subscriber_command_latency_ms': summary(cmd, 1e3),
        'dora_observation_latency_ms_windows': [b['obs_latency_ms'] for b in bench],
        'dora_observation_rate_hz': [round(b['observations'] / b['window_s'], 1) for b in bench],
        'dora_command_rate_hz': [round(b['commands_sent'] / b['window_s'], 1) for b in bench],
        'joint_states_period_ms': summary(js, 1e3),
        'safety_controller': safety_timing(q['safety'] or {}),
        'docker_stats': stats,
    }


def standalone(controllers_file, controllers, label):
    name = f'rsb-perf-{label}'
    sh(['docker', 'rm', '-f', name], check=False)
    sh(['docker', 'run', '-d', '--name', name, '--network', 'none', '--shm-size', '512m',
        '-v', f'{ROOT}/tests/perf:/perf:ro', IMAGE, 'ros2', 'launch', '/perf/standalone.launch.py',
        f'controllers_file:={controllers_file}', f'controllers:={controllers}'])
    try:
        time.sleep(20)
        rec = record_in(name, RECORD_S, 'latency')
        stats = docker_stats([name])
        status = [r['safety'] for r in rec if 'safety' in r]
    finally:
        sh(['docker', 'rm', '-f', name], check=False)
    js = periods([r['js'] for r in rec if 'js' in r])
    return {'joint_states_period_ms': summary(js, 1e3),
            'safety_controller': safety_timing(status[-1]) if status else None,
            'docker_stats': stats}


LINK_BENCH = r'''
import json, socket, threading, time, queue
import pyarrow as pa
from rsb_dora import link
res = {}
for size in (1024, 65536, 1 << 20, 4 << 20):
    arr = pa.array([b"x" * size], type=pa.binary())
    n = max(20, min(5000, (64 << 20) // size))
    a, b = socket.socketpair()
    stats = link.Stats(None); q = queue.Queue(maxsize=100000)
    peer = link._Peer(stats, 8 << 20, {"m"}, {}, q)
    peer.attach(b)
    t0 = time.perf_counter()
    for _ in range(n):
        a.sendall(link.encode("m", arr))
    got = 0
    while got < n:
        q.get(timeout=10); got += 1
    dt = time.perf_counter() - t0
    res[size] = {"messages": n, "msgs_per_s": round(n / dt, 1), "MB_per_s": round(n * size / dt / 1e6, 1),
                 "mean_ms": round(dt / n * 1e3, 3)}
print(json.dumps(res))
'''


def link_bench():
    r = sh(['docker', 'run', '--rm', '-i', IMAGE, 'python3', '-'], input=LINK_BENCH, timeout=300)
    return json.loads(r.stdout.strip().splitlines()[-1])


def main():
    work = tempfile.mkdtemp(prefix='rsb-perf-')
    results = {'environment': {
        'kernel': os.uname().release, 'cpus': os.cpu_count(),
        'note': 'shared cloud VM, containers without RT scheduling (SCHED_FIFO not permitted); '
                'numbers are indicative, not RT guarantees'}}
    print('== full stack (Dora bench)', flush=True)
    results['full_stack'] = full_stack(work)
    print('== standalone with safety', flush=True)
    results['standalone_with_safety'] = standalone(
        '/opt/rsb/ws/install/openshell_openarm_example/share/openshell_openarm_example/'
        'config/controllers.yaml',
        'joint_state_broadcaster,safety_controller,arm_controller,gripper_controller', 'safety')
    print('== standalone without safety', flush=True)
    results['standalone_without_safety'] = standalone(
        '/perf/controllers_no_safety.yaml',
        'joint_state_broadcaster,arm_controller,gripper_controller', 'nosafety')
    print('== link micro benchmark', flush=True)
    results['link_microbench'] = link_bench()
    out = ROOT / 'docs/perf/results.json'
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(results, indent=2))
    print(json.dumps(results, indent=2))


if __name__ == '__main__':
    main()
