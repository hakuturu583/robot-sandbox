#!/usr/bin/env python3
# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""ROS 2 -> Dora observation node (runs in the trusted ROS 2 Sandbox).

Uses the standard Dora ROS 2 bridge (dora.Ros2Context) to subscribe to the ROS 2 topics
listed in RSB_OBSERVATIONS and forwards them as Dora outputs with the same ids.

RSB_OBSERVATIONS (JSON): {"<output id>": {"topic": "/joint_states",
                                          "type": "sensor_msgs/msg/JointState",
                                          "max_rate_hz": 50}, ...}
"""

import json
import os
import queue
import sys
import threading
import time
import warnings

from dora import Node, Ros2Context, Ros2NodeOptions, Ros2QosPolicies

warnings.filterwarnings('ignore', message='dora-rs ROS2 Bridge is unstable')


def bridge_type(ros_type):
    p = ros_type.split('/')
    return f'{p[0]}/{p[2]}' if len(p) == 3 else ros_type


def main():
    spec = json.loads(os.environ['RSB_OBSERVATIONS'])
    node = Node()  # create the Dora node before the ROS 2 context (Dora recommendation)
    # All prefixes: workspace packages (e.g. safety_msgs) + the ROS 2 installation.
    prefixes = [p for p in os.environ.get('AMENT_PREFIX_PATH', '').split(':') if p]
    ros_paths = [os.path.join(p, 'share') for p in prefixes] or None
    q = queue.Queue(maxsize=1024)
    state = {'generation': 0, 'last_rx': 0.0, 'keep': []}
    rx = {out_id: 0.0 for out_id in spec}            # last receipt per observation
    sent = {out_id: 0 for out_id in spec}            # forwarded messages per observation
    topic_gen = {out_id: 0 for out_id in spec}       # per-topic subscription generation

    def poll(gen, out_id, sub, period, tgen=0):
        last = 0.0
        while state['generation'] == gen and topic_gen[out_id] == tgen:
            msg = sub.next()
            if msg is None:
                time.sleep(0.001)  # next() does not block when idle: avoid a busy loop
                continue
            now = time.monotonic()
            state['last_rx'] = now
            rx[out_id] = now
            if period and now - last < period * 0.9:
                continue  # throttle high rate topics (10 % jitter tolerance)
            last = now
            try:
                q.put_nowait((out_id, msg))
            except queue.Full:
                pass

    def subscribe():
        """(Re)create the DDS participant and the subscriptions (a new generation)."""
        state['generation'] += 1
        gen = state['generation']
        ctx = Ros2Context(ros_paths=ros_paths)
        ros = ctx.new_node(f'rsb_observation_{gen}', '/rsb_dora', Ros2NodeOptions(rosout=False))
        state['keep'] = [ctx, ros]           # keep the participant alive
        state['ros'] = ros
        for out_id in spec:
            subscribe_topic(out_id)
        state['since'] = time.monotonic()

    def subscribe_topic(out_id):
        """(Re)create the subscription of one observation on the current participant."""
        s = spec[out_id]
        topic_gen[out_id] += 1
        ros = state['ros']
        qos = Ros2QosPolicies(reliable=bool(s.get('reliable', True)), max_blocking_time=0.1)
        sub = ros.create_subscription(ros.create_topic(s['topic'], bridge_type(s['type']), qos))
        state['keep'].append(sub)
        rate = float(s.get('max_rate_hz', 0) or 0)
        threading.Thread(target=poll, args=(state['generation'], out_id, sub,
                                            1.0 / rate if rate > 0 else 0.0, topic_gen[out_id]),
                         daemon=True).start()
        state.setdefault('topic_since', {})[out_id] = time.monotonic()

    subscribe()
    retries = 0
    topic_retries = {out_id: 0 for out_id in spec}
    last_report = time.monotonic()
    while True:
        # Discovery between the bridge's DDS participant and the ROS 2 graph has been seen
        # to fail occasionally (nothing at all received). The trusted topics (joint_states,
        # safety status) are always published, so silence means the participant is broken:
        # recreate it (bounded number of times).
        if (state['last_rx'] < state['since'] and time.monotonic() - state['since'] > 10.0
                and retries < 5):
            retries += 1
            print(f'observation: nothing received for 10 s, recreating the ROS 2 participant '
                  f'(retry {retries})', file=sys.stderr, flush=True)
            subscribe()
        # A single topic can also stay silent (its reader never matched the writer):
        # re-subscribe that topic. Harmless for topics that are legitimately quiet.
        now = time.monotonic()
        for out_id in spec:
            since = state['topic_since'][out_id]
            if rx[out_id] < since and now - since > 10.0 and topic_retries[out_id] < 5 \
                    and state['last_rx'] >= state['since']:
                topic_retries[out_id] += 1
                print(f'observation: nothing on {out_id} for 10 s, re-subscribing '
                      f'(retry {topic_retries[out_id]})', file=sys.stderr, flush=True)
                subscribe_topic(out_id)
        if now - last_report > 5.0:
            print(json.dumps({'observations_forwarded': dict(sent)}), file=sys.stderr, flush=True)
            last_report = now
        event = node.next(timeout=0.002)
        if event is not None and event['type'] == 'STOP':
            break
        while True:
            try:
                out_id, msg = q.get(timeout=0.002)
            except queue.Empty:
                break
            node.send_output(out_id, msg)
            sent[out_id] += 1


if __name__ == '__main__':
    main()
