#!/usr/bin/env python3
# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Dora -> ROS 2 command node (runs in the trusted ROS 2 Sandbox).

Publishes Dora inputs to the ROS 2 topics listed in RSB_COMMANDS using the standard Dora
ROS 2 bridge. Every message coming from the application is first conformed to the exact
Arrow schema of its ROS type (rsb_dora.schemas.conform); messages with unknown fields or
wrong types are rejected. Only the configured command topics can be published: the
application never chooses a ROS topic name.

RSB_COMMANDS (JSON): {"<input id>": {"topic": "/right_arm_controller/joint_trajectory",
                                     "type": "trajectory_msgs/msg/JointTrajectory"}, ...}
"""

import json
import os
import sys
import time
import warnings

from dora import Node, Ros2Context, Ros2NodeOptions, Ros2QosPolicies
from rsb_dora.schemas import bridge_type_name, conform

warnings.filterwarnings('ignore', message='dora-rs ROS2 Bridge is unstable')


def main():
    spec = json.loads(os.environ['RSB_COMMANDS'])
    node = Node()
    ros_paths = [p for p in os.environ.get('AMENT_PREFIX_PATH', '').split(':') if p][-1:]
    ctx = Ros2Context(ros_paths=[os.path.join(p, 'share') for p in ros_paths] or None)
    ros = ctx.new_node('rsb_command', '/rsb_dora', Ros2NodeOptions(rosout=False))
    pubs = {}
    for in_id, s in spec.items():
        qos = Ros2QosPolicies(reliable=True, max_blocking_time=0.1)
        pubs[in_id] = (ros.create_publisher(
            ros.create_topic(s['topic'], bridge_type_name(s['type']), qos)), s['type'])

    counts = {'published': 0, 'rejected': 0}
    lat, last_report = [], time.monotonic()
    for event in node:
        if event['type'] == 'STOP':
            break
        if event['type'] != 'INPUT' or event['id'] not in pubs:
            continue
        pub, ros_type = pubs[event['id']]
        try:
            msg = conform(event['value'], ros_type)
            hdr = msg.field('header')[0].as_py() if 'header' in msg.type.names else None
            if hdr and hdr['stamp']['sec'] > 0:
                lat.append(time.time() - hdr['stamp']['sec'] - hdr['stamp']['nanosec'] * 1e-9)
            pub.publish(msg)
            counts['published'] += 1
        except Exception as e:  # noqa: BLE001 - untrusted input, never crash the bridge
            counts['rejected'] += 1
            print(f'rejected {event["id"]}: {e}', file=sys.stderr, flush=True)
        if lat and time.monotonic() - last_report > 5.0:
            lat.sort()
            q = [round(lat[min(len(lat) - 1, int(p * len(lat)))] * 1e3, 2) for p in (0.5, 0.95, 0.99)]
            print(json.dumps({'ingress_latency_ms': {'p50': q[0], 'p95': q[1], 'p99': q[2],
                                                     'max': round(lat[-1] * 1e3, 2), 'n': len(lat)}}),
                  file=sys.stderr, flush=True)
            lat, last_report = [], time.monotonic()
    print(f'command node exiting: {counts}', file=sys.stderr, flush=True)


if __name__ == '__main__':
    main()
