#!/usr/bin/env python3
# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Dora -> ROS 2 command node (runs in the trusted ROS 2 Sandbox).

Publishes Dora inputs to the ROS 2 topics listed in RSB_COMMANDS using the standard Dora
ROS 2 bridge. Every message coming from the application is
  1. conformed to the exact Arrow schema of its ROS type (unknown fields / wrong types are
     rejected),
  2. validated (JointTrajectory: the checks JointTrajectoryController applies + finite
     values), and
  3. acknowledged on the `ack` output (accepted / rejected + reason), which the link
     forwards to the application as the `command_ack` observation.
Only the configured command topics can be published: the application never chooses a
ROS topic name.

RSB_COMMANDS (JSON): {"<input id>": {"topic": "/right_arm_controller/joint_trajectory",
                                     "type": "trajectory_msgs/msg/JointTrajectory",
                                     "joints": [...]}, ...}
"""

import json
import os
import sys
import threading
import time
import warnings

from dora import Node, Ros2Context, Ros2NodeOptions, Ros2QosPolicies
from rsb_dora.ack import ACCEPTED, header_of, make_ack, REJECTED
from rsb_dora.clock import RobotClock
from rsb_dora.schemas import bridge_type_name, conform
from rsb_dora.validate import validate_joint_trajectory

warnings.filterwarnings('ignore', message='dora-rs ROS2 Bridge is unstable')


def ros_paths():
    prefixes = [p for p in os.environ.get('AMENT_PREFIX_PATH', '').split(':') if p]
    return [os.path.join(p, 'share') for p in prefixes] or None


def main():
    spec = json.loads(os.environ['RSB_COMMANDS'])
    node = Node()
    ctx = Ros2Context(ros_paths=ros_paths())
    ros = ctx.new_node('rsb_command', '/rsb_dora', Ros2NodeOptions(rosout=False))
    pubs = {}
    for in_id, s in spec.items():
        qos = Ros2QosPolicies(reliable=True, max_blocking_time=0.1)
        pubs[in_id] = (ros.create_publisher(
            ros.create_topic(s['topic'], bridge_type_name(s['type']), qos)), s['type'],
            tuple(s.get('joints') or ()))

    # Trusted robot clock for the staleness check: wall time (real / mock hardware), or
    # /clock when the robot runs on simulation time (RSB_USE_SIM_TIME=1, from
    # robotics.ros2.use_sim_time). Only subscribed then: a /clock subscription costs ~4 ms
    # of command latency in the Dora ROS 2 bridge even without a publisher (measured).
    clock = RobotClock()
    if os.environ.get('RSB_USE_SIM_TIME') == '1':
        clock_sub = ros.create_subscription(ros.create_topic(
            '/clock', 'rosgraph_msgs/Clock',
            Ros2QosPolicies(reliable=False, keep_last=1, max_blocking_time=0.1)))

        def follow_clock():
            while True:
                m = clock_sub.next()
                if m is not None:
                    clock.observe(m.to_pylist()[0].get('clock'))
                time.sleep(0.05)

        threading.Thread(target=follow_clock, daemon=True).start()

    def ack(msg_id, result, reason, header):
        try:
            node.send_output('ack', make_ack(msg_id, 'adapter', result, reason, header))
        except Exception:  # noqa: BLE001 - ack output not wired (feedback disabled)
            pass

    counts = {'published': 0, 'rejected': 0}
    lat, last_report = [], time.monotonic()
    for event in node:
        if event['type'] == 'STOP':
            break
        if event['type'] != 'INPUT' or event['id'] not in pubs:
            continue
        pub, ros_type, joints = pubs[event['id']]
        header = header_of(event['value'])
        try:
            msg = conform(event['value'], ros_type)
            if ros_type == 'trajectory_msgs/msg/JointTrajectory':
                reason = validate_joint_trajectory(msg.to_pylist()[0], joints, now=clock.now())
                if reason:
                    raise ValueError(reason)
            if header[0] > 0:
                lat.append(clock.now() - header[0] - header[1] * 1e-9)
            pub.publish(msg)
            counts['published'] += 1
            ack(event['id'], ACCEPTED, '', header)
        except Exception as e:  # noqa: BLE001 - untrusted input, never crash the bridge
            counts['rejected'] += 1
            ack(event['id'], REJECTED, str(e).splitlines()[0][:200], header)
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
