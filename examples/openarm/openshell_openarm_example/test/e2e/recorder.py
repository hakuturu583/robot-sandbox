# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Trusted-side recorder (run inside robot-control via `docker exec -i ... python3 -`).

Records the values actually written to the HARDWARE command interfaces
(controller_manager introspection) plus the safety status, as JSON lines.
argv: <out file> <duration s> [full|latency]  (latency: command latency + joint_states only)
"""

import json
import sys
import time

from diagnostic_msgs.msg import DiagnosticArray
from pal_statistics_msgs.msg import Statistics
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy

out_path, duration = sys.argv[1], float(sys.argv[2])
mode = sys.argv[3] if len(sys.argv) > 3 else 'full'
rclpy.init()
node = rclpy.create_node('rsb_e2e_recorder')
f = open(out_path, 'w')


def on_stats(msg):
    hw = {s.name[len('command_interface.'):]: s.value for s in msg.statistics
          if s.name.startswith('command_interface.') and not s.name.endswith('.is_limited')
          and not s.name.startswith('command_interface.safety_controller/')}
    ref = {s.name[len('command_interface.safety_controller/'):]: s.value for s in msg.statistics
           if s.name.startswith('command_interface.safety_controller/')
           and not s.name.endswith('.is_limited')}
    f.write(json.dumps({'t': time.time(), 'hw': hw, 'ref': ref}) + '\n')


def on_status(msg):
    if msg.status:
        kv = {v.key: v.value for v in msg.status[0].values}
        f.write(json.dumps({'t': time.time(), 'safety': kv}) + '\n')


if mode == 'full':
    node.create_subscription(Statistics, '/controller_manager/introspection_data/full', on_stats,
                             QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT))
node.create_subscription(DiagnosticArray, '/safety_controller/status', on_status, 10)


def on_traj(msg):
    # one-way latency application -> Dora -> link -> ROS 2 (same host clock)
    st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    if st > 0:
        f.write(json.dumps({'t': time.time(), 'cmd_latency': time.time() - st}) + '\n')


def on_js(msg):
    f.write(json.dumps({'js': msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                        'pos': dict(zip(msg.name, msg.position))}) + '\n')


node.create_subscription(JointTrajectory, '/right_arm_controller/joint_trajectory', on_traj, 50)
node.create_subscription(JointState, '/joint_states', on_js, 100)
end = time.time() + duration
while time.time() < end:
    rclpy.spin_once(node, timeout_sec=0.01)
f.close()
