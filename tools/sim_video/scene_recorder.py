# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Trusted-side helper for the video (run inside robot-control via `docker exec -i ... python3 -`).

* records joint states, observed object poses and the safety decision as JSON lines
  (host wall clock: same clock as the screen capture and the application logs),
* publishes the scene for RViz on /rsb_viz/scene: table, the observed cubes, goal markers.
argv: <out file> <duration s>
"""

import json
import sys
import time

from mujoco_ros2_control_msgs.msg import FreeJointStateArray
import rclpy
from rclpy.qos import qos_profile_sensor_data
from safety_msgs.msg import SafetyStatus
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker, MarkerArray

out, duration = sys.argv[1], float(sys.argv[2])
rclpy.init()
node = rclpy.create_node('rsb_video_scene', parameter_overrides=[
    rclpy.parameter.Parameter('use_sim_time', value=True)])
f = open(out, 'w')
objects = {}
COLORS = {'red_cube': (0.85, 0.2, 0.15, 1.0), 'blue_cube': (0.15, 0.35, 0.85, 1.0)}
GOALS = {'red_goal': ((0.30, -0.30), (0.9, 0.3, 0.25, 0.5)),
         'blue_goal': ((0.30, 0.30), (0.25, 0.45, 0.95, 0.5))}


def marker(mid, kind, pos, size, color, quat=(0.0, 0.0, 0.0, 1.0)):
    m = Marker()
    m.header.frame_id = 'world'          # stamp 0: latest transform
    m.ns, m.id, m.type, m.action = 'scene', mid, kind, Marker.ADD
    m.pose.position.x, m.pose.position.y, m.pose.position.z = pos
    (m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z,
     m.pose.orientation.w) = quat
    m.scale.x, m.scale.y, m.scale.z = size
    m.color.r, m.color.g, m.color.b, m.color.a = color
    return m


pub = node.create_publisher(MarkerArray, '/rsb_viz/scene', 10)


def publish_scene():
    arr = MarkerArray()
    arr.markers.append(marker(0, Marker.CUBE, (0.47, 0.0, 0.36), (0.82, 1.10, 0.08),
                              (0.66, 0.52, 0.38, 1.0)))
    for i, (pos, color) in enumerate(GOALS.values()):
        arr.markers.append(marker(10 + i, Marker.CYLINDER, (pos[0], pos[1], 0.401),
                                  (0.09, 0.09, 0.002), color))
    for i, (name, p) in enumerate(sorted(objects.items())):
        arr.markers.append(marker(20 + i, Marker.CUBE, p[:3], (0.04, 0.04, 0.04),
                                  COLORS.get(name, (0.5, 0.5, 0.5, 1.0)),
                                  (p[4], p[5], p[6], p[3])))
    pub.publish(arr)


def js(m):
    f.write(json.dumps({'t': time.time(), 'js': dict(zip(m.name, m.position))}) + '\n')


def objs(m):
    for o in m.free_joints:
        p, q = o.pose.pose.position, o.pose.pose.orientation
        objects[o.name] = [p.x, p.y, p.z, q.w, q.x, q.y, q.z]
    f.write(json.dumps({'t': time.time(), 'obj': objects}) + '\n')


def safety(m):
    f.write(json.dumps({'t': time.time(), 'safety': m.decision_name,
                        'latched': m.safe_stop_latched,
                        'events': sorted({e.code_name for e in m.events})}) + '\n')


node.create_subscription(JointState, '/joint_states', js, qos_profile_sensor_data)
node.create_subscription(FreeJointStateArray, '/sim/object_states', objs, 10)
node.create_subscription(SafetyStatus, '/safety_controller/safety_status', safety, 10)
end = time.time() + duration
last = 0.0
while time.time() < end:
    rclpy.spin_once(node, timeout_sec=0.02)
    if time.time() - last > 0.05:
        publish_scene()
        last = time.time()
f.close()
