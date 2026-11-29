#!/usr/bin/env python3
# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""RViz helper (trusted side, development only).

* /requested/joint_states: the pose the AI agent asked for = the goal (last point) of the
  most recent JointTrajectory received on /{left,right}_arm_controller/joint_trajectory
  (i.e. what came out of the Dora bridge). A second robot_state_publisher publishes TF
  under `requested/`. Non-finite requests (NaN) are not drawn.
* /rsb_viz/ghost: the arm meshes at the *requested* pose, drawn in translucent orange
  (MESH_RESOURCE markers locked to the requested/ frames), so that "what the AI asked for"
  and "what the robot actually does" are visually distinct.
"""

import os
import xml.etree.ElementTree as ET

from geometry_msgs.msg import Point, Pose, Quaternion
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory
from visualization_msgs.msg import Marker, MarkerArray

GHOST = (1.0, 0.55, 0.05, 0.55)
# Show the ghost only when the request differs from the actual pose by more than this
# [rad]. In the MuJoCo simulation the position actuators sag (and the application commands
# beyond the target to compensate), so tools/sim_video uses a larger threshold.
GHOST_THRESHOLD = float(os.environ.get('RSB_GHOST_THRESHOLD', '0.03'))


def rpy_to_quat(r, p, y):
    import math
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    return Quaternion(x=sr * cp * cy - cr * sp * sy, y=cr * sp * cy + sr * cp * sy,
                      z=cr * cp * sy - sr * sp * cy, w=cr * cp * cy + sr * sp * sy)


class Helper(Node):

    def __init__(self):
        super().__init__('rsb_viz_helper')
        self.req = self.create_publisher(JointState, '/requested/joint_states', 10)
        self.ghost = self.create_publisher(MarkerArray, '/rsb_viz/ghost', 10)
        self.last = {}
        self.actual = {}
        self.markers = None
        for side in ('left', 'right'):
            self.create_subscription(JointTrajectory, f'/{side}_arm_controller/joint_trajectory',
                                     self.on_goal, 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 10)
        self.create_subscription(
            String, '/robot_description', self.on_description,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(0.1, self.publish_ghost)
        self.create_timer(0.02, self.publish_requested)

    def on_description(self, msg):
        root = ET.fromstring(msg.data)
        arr = MarkerArray()
        i = 0
        for link in root.findall('link'):
            name = link.get('name')
            if not (name.startswith('openarm_left_') or name.startswith('openarm_right_')):
                continue
            if name.endswith('_base_link') and 'ee' not in name:
                continue  # the arm base is fixed to the body: no ghost needed
            for vis in link.findall('visual'):
                mesh = vis.find('geometry/mesh')
                if mesh is None:
                    continue
                m = Marker()
                m.header.frame_id = 'requested/' + name
                side = 'left' if name.startswith('openarm_left_') else 'right'
                m.ns, m.id, m.type, m.action = 'ghost_' + side, i, Marker.MESH_RESOURCE, Marker.ADD
                i += 1
                o = vis.find('origin')
                xyz = [float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()]
                rpy = [float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()]
                m.pose = Pose(position=Point(x=xyz[0], y=xyz[1], z=xyz[2]),
                              orientation=rpy_to_quat(*rpy))
                sc = [float(v) for v in mesh.get('scale', '1 1 1').split()]
                m.scale.x, m.scale.y, m.scale.z = sc
                m.mesh_resource = mesh.get('filename')
                m.mesh_use_embedded_materials = False
                m.color.r, m.color.g, m.color.b, m.color.a = GHOST
                m.frame_locked = True
                arr.markers.append(m)
        self.markers = arr
        self.get_logger().info(f'ghost: {len(arr.markers)} meshes')

    def on_js(self, msg):
        self.actual.update(zip(msg.name, msg.position))
        for n, p in zip(msg.name, msg.position):
            if 'finger' in n or n not in self.last:
                self.last[n] = p

    def on_goal(self, msg):
        if not msg.points:
            return
        pos = msg.points[-1].positions
        if len(pos) != len(msg.joint_names) or any(p != p or abs(p) > 1e3 for p in pos):
            return  # malformed / NaN: never reaches the robot, not drawn either
        for n, p in zip(msg.joint_names, pos):
            self.last[n] = p

    def publish_requested(self):
        if not self.last:
            return
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = list(self.last)
        js.position = [self.last[n] for n in js.name]
        self.req.publish(js)

    def deviates(self, side):
        names = [f'openarm_{side}_joint{i}' for i in range(1, 8)]
        return any(abs(self.last.get(n, 0.0) - self.actual.get(n, 0.0)) > GHOST_THRESHOLD
                   for n in names)

    def publish_ghost(self):
        # Only show the orange ghost of an arm while the request differs from what the
        # robot actually does; otherwise it would just tint the real arm.
        if self.markers is not None:
            now = self.get_clock().now().to_msg()
            show = {side: self.deviates(side) for side in ('left', 'right')}
            for m in self.markers.markers:
                m.header.stamp = now
                m.action = Marker.ADD
                m.color.a = GHOST[3] if show[m.ns.split('_')[1]] else 0.0
            self.ghost.publish(self.markers)


def main():
    rclpy.init()
    rclpy.spin(Helper())


if __name__ == '__main__':
    main()
