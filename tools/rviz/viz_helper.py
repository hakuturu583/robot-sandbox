#!/usr/bin/env python3
# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""RViz helper (trusted side, development only).

* /requested/joint_states: what the JointTrajectoryController asks for (its `output` = the
  values it writes to the SafetyController's reference interfaces). A second
  robot_state_publisher renders it as a translucent "ghost" robot under TF prefix requested/.
* /rsb_viz/markers: SafetyController decision as a large colored label, and the joint4
  lower limit as a red plane.
"""

import rclpy
from control_msgs.msg import JointTrajectoryControllerState
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker, MarkerArray

COLORS = {'ALLOW': (0.18, 0.62, 0.28), 'MODIFY': (0.18, 0.44, 0.84),
          'REJECT': (0.91, 0.57, 0.18), 'SAFE_STOP': (0.84, 0.23, 0.18)}
LABEL = {'ALLOW': 'ALLOW  - command passed', 'MODIFY': 'MODIFY - command limited',
         'REJECT': 'REJECT - command discarded', 'SAFE_STOP': 'SAFE STOP - holding position'}


class Helper(Node):

    def __init__(self):
        super().__init__('rsb_viz_helper')
        self.req = self.create_publisher(JointState, '/requested/joint_states', 10)
        self.mk = self.create_publisher(MarkerArray, '/rsb_viz/markers', 10)
        self.last = {}
        self.create_subscription(JointTrajectoryControllerState, '/arm_controller/controller_state',
                                 self.on_state, 10)
        self.create_subscription(DiagnosticArray, '/safety_controller/status', self.on_status, 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 10)
        self.status = {}
        self.create_timer(0.1, self.publish_markers)

    def on_js(self, msg):
        # joints not handled by the arm JTC (gripper) follow the real state in the ghost
        for n, p in zip(msg.name, msg.position):
            if 'finger' in n:
                self.last[n] = p

    def on_state(self, msg):
        pt = msg.output if len(msg.output.positions) else msg.reference
        for n, p in zip(msg.joint_names, pt.positions):
            self.last[n] = p
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = list(self.last)
        js.position = [self.last[n] for n in js.name]
        self.req.publish(js)

    def on_status(self, msg):
        if msg.status:
            self.status = {kv.key: kv.value for kv in msg.status[0].values}

    def publish_markers(self):
        s = self.status
        d = 'SAFE_STOP' if s.get('safe_stop_latched') == 'true' else s.get('decision', 'ALLOW')
        r, g, b = COLORS.get(d, (0.5, 0.5, 0.5))
        now = self.get_clock().now().to_msg()
        arr = MarkerArray()

        t = Marker()
        t.header.frame_id = 'world'
        t.header.stamp = now
        t.ns, t.id, t.type, t.action = 'safety', 0, Marker.TEXT_VIEW_FACING, Marker.ADD
        t.pose.position.x, t.pose.position.y, t.pose.position.z = 0.0, -0.3, 0.22
        t.pose.orientation.w = 1.0
        t.scale.z = 0.07
        t.color.r, t.color.g, t.color.b, t.color.a = r, g, b, 1.0
        t.text = 'SafetyController: ' + LABEL.get(d, d)
        arr.markers.append(t)

        e = Marker()
        e.header = t.header
        e.ns, e.id, e.type, e.action = 'safety', 1, Marker.TEXT_VIEW_FACING, Marker.ADD
        e.pose.position.x, e.pose.position.y, e.pose.position.z = 0.0, -0.3, 0.14
        e.pose.orientation.w = 1.0
        e.scale.z = 0.04
        e.color.r = e.color.g = e.color.b = 0.95
        e.color.a = 1.0
        e.text = f"last event: {s.get('last_event', '-')}"
        arr.markers.append(e)

        lim = Marker()  # joint4 lower limit (0.0 rad): the elbow cannot bend beyond straight
        lim.header.frame_id = 'openarm_right_link3'
        lim.header.stamp = now
        lim.ns, lim.id, lim.type, lim.action = 'limit', 2, Marker.TEXT_VIEW_FACING, Marker.ADD
        lim.pose.position.z = -0.10
        lim.pose.position.x = 0.12
        lim.pose.orientation.w = 1.0
        lim.scale.z = 0.03
        lim.color.r, lim.color.g, lim.color.b, lim.color.a = 1.0, 0.45, 0.4, 1.0
        lim.text = 'joint4 limit: 0.0 .. 2.44 rad'
        arr.markers.append(lim)
        self.mk.publish(arr)


def main():
    rclpy.init()
    rclpy.spin(Helper())


if __name__ == '__main__':
    main()
