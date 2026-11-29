# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Test client for SafetyController integration tests.

Observes three independent signals:
  * /joint_states                                  (hardware state interfaces)
  * /controller_manager/introspection_data/full    (actual hardware COMMAND interface values)
  * /<safety_controller>/status                    (safety decision / diagnostics)
"""

import math
import time

from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import ListControllers, SwitchController
from diagnostic_msgs.msg import DiagnosticArray
from safety_msgs.msg import SafetyStatus
from pal_statistics_msgs.msg import Statistics
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class SafetyTestClient(Node):

    def __init__(self, joints, safety='safety_controller', traj_topic='/arm_controller/joint_trajectory',
                 name='safety_test_client'):
        super().__init__(name)
        self.joints = list(joints)
        self.safety = safety
        self.positions = {}
        self.hw_commands = {}
        self.references = {}
        self.status = {}
        self.status_level = None
        self.status_history = []
        self.create_subscription(JointState, '/joint_states', self._on_js, 10)
        # The controller_manager publishes introspection data best-effort.
        self.create_subscription(
            Statistics, '/controller_manager/introspection_data/full', self._on_stats,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(DiagnosticArray, f'/{safety}/status', self._on_status, 10)
        self.safety_status = []
        self.create_subscription(SafetyStatus, f'/{safety}/safety_status',
                                 lambda m: self.safety_status.append(m), 50)
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.traj_pub = self.create_publisher(JointTrajectory, traj_topic, qos)
        self.fwd_pub = self.create_publisher(Float64MultiArray, '/forward_controller/commands', qos)
        self.list_cli = self.create_client(ListControllers, '/controller_manager/list_controllers')
        self.switch_cli = self.create_client(
            SwitchController, '/controller_manager/switch_controller')
        self.reset_cli = self.create_client(Trigger, f'/{safety}/reset_safe_stop')

    # ------------------------------------------------------------------ callbacks
    def _on_js(self, msg):
        for n, p in zip(msg.name, msg.position):
            self.positions[n] = p

    def _on_stats(self, msg):
        for s in msg.statistics:
            if s.name.startswith('command_interface.'):
                key = s.name[len('command_interface.'):]
                if key.endswith('.is_limited'):
                    continue
                if key.startswith(self.safety + '/'):
                    self.references[key[len(self.safety) + 1:]] = s.value
                else:
                    self.hw_commands[key] = s.value

    def _on_status(self, msg):
        if not msg.status:
            return
        st = msg.status[0]
        self.status = {kv.key: kv.value for kv in st.values}
        self.status_level = st.level
        self.status_history.append(dict(self.status))

    # ------------------------------------------------------------------ helpers
    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def wait_for(self, predicate, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
            try:
                if predicate():
                    return True
            except (KeyError, ValueError):
                pass
        return False

    def call(self, client, request, timeout=10.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'service {client.srv_name} not available')
        fut = client.call_async(request)
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
        if not fut.done():
            raise RuntimeError(f'service {client.srv_name} timed out')
        return fut.result()

    def controller_states(self):
        res = self.call(self.list_cli, ListControllers.Request())
        return {c.name: c.state for c in res.controller}

    def wait_controllers(self, expected, timeout=30.0):
        def ok():
            st = self.controller_states()
            return all(st.get(k) == v for k, v in expected.items())
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                if ok():
                    return True
            except RuntimeError:
                pass
            self.spin_for(0.5)
        return False

    def switch(self, activate=(), deactivate=(), strict=True, only_needed=False):
        if only_needed:
            st = self.controller_states()
            activate = [c for c in activate if st.get(c) != 'active']
            deactivate = [c for c in deactivate if st.get(c) == 'active']
            if not activate and not deactivate:
                return True
        req = SwitchController.Request()
        req.activate_controllers = list(activate)
        req.deactivate_controllers = list(deactivate)
        req.strictness = SwitchController.Request.STRICT if strict else \
            SwitchController.Request.BEST_EFFORT
        req.activate_asap = True
        req.timeout.sec = 5
        return self.call(self.switch_cli, req).ok

    def reset_safe_stop(self):
        res = self.call(self.reset_cli, Trigger.Request())
        self.spin_for(0.2)
        return res.success

    def send_trajectory(self, positions, duration=1.0, stamp=None):
        msg = JointTrajectory()
        if stamp is not None:
            msg.header.stamp = stamp
        msg.joint_names = self.joints
        pt = JointTrajectoryPoint()
        pt.positions = [float(p) for p in positions]
        sec = int(duration)
        pt.time_from_start = Duration(sec=sec, nanosec=int((duration - sec) * 1e9))
        msg.points = [pt]
        self.traj_pub.publish(msg)

    def stream_trajectory(self, positions, seconds, duration=1.0, rate=20.0):
        """Send the same goal repeatedly (anchored at the same start stamp) like an agent."""
        start = self.get_clock().now().to_msg()
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.send_trajectory(positions, duration, stamp=start)
            self.spin_for(1.0 / rate)

    def send_forward(self, values):
        self.fwd_pub.publish(Float64MultiArray(data=[float(v) for v in values]))

    def pos(self, joint):
        return self.positions[joint]

    def hw(self, joint, iface='position'):
        return self.hw_commands[f'{joint}/{iface}']

    def decision(self):
        return self.status.get('decision')

    def latched(self):
        return self.status.get('safe_stop_latched') == 'true'


def finite(x):
    return x is not None and math.isfinite(x)


def stream_goal(client, goal, seconds, duration, rate=20.0):
    """Agent-like command streaming: fresh header stamp on every message, same absolute
    goal time (so a watchdog sees a live command source and the motion still converges)."""
    t_goal = time.monotonic() + duration
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        remaining = max(t_goal - time.monotonic(), 0.05)
        client.send_trajectory(goal, remaining, stamp=client.get_clock().now().to_msg())
        client.spin_for(1.0 / rate)
