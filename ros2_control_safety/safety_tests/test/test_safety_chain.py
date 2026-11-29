# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Integration test: JTC -> SafetyController -> mock hardware (controller_manager)."""

import math
import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
import pytest
import rclpy

from safety_tests.helpers import SafetyTestClient

JOINTS = ['joint1', 'joint2']
LIMIT_J2 = 0.9       # <ros2_control> command_interface max (tighter than URDF 1.0)
VMAX_J1 = 1.0        # URDF velocity limit


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory('safety_tests')
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(share, 'launch', 'two_joint.launch.py'))),
        launch_testing.actions.ReadyToTest(),
    ])


class TestSafetyChain(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.c = SafetyTestClient(JOINTS)
        assert cls.c.wait_controllers({
            'safety_controller': 'active', 'arm_controller': 'active',
            'forward_controller': 'inactive', 'bypass_controller': 'inactive'}, timeout=60.0)
        assert cls.c.wait_for(lambda: 'joint1/position' in cls.c.hw_commands, 10.0)

    @classmethod
    def tearDownClass(cls):
        cls.c.destroy_node()
        rclpy.shutdown()

    def go_home(self):
        c = self.c
        self.assertTrue(c.switch(activate=['arm_controller'], deactivate=['forward_controller'],
                                 only_needed=True))
        c.reset_safe_stop()
        c.send_trajectory([0.0, 0.0], 2.0)
        self.assertTrue(c.wait_for(
            lambda: abs(c.pos('joint1')) < 1e-3 and abs(c.pos('joint2')) < 1e-3, 6.0))

    def test_01_chain_and_mandatory_path(self):
        st = self.c.controller_states()
        self.assertEqual(st['safety_controller'], 'active')
        self.assertEqual(st['arm_controller'], 'active')
        # The JTC writes the safety controller's reference interfaces, not the hardware.
        self.assertIn('joint1/position', self.c.references)

    def test_02_normal_trajectory_reaches_hardware(self):
        c = self.c
        c.send_trajectory([0.3, -0.2], 1.0)
        self.assertTrue(c.wait_for(
            lambda: abs(c.pos('joint1') - 0.3) < 1e-3 and abs(c.pos('joint2') + 0.2) < 1e-3, 6.0))
        self.assertTrue(c.wait_for(
            lambda: abs(c.hw('joint1') - 0.3) < 1e-3 and abs(c.hw('joint2') + 0.2) < 1e-3, 3.0))
        c.spin_for(0.3)
        self.assertIn(c.decision(), ('ALLOW', 'MODIFY'))
        self.assertFalse(c.latched())
        self.go_home()

    def test_03_joint_limit_is_enforced(self):
        c = self.c
        c.status_history.clear()
        c.send_trajectory([0.0, 1.5], 4.0)  # beyond the 0.9 rad <ros2_control> limit
        c.spin_for(5.0)
        self.assertGreater(c.references['joint2/position'], LIMIT_J2 + 0.1,
                           'upstream controller requested more than the limit')
        self.assertLessEqual(c.hw('joint2'), LIMIT_J2 + 1e-9, 'hardware command exceeded limit')
        self.assertLessEqual(c.pos('joint2'), LIMIT_J2 + 1e-9)
        self.assertGreater(c.pos('joint2'), LIMIT_J2 - 1e-3)
        self.assertTrue(any(s.get('decision') == 'MODIFY' for s in c.status_history))
        self.assertFalse(c.latched())
        # Structured feedback: the event names the joint, the requested and applied value.
        ev = [e for m in c.safety_status for e in m.events
              if e.code_name == 'POSITION_LIMIT' and e.joint == 'joint2']
        self.assertTrue(ev, 'no POSITION_LIMIT event in ~/safety_status')
        self.assertGreater(ev[-1].requested, LIMIT_J2 + 0.1)
        self.assertAlmostEqual(ev[-1].applied, LIMIT_J2, places=6)
        self.assertEqual(ev[-1].interface, 'position')
        last = c.safety_status[-1]
        self.assertEqual(list(last.joint_names), JOINTS)
        self.assertAlmostEqual(last.applied[1], LIMIT_J2, places=6)
        self.go_home()

    def test_04_rate_limit(self):
        c = self.c
        start = c.pos('joint1')
        t0 = time.monotonic()
        c.send_trajectory([1.0, 0.0], 0.05)  # demands ~20 rad/s, limit is 1.0 rad/s
        samples = []
        end = t0 + 2.0
        while time.monotonic() < end:
            c.spin_for(0.05)
            samples.append((time.monotonic() - t0, c.hw('joint1')))
        # After 0.5 s the commanded position may have moved at most 0.5 rad (+ latency slack).
        at_half = [p for t, p in samples if 0.45 < t < 0.55]
        self.assertTrue(at_half)
        self.assertLess(max(at_half) - start, VMAX_J1 * 0.55 + 0.02)
        # Implied velocity between samples never exceeds the limit by more than jitter.
        for (t1, p1), (t2, p2) in zip(samples, samples[1:]):
            if t2 - t1 > 0.03:
                self.assertLess(abs(p2 - p1) / (t2 - t1), VMAX_J1 * 1.5)
        self.assertTrue(c.wait_for(lambda: abs(c.pos('joint1') - 1.0) < 1e-3, 4.0))
        self.assertFalse(c.latched())
        self.go_home()

    def test_05_nan_rejected_then_escalated(self):
        c = self.c
        self.assertTrue(c.switch(activate=['forward_controller'], deactivate=['arm_controller']))
        c.send_forward([c.hw('joint1'), c.hw('joint2')])
        c.spin_for(0.3)
        before = c.hw('joint1')
        c.status_history.clear()
        c.safety_status.clear()
        c.send_forward([float('nan'), 0.0])
        self.assertTrue(c.wait_for(lambda: any(
            s.get('decision') in ('REJECT', 'SAFE_STOP') for s in c.status_history), 3.0))
        c.spin_for(0.5)
        self.assertTrue(math.isfinite(c.hw('joint1')), 'NaN reached the hardware')
        self.assertAlmostEqual(c.hw('joint1'), before, places=6)
        # The REJECT is reported immediately on ~/safety_status (not only at 10 Hz).
        rej = [m for m in c.safety_status if m.decision_name in ('REJECT', 'SAFE_STOP')]
        self.assertTrue(rej)
        self.assertTrue(any(e.code_name == 'NON_FINITE_COMMAND' and e.joint == 'joint1'
                            for e in rej[0].events))
        # Persistent invalid input escalates to a latched SAFE_STOP.
        self.assertTrue(c.wait_for(lambda: c.latched(), 3.0))
        # A valid command alone does not clear the latch ...
        c.send_forward([0.0, 0.0])
        c.spin_for(0.5)
        self.assertTrue(c.latched())
        # ... neither does switching upstream controllers (which re-activates the safety
        # controller in chained mode).
        self.assertTrue(c.switch(activate=['arm_controller'], deactivate=['forward_controller']))
        c.spin_for(0.5)
        self.assertTrue(c.latched(), 'controller switch cleared the safe stop latch')
        # ... only the trusted reset service does.
        self.assertTrue(c.reset_safe_stop())
        self.assertTrue(c.wait_for(lambda: not c.latched(), 3.0))
        self.go_home()

    def test_06_inf_rejected(self):
        c = self.c
        self.assertTrue(c.switch(activate=['forward_controller'], deactivate=['arm_controller']))
        c.send_forward([c.hw('joint1'), c.hw('joint2')])
        c.spin_for(0.3)
        c.send_forward([0.0, float('inf')])
        c.spin_for(0.5)
        self.assertTrue(math.isfinite(c.hw('joint2')))
        self.assertLessEqual(abs(c.hw('joint2')), LIMIT_J2)
        self.go_home()

    def test_07_bypass_is_refused(self):
        c = self.c
        # Hardware command interfaces are exclusively claimed by the safety controller.
        self.assertFalse(c.switch(activate=['bypass_controller']))
        st = c.controller_states()
        self.assertEqual(st['bypass_controller'], 'inactive')
        # The safety controller cannot be stopped while an upstream controller uses it.
        self.assertFalse(c.switch(deactivate=['safety_controller']))
        self.assertEqual(c.controller_states()['safety_controller'], 'active')
        # Switching upstream controllers keeps the safety path.
        self.assertTrue(c.switch(activate=['forward_controller'], deactivate=['arm_controller']))
        self.assertEqual(c.controller_states()['safety_controller'], 'active')
        c.send_forward([c.hw('joint1'), c.hw('joint2')])
        c.spin_for(0.3)
        c.send_forward([0.2, 5.0])
        c.spin_for(1.0)
        self.assertLessEqual(c.hw('joint2'), LIMIT_J2 + 1e-9)
        self.go_home()

    def test_08_safety_stop_holds_hardware(self):
        c = self.c
        c.send_trajectory([0.4, 0.0], 1.0)
        self.assertTrue(c.wait_for(lambda: abs(c.pos('joint1') - 0.4) < 1e-3, 5.0))
        # Stopping the safety controller (with its upstream) leaves a hold command.
        self.assertTrue(c.switch(deactivate=['arm_controller', 'safety_controller']))
        c.spin_for(1.0)
        self.assertAlmostEqual(c.pos('joint1'), 0.4, places=3)
        # Without the safety controller the trajectory controller cannot be started.
        self.assertFalse(c.switch(activate=['arm_controller']))
        self.assertTrue(c.switch(activate=['safety_controller', 'arm_controller']))
        self.go_home()

    def test_09_diagnostics_report_timing(self):
        c = self.c
        c.spin_for(1.0)
        for k in ('update_p99_us', 'update_max_us', 'filter.finite.p99_us', 'cycles'):
            self.assertIn(k, c.status)
        self.assertGreater(float(c.status['cycles']), 100)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        # spawners exit 0; ros2_control_node / rsp are terminated by SIGINT (-2) or 0.
        for info in proc_info:
            self.assertIn(info.returncode, (0, -2, -15), f'{info.process_name}: {info.returncode}')
