# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""OpenArm mock bringup: controller chain, normal trajectories reach the hardware."""

import os
import sys
import unittest

import launch_testing
import pytest
import rclpy

sys.path.insert(0, os.path.dirname(__file__))
from common import ARM, FINGER, GRIPPER_TRAJ, LEFT_ARM, launch_description, TRAJ, wait_ready  # noqa: E402
from safety_tests.helpers import SafetyTestClient, stream_goal  # noqa: E402


@pytest.mark.launch_test
def generate_test_description():
    return launch_description()


class TestBringup(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.c = SafetyTestClient(ARM, traj_topic=TRAJ, name='openarm_bringup_test')
        cls.g = SafetyTestClient(FINGER, traj_topic=GRIPPER_TRAJ,
                                 name='openarm_gripper_test')
        wait_ready(cls.c)

    @classmethod
    def tearDownClass(cls):
        cls.c.destroy_node()
        cls.g.destroy_node()
        rclpy.shutdown()

    def test_01_safety_owns_all_hardware_command_interfaces(self):
        # position, velocity and effort of every joint are claimed by the safety controller:
        # the JTC only writes position references.
        for j in ARM + FINGER + LEFT_ARM:
            for iface in ('position', 'velocity', 'effort'):
                self.assertIn(f'{j}/{iface}', self.c.hw_commands)
                self.assertIn(f'{j}/{iface}', self.c.references)

    def test_02_arm_trajectory_reaches_hardware(self):
        c = self.c
        goal = [0.3, 0.2, 0.1, 0.4, -0.2, 0.1, 0.3]
        stream_goal(c, goal, seconds=2.5, duration=1.5)
        for j, g in zip(ARM, goal):
            self.assertAlmostEqual(c.pos(j), g, places=2, msg=j)
            self.assertAlmostEqual(c.hw(j), g, places=2, msg=j)
        self.assertFalse(c.latched())
        stream_goal(c, [0.0] * 7, seconds=2.5, duration=1.5)

    def test_03_gripper_trajectory(self):
        g = self.g
        stream_goal(g, [-0.3], seconds=2.0, duration=1.0)
        self.assertAlmostEqual(g.pos(FINGER[0]), -0.3, places=2)
        stream_goal(g, [0.0], seconds=1.5, duration=1.0)

    def test_04_velocity_and_effort_commands_held(self):
        c = self.c
        c.spin_for(0.5)
        for j in ARM:
            self.assertEqual(c.hw(j, 'velocity'), 0.0)
            self.assertEqual(c.hw(j, 'effort'), 0.0)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            self.assertIn(info.returncode, (0, -2, -15), f'{info.process_name}: {info.returncode}')
