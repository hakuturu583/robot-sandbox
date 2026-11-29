# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""OpenArm mock: joint limits and velocity limits enforced on the hardware command."""

import os
import sys
import time
import unittest

import launch_testing
import pytest
import rclpy

sys.path.insert(0, os.path.dirname(__file__))
from common import ARM, HOME, launch_description, TRAJ, wait_ready  # noqa: E402
from safety_tests.helpers import SafetyTestClient, stream_goal  # noqa: E402

J4_MIN = 0.0               # URDF lower limit of openarm_right_joint4
J1_VMAX = 1.0              # joint_limits parameter (URDF allows 16.755 rad/s)


@pytest.mark.launch_test
def generate_test_description():
    return launch_description()


class TestOpenArmSafety(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.c = SafetyTestClient(ARM, traj_topic=TRAJ, name='openarm_safety_test')
        wait_ready(cls.c)

    @classmethod
    def tearDownClass(cls):
        cls.c.destroy_node()
        rclpy.shutdown()

    def tearDown(self):
        self.c.reset_safe_stop()
        stream_goal(self.c, HOME, seconds=2.5, duration=1.5)

    def test_01_joint_limit(self):
        c = self.c
        c.status_history.clear()
        goal = [0.0, 0.0, 0.0, -0.5, 0.0, 0.0, 0.0]  # joint4 lower limit is 0.0
        stream_goal(c, goal, seconds=2.0, duration=1.0)
        self.assertLess(c.references['openarm_right_joint4/position'], -0.1)
        self.assertGreaterEqual(c.hw('openarm_right_joint4'), J4_MIN - 1e-9)
        self.assertGreaterEqual(c.pos('openarm_right_joint4'), J4_MIN - 1e-9)
        self.assertTrue(any(s.get('decision') == 'MODIFY' for s in c.status_history))
        self.assertFalse(c.latched())

    def test_02_velocity_limit(self):
        c = self.c
        start = c.hw('openarm_right_joint1')
        goal = [1.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]   # 1.5 rad in 0.1 s = 15 rad/s requested
        t0 = time.monotonic()
        stream_goal(c, goal, seconds=0.6, duration=0.1)
        elapsed = time.monotonic() - t0
        moved = c.hw('openarm_right_joint1') - start
        self.assertLess(moved, J1_VMAX * (elapsed + 0.1) + 0.02)
        self.assertGreater(moved, 0.2)
        stream_goal(c, goal, seconds=2.0, duration=0.1)
        self.assertAlmostEqual(c.pos('openarm_right_joint1'), 1.5, places=2)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            self.assertIn(info.returncode, (0, -2, -15), f'{info.process_name}: {info.returncode}')
