# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""OpenArm mock: command interruption -> safe stop (hold), trusted reset, resume."""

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


@pytest.mark.launch_test
def generate_test_description():
    return launch_description()


class TestOpenArmWatchdog(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.c = SafetyTestClient(ARM, traj_topic=TRAJ, name='openarm_watchdog_test')
        wait_ready(cls.c)

    @classmethod
    def tearDownClass(cls):
        cls.c.destroy_node()
        rclpy.shutdown()

    def test_01_interruption_safe_stop_and_reset(self):
        c = self.c
        goal = [0.8, 0.0, 0.0, 0.8, 0.0, 0.0, 0.0]
        stream_goal(c, goal, seconds=0.4, duration=3.0)   # sender "crashes" mid-motion
        t_stop = time.monotonic()
        self.assertTrue(c.wait_for(lambda: c.latched(), 3.0))
        self.assertLess(time.monotonic() - t_stop, 1.5)
        held = c.hw('openarm_right_joint1')
        c.spin_for(1.5)
        self.assertAlmostEqual(c.hw('openarm_right_joint1'), held, places=6)
        self.assertLess(held, 0.7)
        # A new command does not clear the latch; only the trusted reset does.
        stream_goal(c, HOME, seconds=0.5, duration=2.0)
        self.assertTrue(c.latched())
        self.assertTrue(c.reset_safe_stop())
        stream_goal(c, HOME, seconds=3.0, duration=2.0)
        self.assertFalse(c.latched())
        self.assertAlmostEqual(c.pos('openarm_right_joint1'), 0.0, places=2)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            self.assertIn(info.returncode, (0, -2, -15), f'{info.process_name}: {info.returncode}')
