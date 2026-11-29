# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Integration test: watchdog (command interruption) and freshness (stale commands).

Both filters use the receipt time of the external command recorded by the trusted
ingress monitor, not the control loop: the JTC keeps writing references every cycle.
"""

import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
import pytest
import rclpy

from safety_tests.helpers import SafetyTestClient

JOINTS = ['joint1', 'joint2']


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory('safety_tests')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'two_joint.launch.py')),
            launch_arguments={'controllers_file': os.path.join(
                share, 'config', 'two_joint_watchdog.yaml')}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


def stream_goal(c, goal, seconds, duration, rate=20.0):
    """Agent-like streaming: fresh stamp each message, same absolute goal time."""
    t_goal = time.monotonic() + duration
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        remaining = max(t_goal - time.monotonic(), 0.05)
        c.send_trajectory(goal, remaining, stamp=c.get_clock().now().to_msg())
        c.spin_for(1.0 / rate)


class TestWatchdog(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.c = SafetyTestClient(JOINTS, name='watchdog_test_client')
        assert cls.c.wait_controllers(
            {'safety_controller': 'active', 'arm_controller': 'active'}, timeout=60.0)
        assert cls.c.wait_for(lambda: 'joint1/position' in cls.c.hw_commands, 10.0)

    @classmethod
    def tearDownClass(cls):
        cls.c.destroy_node()
        rclpy.shutdown()

    def test_01_streaming_commands_are_executed(self):
        c = self.c
        stream_goal(c, [0.3, 0.1], seconds=1.5, duration=1.0)
        self.assertAlmostEqual(c.pos('joint1'), 0.3, places=2)
        self.assertFalse(c.latched())

    def test_02_command_interruption_triggers_safe_stop(self):
        c = self.c
        c.status_history.clear()
        # Start a long motion, then stop sending (agent crash / Dora disconnect).
        stream_goal(c, [-0.5, 0.0], seconds=0.3, duration=3.0)
        t_stop = time.monotonic()
        self.assertTrue(c.wait_for(lambda: c.latched(), 2.0), 'watchdog did not trigger')
        detect = time.monotonic() - t_stop
        self.assertLess(detect, 1.0)
        self.assertTrue(any(s.get('last_event') == 'WATCHDOG_TIMEOUT' for s in c.status_history)
                        or c.status.get('last_event') in ('WATCHDOG_TIMEOUT', 'LATCHED'))
        held = c.hw('joint1')
        c.spin_for(1.5)  # the JTC keeps interpolating towards -0.5; hardware must hold
        self.assertAlmostEqual(c.hw('joint1'), held, places=6)
        self.assertGreater(c.pos('joint1'), -0.5 + 0.1)

    def test_03_reset_and_resume(self):
        c = self.c
        stream_goal(c, [0.0, 0.0], seconds=0.2, duration=2.0)
        self.assertTrue(c.reset_safe_stop())
        stream_goal(c, [0.0, 0.0], seconds=2.5, duration=2.0)
        self.assertFalse(c.latched())
        self.assertAlmostEqual(c.pos('joint1'), 0.0, places=2)

    def test_04_stale_command_rejected(self):
        c = self.c
        c.reset_safe_stop()
        stream_goal(c, [0.0, 0.0], seconds=0.5, duration=0.2)
        c.status_history.clear()
        before = c.hw('joint1')
        now = c.get_clock().now().nanoseconds
        old = now - 1_000_000_000  # 1 s old: max_age_ms is 200
        stamp = Time(sec=old // 1_000_000_000, nanosec=old % 1_000_000_000)
        c.send_trajectory([0.6, 0.0], 3.0, stamp=stamp)
        c.spin_for(0.15)
        self.assertTrue(any(s.get('last_event') == 'STALE_COMMAND' or
                            s.get('decision') == 'REJECT' for s in c.status_history),
                        f'history: {c.status_history[-3:]}')
        c.spin_for(0.5)
        self.assertAlmostEqual(c.hw('joint1'), before, places=6, msg='stale command executed')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            self.assertIn(info.returncode, (0, -2, -15), f'{info.process_name}: {info.returncode}')
