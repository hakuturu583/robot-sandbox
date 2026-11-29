# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Invalid safety configuration must prevent control from starting.

Cases: unknown filter plugin, gap in the filter numbering (a filter would be skipped).
In both cases the SafetyController must not become active and the trajectory controller
(chained to it) must not be activatable.
"""

import os
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
import launch_testing.markers
import pytest
import rclpy

from safety_tests.helpers import SafetyTestClient


@pytest.mark.launch_test
@launch_testing.parametrize('config', ['two_joint_bad_plugin.yaml', 'two_joint_filter_gap.yaml'])
def generate_test_description(config):
    share = get_package_share_directory('safety_tests')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'two_joint.launch.py')),
            launch_arguments={
                'controllers_file': os.path.join(share, 'config', config),
                'spawn_upstream': 'true'}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestStartupRefusal(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.c = SafetyTestClient(['joint1', 'joint2'], name='refusal_test_client')

    @classmethod
    def tearDownClass(cls):
        cls.c.destroy_node()
        rclpy.shutdown()

    def test_safety_controller_not_active(self, proc_output):
        c = self.c
        self.assertTrue(c.wait_controllers({'joint_state_broadcaster': 'active'}, 60.0))
        c.spin_for(3.0)
        st = c.controller_states()
        self.assertNotEqual(st.get('safety_controller'), 'active')

    def test_upstream_cannot_start(self):
        c = self.c
        # The spawner of arm_controller fails to activate it; a manual switch must fail too.
        c.spin_for(3.0)
        self.assertFalse(c.switch(activate=['arm_controller']))
        self.assertNotEqual(c.controller_states().get('arm_controller'), 'active')
