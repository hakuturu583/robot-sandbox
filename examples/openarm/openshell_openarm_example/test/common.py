# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Shared launch description and client setup for the OpenArm example tests."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions

ARM = [f'openarm_right_joint{i}' for i in range(1, 8)]
FINGER = ['openarm_right_finger_joint1']
HOME = [0.0] * 7


def launch_description():
    share = get_package_share_directory('openshell_openarm_example')
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(share, 'launch', 'mock.launch.py'))),
        launch_testing.actions.ReadyToTest(),
    ])


LEFT_ARM = [f'openarm_left_joint{i}' for i in range(1, 8)]
TRAJ = '/right_arm_controller/joint_trajectory'
GRIPPER_TRAJ = '/right_gripper_controller/joint_trajectory'


def wait_ready(client):
    assert client.wait_controllers({
        'joint_state_broadcaster': 'active', 'safety_controller': 'active',
        'left_arm_controller': 'active', 'right_arm_controller': 'active',
        'left_gripper_controller': 'active', 'right_gripper_controller': 'active'}, timeout=90.0)
    assert client.wait_for(lambda: f'{ARM[0]}/position' in client.hw_commands, 15.0)
