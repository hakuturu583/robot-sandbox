# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""OpenArm on real hardware (openarm_hardware/OpenArmHW over CAN).

NOT TESTED in this repository. Requires openarm_hardware + openarm_can, a configured CAN
interface, a clear workspace, an independent emergency stop and the manufacturer's
initialisation procedure. Refuses to start unless confirm_real_hardware:=true is given by
an administrator.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, Shutdown)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _check(context):
    if LaunchConfiguration('confirm_real_hardware').perform(context) != 'true':
        return [LogInfo(msg='Refusing to start real OpenArm hardware: pass '
                            'confirm_real_hardware:=true after the safety checklist in README.md'),
                Shutdown(reason='real hardware not confirmed')]
    share = get_package_share_directory('openshell_openarm_example')
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'bringup.launch.py')),
        launch_arguments={'use_fake_hardware': 'false',
                          'right_can_interface': LaunchConfiguration('right_can_interface'),
                          'left_can_interface': LaunchConfiguration('left_can_interface'),
                          'rviz': LaunchConfiguration('rviz')}.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('confirm_real_hardware', default_value='false'),
        DeclareLaunchArgument('right_can_interface', default_value='can0'),
        DeclareLaunchArgument('left_can_interface', default_value='can1'),
        DeclareLaunchArgument('rviz', default_value='false'),
        OpaqueFunction(function=_check),
    ])
