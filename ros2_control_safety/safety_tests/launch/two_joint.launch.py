# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""Two joint mock robot with JointTrajectoryController chained into the SafetyController."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    assets = get_package_share_directory('safety_test_assets')
    with open(os.path.join(assets, 'urdf', 'two_joint_robot.urdf')) as f:
        robot_description = f.read()
    controllers = LaunchConfiguration('controllers_file').perform(context)
    spawn_upstream = LaunchConfiguration('spawn_upstream').perform(context) == 'true'

    def spawner(*names, inactive=False):
        return Node(
            package='controller_manager', executable='spawner',
            arguments=[*names, '--param-file', controllers, '--controller-manager-timeout', '30',
                       *(['--inactive'] if inactive else [])],
            output='screen')

    safety = spawner('safety_controller')
    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}], output='screen'),
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[controllers], output='screen'),
        spawner('joint_state_broadcaster'),
        # The safety controller first: upstream controllers need its reference interfaces.
        safety,
    ]
    if spawn_upstream:
        nodes.append(RegisterEventHandler(OnProcessExit(target_action=safety, on_exit=[
            spawner('arm_controller'),
            spawner('forward_controller', 'bypass_controller', inactive=True),
        ])))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'controllers_file',
            default_value=os.path.join(
                get_package_share_directory('safety_tests'), 'config',
                'two_joint_controllers.yaml')),
        DeclareLaunchArgument('spawn_upstream', default_value='true'),
        OpaqueFunction(function=_setup),
    ])
