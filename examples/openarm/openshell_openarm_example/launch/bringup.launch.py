# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""OpenArm bringup with the SafetyController in the mandatory command path.

Reuses the official openarm_description xacro (through description/openarm_wrapper.urdf.xacro)
and standard ros2_control nodes. The trajectory controllers are only spawned after the
safety controller is active, because they write its reference interfaces.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('openshell_openarm_example')
    use_fake = LaunchConfiguration('use_fake_hardware')
    controllers = LaunchConfiguration('controllers_file')

    robot_description = ParameterValue(Command([
        'xacro ', PathJoinSubstitution([share, 'description', 'openarm_wrapper.urdf.xacro']),
        ' use_fake_hardware:=', use_fake,
        ' robot_preset:=', LaunchConfiguration('robot_preset'),
        ' right_can_interface:=', LaunchConfiguration('right_can_interface'),
        ' left_can_interface:=', LaunchConfiguration('left_can_interface'),
    ]), value_type=str)

    def spawner(*names):
        return Node(
            package='controller_manager', executable='spawner',
            arguments=[*names, '--param-file', controllers,
                       '--controller-manager-timeout', '60'],
            output='screen')

    safety = spawner('joint_state_broadcaster', 'safety_controller')

    return LaunchDescription([
        DeclareLaunchArgument('use_fake_hardware', default_value='true'),
        DeclareLaunchArgument('robot_preset', default_value='default_bimanual'),
        DeclareLaunchArgument('right_can_interface', default_value='can0'),
        DeclareLaunchArgument('left_can_interface', default_value='can1'),
        DeclareLaunchArgument(
            'controllers_file', default_value=os.path.join(share, 'config', 'controllers.yaml')),
        DeclareLaunchArgument('rviz', default_value='false'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}], output='screen'),
        # Trusted control process: controller_manager + safety controller + hardware plugin.
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[controllers], output='screen'),
        safety,
        RegisterEventHandler(OnProcessExit(target_action=safety, on_exit=[
            spawner('left_arm_controller', 'right_arm_controller',
                    'left_gripper_controller', 'right_gripper_controller')])),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', os.path.join(share, 'rviz', 'openarm.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
