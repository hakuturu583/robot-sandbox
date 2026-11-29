# Copyright 2026 The robot-sandbox Authors
# SPDX-License-Identifier: Apache-2.0
"""OpenArm v2.0 bimanual in MuJoCo (mujoco_ros2_control) with a pick-and-place scene.

Same command path as the mock/real bringup:
  JTCs -> safety_controller (filter chain) -> MujocoSystemInterface -> MuJoCo physics.
The simulator, its services (reset_world, set_free_joint_state, set_pause, ...) and the
object ground truth live in this trusted process; the application only receives the object
poses that runtime_sim.yaml explicitly bridges (/sim/object_states).

Arguments: openarm_mujoco_dir (checkout of enactic/openarm_mujoco, default
$OPENARM_MUJOCO_DIR or /opt/rsb/openarm_mujoco), scene (template in share/sim).
"""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def render_scene(template, openarm_mujoco_dir):
    v2 = os.path.join(os.path.abspath(openarm_mujoco_dir), 'v2')
    if not os.path.isfile(os.path.join(v2, 'pedestal', 'openarm_pedestal.xml')):
        raise RuntimeError(f'openarm_mujoco v2 assets not found in {v2}')
    with open(template, encoding='utf-8') as f:
        xml = f.read().replace('@OPENARM_MUJOCO_V2@', v2)
    out = os.path.join(tempfile.mkdtemp(prefix='rsb_sim_'), 'scene.xml')
    with open(out, 'w', encoding='utf-8') as f:
        f.write(xml)
    return out


def setup(context):
    share = get_package_share_directory('openshell_openarm_example')
    scene = render_scene(
        os.path.join(share, 'sim', LaunchConfiguration('scene').perform(context)),
        LaunchConfiguration('openarm_mujoco_dir').perform(context))
    urdf = xacro.process_file(
        os.path.join(share, 'description', 'openarm_sim.urdf.xacro'),
        mappings={'mujoco_model': scene}).toxml()
    controllers = os.path.join(share, 'config', 'controllers.yaml')
    sim_overlay = os.path.join(share, 'config', 'controllers_sim.yaml')

    def spawner(*names):
        return Node(
            package='controller_manager', executable='spawner',
            arguments=[*names, '--param-file', controllers, '--param-file', sim_overlay,
                       '--controller-manager-timeout', '120'],
            parameters=[{'use_sim_time': True}], output='screen')

    safety = spawner('joint_state_broadcaster', 'safety_controller')
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(urdf, value_type=str),
                          'use_sim_time': True}], output='screen'),
        # Trusted control process: controller_manager + safety controller + MuJoCo.
        Node(package='mujoco_ros2_control', executable='ros2_control_node',
             parameters=[controllers, sim_overlay, {'use_sim_time': True}], output='screen'),
        safety,
        RegisterEventHandler(OnProcessExit(target_action=safety, on_exit=[
            spawner('left_arm_controller', 'right_arm_controller',
                    'left_gripper_controller', 'right_gripper_controller')])),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'openarm_mujoco_dir',
            default_value=os.environ.get('OPENARM_MUJOCO_DIR', '/opt/rsb/openarm_mujoco')),
        DeclareLaunchArgument('scene', default_value='openarm_pick_place.xml.in'),
        OpaqueFunction(function=setup),
    ])
