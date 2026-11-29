# Development-only RViz visualisation of a running OpenArm robot sandbox.
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
import xacro

HERE = os.path.dirname(os.path.abspath(__file__))


def generate_launch_description():
    share = get_package_share_directory('openshell_openarm_example')
    urdf = xacro.process_file(os.path.join(share, 'description',
                                           'openarm_wrapper.urdf.xacro')).toxml()
    return LaunchDescription([
        # ghost robot: requested pose (JTC output) under TF prefix "requested/"
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='requested_state_publisher',
             parameters=[{'robot_description': urdf, 'frame_prefix': 'requested/'}],
             remappings=[('joint_states', '/requested/joint_states'),
                         ('robot_description', '/requested/robot_description')]),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'world', '--child-frame-id', 'requested/world']),
        ExecuteProcess(cmd=['python3', os.path.join(HERE, 'viz_helper.py')], output='screen'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(HERE, 'openarm_safety.rviz')]),
    ])
