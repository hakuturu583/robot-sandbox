# PERFORMANCE COMPARISON ONLY: OpenArm mock with a given controllers file and no Dora.
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def _setup(context):
    share = get_package_share_directory('openshell_openarm_example')
    urdf = xacro.process_file(os.path.join(share, 'description', 'openarm_wrapper.urdf.xacro')).toxml()
    ctl = LaunchConfiguration('controllers_file').perform(context)
    names = LaunchConfiguration('controllers').perform(context).split(',')
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf}]),
        Node(package='controller_manager', executable='ros2_control_node', parameters=[ctl]),
        Node(package='controller_manager', executable='spawner',
             arguments=[*names, '--param-file', ctl, '--controller-manager-timeout', '60']),
    ]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('controllers_file'),
                              DeclareLaunchArgument('controllers'),
                              OpaqueFunction(function=_setup)])
