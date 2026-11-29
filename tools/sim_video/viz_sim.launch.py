# Development-only RViz view of the MuJoCo pick-and-place (runs next to robot-control).
# Everything on simulation time (/clock from the simulator).
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
import xacro

HERE = os.path.dirname(os.path.abspath(__file__))
RVIZ_TOOLS = '/viz'   # tools/rviz (ghost helper), mounted
SIM = {'use_sim_time': True}


def generate_launch_description():
    share = get_package_share_directory('openshell_openarm_example')
    # Same kinematics and visuals as the simulated robot (only ros2_control differs).
    urdf = xacro.process_file(os.path.join(share, 'description',
                                           'openarm_wrapper.urdf.xacro')).toxml()
    return LaunchDescription([
        # ghost robot: the pose the application requested, under TF prefix "requested/"
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='requested_state_publisher',
             parameters=[{'robot_description': urdf, 'frame_prefix': 'requested/', **SIM}],
             remappings=[('joint_states', '/requested/joint_states'),
                         ('robot_description', '/requested/robot_description')]),
        Node(package='tf2_ros', executable='static_transform_publisher', parameters=[SIM],
             arguments=['--frame-id', 'world', '--child-frame-id', 'requested/world']),
        ExecuteProcess(cmd=['python3', os.path.join(RVIZ_TOOLS, 'viz_helper.py'),
                            '--ros-args', '-p', 'use_sim_time:=true'], output='screen'),
        Node(package='rviz2', executable='rviz2', parameters=[SIM],
             arguments=['-d', os.path.join(HERE, 'sim.rviz')]),
    ])
