"""The MPC tracker: it tracks the base-frame target on /align/target_pose."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command, FindExecutable
from launch_ros.actions import Node


def load_file(package_name, file_path):
    absolute_file_path = os.path.join(get_package_share_directory(package_name), file_path)
    with open(absolute_file_path, 'r') as file:
        return file.read()


def generate_launch_description():
    config_file = os.path.join(
        get_package_share_directory('spine_controller'), 'config', 'controller_config.yaml')

    robot_description = {'robot_description': Command([
        FindExecutable(name='xacro'), ' ',
        os.path.join(get_package_share_directory('elfin10_l_ros2_gazebo'), 'urdf', 'elfin10_l.urdf.xacro'),
        ' use_fake_hardware:=false',
        ' use_real_hardware:=true',
    ])}
    robot_description_semantic = {
        'robot_description_semantic': load_file('elfin10_l_ros2_moveit2', 'config/elfin10_l.srdf')
    }

    mpc_node = Node(
        package='spine_controller',
        executable='mpc_tracker',
        name='mpc_tracking',
        output='screen',
        parameters=[config_file, robot_description, robot_description_semantic],
    )
    return LaunchDescription([mpc_node])
