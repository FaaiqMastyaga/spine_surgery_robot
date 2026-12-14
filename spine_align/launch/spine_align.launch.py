"""The align executive with its config. For bench tests: require_bridge_gate:=false without Slicer,
require_lock_check:=false without a camera."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory('spine_align'), 'config', 'spine_align.yaml')
    gate = LaunchConfiguration('require_bridge_gate')
    lock_check = LaunchConfiguration('require_lock_check')
    return LaunchDescription([
        DeclareLaunchArgument('require_bridge_gate', default_value='true'),
        DeclareLaunchArgument('require_lock_check', default_value='true'),
        Node(package='spine_align', executable='align_node', name='spine_align', output='screen',
             parameters=[config, {'require_bridge_gate': ParameterValue(gate, value_type=bool),
                                  'require_lock_check': ParameterValue(lock_check, value_type=bool)}]),
    ])
