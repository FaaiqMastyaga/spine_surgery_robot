"""Fill a tool's entry in marker_config.yaml from its .aimtool file.

The marker config is written in the source tree (ws_src/spine_surgery_robot/spine_camera_lock/
config/marker_config.yaml): rebuild spine_camera_lock to install a changed file.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('tool', default_value='end_effector_comply',
                              description='camera lock tool: its .aimtool name and its node name'),
        DeclareLaunchArgument('ws_src', default_value='/home/dian/faaiq/spine_robot_ws/src',
                              description='Path to the workspace src directory'),
        DeclareLaunchArgument('tools_dir', default_value='~/.aimooe/tools/surface_tracking',
                              description='Directory of the .aimtool files'),
        OpaqueFunction(function=launch_setup),
    ])


def launch_setup(context, *args, **kwargs):
    tool_name = LaunchConfiguration('tool').perform(context)
    ws_src = LaunchConfiguration('ws_src').perform(context)
    tools_dir = os.path.expanduser(LaunchConfiguration('tools_dir').perform(context))

    marker_config_path = os.path.join(ws_src, 'spine_surgery_robot', 'spine_camera_lock', 'config',
                                      'marker_config.yaml')
    aimtool_path = os.path.join(tools_dir, f'{tool_name}.aimtool')

    print('\n--- CALIBRATION SETUP ---')
    print(f'Target Tool: {tool_name}')
    print(f'Aimtool Path: {aimtool_path}')
    print(f'Modifying Marker YAML: {marker_config_path}\n')

    return [Node(
        package='spine_camera_lock',
        executable='calibration.py',
        name='calibration',
        output='screen',
        parameters=[{
            'yaml_path': marker_config_path,
            'target_node_name': tool_name,
            'aimtool_path': aimtool_path,
        }],
    )]
