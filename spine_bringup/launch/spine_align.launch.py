"""Spine surgery robot: put the tool on a screw planned in IntraopPlanner (3D Slicer).

Camera tracker (every tool in tools_dir, so Slicer's case DRB too), the camera lock
(spine_camera_lock's rigid_body_aligner), the MPC tracker, the align executive, the Slicer
bridge and the dashboard, plus the robot's MoveIt/Servo and basic API.

The camera lock tool's marker config is calibrated from its .aimtool first; everything else
starts when that finishes. config/spine_bringup.yaml picks the tool and sim or hardware.

camera:=false skips the tracker, robot:=false the robot's MoveIt/Servo and basic API (bench
tests with a fake robot, or a robot stack started on its own).
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription,
                            LogInfo, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include(package, launch_file, **launch_arguments):
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                    launch_arguments=launch_arguments.items())


def generate_launch_description():
    bringup_dir = get_package_share_directory('spine_bringup')
    with open(os.path.join(bringup_dir, 'config', 'spine_bringup.yaml')) as f:
        config = yaml.safe_load(f)
    use_sim = config.get('use_sim', True)
    aligner_tool = config['camera_lock_tool']

    calibrate_aligner = ExecuteProcess(
        cmd=['ros2', 'launch', 'spine_camera_lock', 'calibration.launch.py', f'tool:={aligner_tool}'],
        output='screen')

    camera_lock_config = os.path.join(get_package_share_directory('spine_camera_lock'), 'config')
    camera_lock = Node(
        package='spine_camera_lock', executable='rigid_body_aligner', name=aligner_tool,
        parameters=[os.path.join(camera_lock_config, 'marker_config.yaml'),
                    os.path.join(camera_lock_config, 'lock_check.yaml')],
        output='screen', respawn=True, respawn_delay=2.0)

    if use_sim:
        robot = [LogInfo(msg='>>> Launching Elfin SIMULATION Environment <<<'),
                 include('elfin10_l_ros2_moveit2', 'elfin10_l.launch.py'),
                 include('elfin10_l_ros2_moveit2', 'elfin10_l_basic_api.launch.py')]
    else:
        robot = [LogInfo(msg='>>> Launching Elfin REAL HARDWARE Environment <<<'),
                 include('elfin10_l_ros2_moveit2', 'elfin10_l_moveit_rviz.launch.py'),
                 include('elfin10_l_ros2_moveit2', 'elfin10_l_basic_api.launch.py')]

    main_system = [
        LogInfo(msg='=== Camera lock calibrated: launching the spine surgery robot ==='),
        GroupAction([include('aimooe_ros2', 'aimooe_tracker.launch.py', tools_to_track="['']")],
                    condition=IfCondition(LaunchConfiguration('camera'))),
        camera_lock,
        include('spine_controller', 'mpc_tracker.launch.py'),
        include('spine_align', 'spine_align.launch.py'),
        include('slicer_bridge', 'slicer_bridge.launch.py'),
        include('spine_gui', 'dashboard.launch.py', use_sim_time='true' if use_sim else 'false'),
        GroupAction(robot, condition=IfCondition(LaunchConfiguration('robot'))),
    ]

    return LaunchDescription([
        DeclareLaunchArgument('camera', default_value='true', description='start the camera tracker'),
        DeclareLaunchArgument('robot', default_value='true',
                              description="start the robot's MoveIt/Servo and basic API"),
        LogInfo(msg='=== Calibrating the camera lock tool ==='),
        calibrate_aligner,
        RegisterEventHandler(OnProcessExit(target_action=calibrate_aligner, on_exit=main_system)),
    ])
