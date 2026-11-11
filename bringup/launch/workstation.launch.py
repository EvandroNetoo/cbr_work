"""Optional workstation tools; autonomous processes stay on the robot."""

import os
import platform
from uuid import uuid4

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from so_arm_101_moveit_config.configuration import get_combined_moveit_config


def _rviz_environment():
    """Enable WSL GPU acceleration without changing native Linux."""
    is_wsl = 'microsoft' in platform.release().lower()
    if not is_wsl:
        return {}

    return {
        'GALLIUM_DRIVER': os.environ.get('GALLIUM_DRIVER', 'd3d12'),
        'MESA_D3D12_DEFAULT_ADAPTER_NAME': os.environ.get(
            'MESA_D3D12_DEFAULT_ADAPTER_NAME', 'Intel'),
    }


def _rviz_config_name():
    """Keep MoveIt interactive markers local to the native workstation.

    Two simultaneous MoveIt RViz displays share fixed global marker names and
    corrupt each other's sequence through Zenoh. WSL is the monitoring and
    navigation client, so it uses the otherwise identical config without the
    MotionPlanning display.
    """
    return ('telemetry_wsl.rviz'
            if 'microsoft' in platform.release().lower()
            else 'telemetry.rviz')


def generate_launch_description():
    # Scope renaming to RViz's main node. A global __node remap also renames
    # internal plugin nodes, colliding in Zenoh's ROS graph bookkeeping.
    # A unique name additionally avoids stale same-name routes after restart.
    moveit_config = get_combined_moveit_config()
    xbox_config = PathJoinSubstitution([
        FindPackageShare('bringup'), 'config', 'controllers.yaml'])
    rviz = Node(
        package='rviz2', executable='rviz2', ros_arguments=['-r', f'rviz:__node:=workstation_rviz_{uuid4().hex}'], output='screen',
        condition=IfCondition(LaunchConfiguration('enable_rviz')),
        arguments=['-d', PathJoinSubstitution([
            FindPackageShare('bringup'), 'config', _rviz_config_name()])],
        additional_env=_rviz_environment(),
        parameters=[moveit_config.robot_description,
                    moveit_config.robot_description_semantic,
                    moveit_config.robot_description_kinematics,
                    moveit_config.joint_limits,
                    moveit_config.planning_pipelines])
    keyboard = Node(
        package='so_arm_101_teleop', executable='keyboard_teleop',
        name='keyboard_teleop', output='screen', emulate_tty=True,
        prefix='gnome-terminal --wait --',
        condition=IfCondition(LaunchConfiguration('enable_keyboard_teleop')))
    joy = Node(
        package='joy', executable='joy_node', name='joy_node', output='screen',
        parameters=[xbox_config],
        condition=IfCondition(LaunchConfiguration('enable_xbox_teleop')))
    xbox = Node(
        package='bringup', executable='xbox_base_teleop',
        name='xbox_base_teleop', output='screen', parameters=[xbox_config],
        condition=IfCondition(LaunchConfiguration('enable_xbox_teleop')))
    return LaunchDescription([
        DeclareLaunchArgument('enable_rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('enable_keyboard_teleop', default_value='false',
                              choices=['true', 'false']),
        DeclareLaunchArgument('enable_xbox_teleop', default_value='false',
                              choices=['true', 'false']),
        rviz, keyboard, joy, xbox])
