"""Open the main RViz telemetry dashboard for an already running CBR robot."""

from uuid import uuid4

from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Scope renaming to RViz's main node. A global __node remap also renames
    # internal plugin nodes, colliding in Zenoh's ROS graph bookkeeping.
    # A unique name additionally avoids stale same-name routes after restart.
    rviz_config = PathJoinSubstitution([
        FindPackageShare('bringup'), 'config', 'telemetry.rviz'])

    return LaunchDescription([
        Node(
            package='rviz2',
            executable='rviz2',
            ros_arguments=['-r', f'rviz:__node:=telemetry_{uuid4().hex}'],
            arguments=['-d', rviz_config],
            output='screen',
        ),
    ])
