"""Lab 2: the GP180 model, a configuration player and the two inspection nodes.

    ros2 launch gp180_model_tools lab2.launch.py
    ros2 launch gp180_model_tools lab2.launch.py tool:=gripper
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    view = os.path.join(get_package_share_directory('gp180_bringup'), 'launch', 'view.launch.py')
    poses = os.path.join(get_package_share_directory('gp180_model_tools'), 'config', 'poses.yaml')
    tool = LaunchConfiguration('tool')

    return LaunchDescription([
        DeclareLaunchArgument('tool', default_value='vacuum'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(view),
                                 launch_arguments={'gui': 'false', 'tool': tool}.items()),
        Node(package='gp180_model_tools', executable='pose_player', parameters=[poses]),
        Node(package='gp180_model_tools', executable='tf_inspector', output='screen'),
        Node(package='gp180_model_tools', executable='fk_from_urdf', output='screen'),
    ])
