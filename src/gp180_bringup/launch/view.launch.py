"""Look at the GP180 cell and move its joints with sliders (no controllers).

    ros2 launch gp180_bringup view.launch.py
    ros2 launch gp180_bringup view.launch.py tool:=gripper
    ros2 launch gp180_bringup view.launch.py use_camera:=true
    ros2 launch gp180_bringup view.launch.py gui:=false     # publish /joint_states yourself
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc = get_package_share_directory('gp180_description')
    bringup = get_package_share_directory('gp180_bringup')

    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(desc, 'urdf', 'gp180_cell.urdf.xacro'),
                 ' use_ros2_control:=false',
                 ' use_camera:=', LaunchConfiguration('use_camera'),
                 ' tool:=', LaunchConfiguration('tool')]),
        value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('use_camera', default_value='false'),
        DeclareLaunchArgument('tool', default_value='vacuum', description='vacuum | gripper'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Start the joint slider window'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             condition=IfCondition(LaunchConfiguration('gui'))),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(bringup, 'rviz', 'cell.rviz')]),
    ])
