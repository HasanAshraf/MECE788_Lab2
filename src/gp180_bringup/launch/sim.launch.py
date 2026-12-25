"""The simulated GP180 under ros2_control, without MoveIt.

    ros2 launch gp180_bringup sim.launch.py
    ros2 launch gp180_bringup sim.launch.py use_camera:=true rviz:=false

Starts
  robot_state_publisher   URDF (from xacro) + /joint_states -> /tf
  ros2_control_node       the controller_manager, running the mock hardware
  spawner x2              joint_state_broadcaster and manipulator_controller
  rviz2                   (optional)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc = get_package_share_directory('gp180_description')
    cfg = get_package_share_directory('gp180_moveit_config')
    bringup = get_package_share_directory('gp180_bringup')

    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(desc, 'urdf', 'gp180_cell.urdf.xacro'),
                 ' use_camera:=', LaunchConfiguration('use_camera')]),
        value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('use_camera', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('rviz_config', default_value='cell.rviz',
                              description='A file in gp180_bringup/rviz'),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}], output='screen'),

        # Reads the URDF from /robot_description and loads the hardware plugin
        # named in its <ros2_control> tag.
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[os.path.join(cfg, 'config', 'ros2_controllers.yaml')],
             remappings=[('~/robot_description', '/robot_description')],
             output='screen'),
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster']),
        Node(package='controller_manager', executable='spawner',
             arguments=['manipulator_controller']),

        Node(package='rviz2', executable='rviz2',
             arguments=['-d', PathJoinSubstitution([bringup, 'rviz',
                                                    LaunchConfiguration('rviz_config')])],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
