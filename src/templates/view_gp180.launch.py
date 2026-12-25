"""Lab 2, Part A: view the GP180 cell with your own launch file."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition  # noqa: F401
from launch.substitutions import Command, LaunchConfiguration  # noqa: F401
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue  # noqa: F401


def generate_launch_description():
    xacro_file = os.path.join(get_package_share_directory('gp180_description'),
                              'urdf', 'gp180_cell.urdf.xacro')
    rviz_file = os.path.join(get_package_share_directory('my_gp180_viewer'),
                             'rviz', 'view.rviz')

    # TODO (Part A4, 1): run xacro when the launch starts.
    robot_description = ''

    return LaunchDescription([
        DeclareLaunchArgument('tool', default_value='vacuum',
                              description='vacuum | gripper'),
        # TODO (Part A4, 2): declare the 'gui' argument.

        # TODO (Part A4, 3): start robot_state_publisher and joint_state_publisher_gui.
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_file]),
    ])
