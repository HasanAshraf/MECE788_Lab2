"""The simulated GP180 with ros2_control AND MoveIt 2.

    ros2 launch gp180_bringup moveit.launch.py
    ros2 launch gp180_bringup moveit.launch.py use_camera:=true
    ros2 launch gp180_bringup moveit.launch.py use_camera:=true use_octomap:=true

Starts everything in sim.launch.py, plus
  move_group   MoveIt's planning node: planning scene, IK, planners and
               trajectory execution (an action client of the controller)
  rviz2        with the MotionPlanning panel
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def build_moveit_config(use_camera, use_octomap):
    """Collect URDF, SRDF, kinematics, limits, planners and controllers."""
    desc = get_package_share_directory('gp180_description')
    builder = (
        MoveItConfigsBuilder('gp180_cell', package_name='gp180_moveit_config')
        .robot_description(file_path=os.path.join(desc, 'urdf', 'gp180_cell.urdf.xacro'),
                           mappings={'use_camera': use_camera})
        .robot_description_semantic(file_path='config/gp180.srdf')
        .robot_description_kinematics(file_path='config/kinematics.yaml')
        .joint_limits(file_path='config/joint_limits.yaml')
        .trajectory_execution(file_path='config/moveit_controllers.yaml')
        .planning_pipelines(pipelines=['ompl', 'pilz_industrial_motion_planner'],
                            default_planning_pipeline='ompl')
        .pilz_cartesian_limits(file_path='config/pilz_cartesian_limits.yaml')
    )
    if use_octomap == 'true':
        builder = builder.sensors_3d(file_path='config/sensors_3d_camera.yaml')
    return builder.to_moveit_configs()


def launch_setup(context):
    use_camera = LaunchConfiguration('use_camera').perform(context)
    use_octomap = LaunchConfiguration('use_octomap').perform(context)
    moveit_config = build_moveit_config(use_camera, use_octomap)
    cfg = get_package_share_directory('gp180_moveit_config')
    bringup = get_package_share_directory('gp180_bringup')

    move_group_params = [moveit_config.to_dict(),
                         {'publish_robot_description_semantic': True}]
    if use_octomap == 'true':
        move_group_params.append({'octomap_frame': 'world', 'octomap_resolution': 0.05})

    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[moveit_config.robot_description], output='screen'),
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[os.path.join(cfg, 'config', 'ros2_controllers.yaml')],
             remappings=[('~/robot_description', '/robot_description')],
             output='screen'),
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster']),
        Node(package='controller_manager', executable='spawner',
             arguments=['manipulator_controller']),
        Node(package='moveit_ros_move_group', executable='move_group',
             parameters=move_group_params, output='screen'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(bringup, 'rviz', 'moveit.rviz')],
             parameters=[moveit_config.robot_description,
                         moveit_config.robot_description_semantic,
                         moveit_config.robot_description_kinematics,
                         moveit_config.planning_pipelines,
                         moveit_config.joint_limits],
             condition=IfCondition(LaunchConfiguration('rviz')),
             output='log'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_camera', default_value='false'),
        DeclareLaunchArgument('use_octomap', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])
