"""
RViz z MoveIt (MotionPlanning) dla move_group w /manip.

Można go dołączyć do już działającego systemu (proxima_bringup albo proxima_manip.launch.py):
  ros2 launch proxima_manip_bringup moveit_rviz.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

NAMESPACE = 'manip'


def generate_launch_description():
    # The <ros2_control> block of the description is irrelevant for RViz, so the xacro default
    # (mock_components) is fine here
    moveit_config = (
        MoveItConfigsBuilder('proxima', package_name='proxima_moveit_config')
        .robot_description(file_path='config/proxima.urdf.xacro')
        .robot_description_semantic(file_path='config/proxima.srdf')
        .planning_pipelines(pipelines=['ompl', 'pilz_industrial_motion_planner'])
        .to_moveit_configs()
    )
    rviz_config_path = os.path.join(
        get_package_share_directory('proxima_moveit_config'), 'config', 'moveit.rviz'
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        namespace=NAMESPACE,
        output='log',
        arguments=['-d', rviz_config_path],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='false',
                description='Czas z /clock. Na prawdziwym robocie musi być false.',
            ),
            rviz,
        ]
    )
