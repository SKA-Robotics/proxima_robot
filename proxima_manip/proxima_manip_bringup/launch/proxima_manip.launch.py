"""Uruchomienie manipulatora Proxima: ros2_control + MoveIt (move_group).

Użycie:
  ros2 launch proxima_manip_bringup proxima_manip.launch.py
  ros2 launch proxima_manip_bringup proxima_manip.launch.py ros2_control_hardware_type:=moteus
  ros2 launch proxima_manip_bringup proxima_manip.launch.py \
        ros2_control_hardware_type:=mock_components use_rviz:=true

ros2_control_hardware_type:
  real            - joint_1-3 moteusy (fdcanusb / socketcan), joint_4-6 Dynamixele przez CAN (can0)
  moteus          - tylko joint_1-3 na sprzęcie, nadgarstek mock
  mock_components - wszystko mock (bez sprzętu)
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    declared_args = [
        DeclareLaunchArgument(
            'ros2_control_hardware_type',
            default_value='real',
            choices=['real', 'moteus', 'mock_components'],
            description='real: joint 1-6 sprzęt | ' \
            'moteus: joint 1-3 sprzęt | ' \
            'mock_components: mock',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Czas z /clock. Na prawdziwym robocie musi być false.',
        ),
        DeclareLaunchArgument('use_rviz', default_value='false', description='Uruchom RViz'),
        DeclareLaunchArgument(
            'launch_move_group',
            default_value='true',
            description='Uruchom move_group (w całym grafie ROS ma być dokładnie jeden).',
        ),
        DeclareLaunchArgument(
            'launch_robot_state_publisher',
            default_value='true',
            description='Uruchom robot_state_publisher (/robot_description i /tf ramienia).',
        ),
    ]

    use_sim_time = {'use_sim_time': LaunchConfiguration('use_sim_time')}

    moveit_config = (
        MoveItConfigsBuilder('proxima', package_name='proxima_moveit_config')
        .robot_description(
            file_path='config/proxima.urdf.xacro',
            mappings={
                'ros2_control_hardware_type': LaunchConfiguration('ros2_control_hardware_type')
            },
        )
        .robot_description_semantic(file_path='config/proxima.srdf')
        .trajectory_execution(file_path='config/moveit_controllers.yaml')
        .planning_pipelines(pipelines=['ompl', 'pilz_industrial_motion_planner'])
        .to_moveit_configs()
    )

    moveit_config_dir = get_package_share_directory('proxima_moveit_config')
    ros2_controllers_path = os.path.join(moveit_config_dir, 'config', 'ros2_controllers.yaml')
    trajectory_execution_path = os.path.join(
        moveit_config_dir, 'config', 'trajectory_execution.yaml'
    )

    with open(trajectory_execution_path, encoding='utf-8') as trajectory_file:
        trajectory_execution_params = yaml.safe_load(trajectory_file)
    rviz_config_path = os.path.join(moveit_config_dir, 'config', 'moveit.rviz')

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='both',
        condition=IfCondition(LaunchConfiguration('launch_robot_state_publisher')),
        parameters=[moveit_config.robot_description, use_sim_time],
    )

    # URDF idzie też jako parametr, żeby ros2_control wstał nawet przy
    # launch_robot_state_publisher:=false.
    ros2_control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        output='screen',
        parameters=[ros2_controllers_path, moveit_config.robot_description, use_sim_time],
    )

    spawners = [
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                controller,
                '--controller-manager',
                '/controller_manager',
                '--controller-manager-timeout',
                '30',
            ],
            parameters=[use_sim_time],
        )
        for controller in ['joint_state_broadcaster', 'arm_controller', 'grip_action_controller']
    ]

    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        condition=IfCondition(LaunchConfiguration('launch_move_group')),
        parameters=[moveit_config.to_dict(), trajectory_execution_params, use_sim_time],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='log',
        condition=IfCondition(LaunchConfiguration('use_rviz')),
        arguments=['-d', rviz_config_path],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            use_sim_time,
        ],
    )

    return LaunchDescription(
        declared_args + [robot_state_publisher, ros2_control_node, *spawners, move_group, rviz]
    )
