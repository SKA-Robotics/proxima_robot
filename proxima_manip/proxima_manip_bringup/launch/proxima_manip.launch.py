"""
Uruchomienie manipulatora Proxima: ros2_control + MoveIt (move_group).

Użycie:
  ros2 launch proxima_manip_bringup proxima_manip.launch.py
  ros2 launch proxima_manip_bringup proxima_manip.launch.py use_mock:=true use_rviz:=true

RViz z MoveIt do już działającego systemu: moveit_rviz.launch.py

use_mock:
  false - joint_1-3 moteusy (fdcanusb / socketcan), joint_4-6 Dynamixele przez CAN (can0)
  true  - wszystko mock_components/GenericSystem (bez sprzętu)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import IfElseSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
import yaml

NAMESPACE = 'manip'


def generate_launch_description():
    declared_args = [
        DeclareLaunchArgument(
            'use_mock',
            default_value='false',
            choices=['true', 'false'],
            description='true: mock_components/GenericSystem zamiast silników',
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
            description='Uruchom robot_state_publisher (/manip/robot_description i /tf ramienia). '
            'Bez niego controller_manager nie dostanie opisu robota.',
        ),
        DeclareLaunchArgument(
            'publish_tf',
            default_value='true',
            description='false = robot_state_publisher bez TF (TF całego robota publikuje '
            'proxima_bringup)',
        ),
    ]

    use_sim_time = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    hardware_type = IfElseSubstitution(LaunchConfiguration('use_mock'), 'mock_components', 'real')

    moveit_config = (
        MoveItConfigsBuilder('proxima', package_name='proxima_moveit_config')
        .robot_description(
            file_path='config/proxima.urdf.xacro',
            mappings={'ros2_control_hardware_type': hardware_type},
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

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=NAMESPACE,
        output='both',
        condition=IfCondition(LaunchConfiguration('launch_robot_state_publisher')),
        parameters=[moveit_config.robot_description, use_sim_time],
        remappings=[
            (
                topic,
                IfElseSubstitution(
                    LaunchConfiguration('publish_tf'), topic, f'/{NAMESPACE}{topic}_unused'
                ),
            )
            for topic in ('/tf', '/tf_static')
        ],
    )

    ros2_control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        namespace=NAMESPACE,
        output='screen',
        parameters=[ros2_controllers_path, use_sim_time],
    )

    spawners = [
        Node(
            package='controller_manager',
            executable='spawner',
            namespace=NAMESPACE,
            arguments=[controller, '--controller-manager-timeout', '30'],
            parameters=[use_sim_time],
        )
        for controller in ['joint_state_broadcaster', 'arm_controller', 'grip_action_controller']
    ]

    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        namespace=NAMESPACE,
        output='screen',
        condition=IfCondition(LaunchConfiguration('launch_move_group')),
        parameters=[moveit_config.to_dict(), trajectory_execution_params, use_sim_time],
    )

    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('proxima_manip_bringup'),
                'launch',
                'moveit_rviz.launch.py',
            )
        ),
        launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time')}.items(),
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    return LaunchDescription(
        declared_args + [robot_state_publisher, ros2_control_node, *spawners, move_group, rviz]
    )
