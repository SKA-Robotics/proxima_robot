"""
Test bazy jezdnej swerve (napędy MAB przez CANdle) z ros2_control.

Użycie:
  ros2 launch proxima_swerve_hardware swerve_test.launch.py
  ros2 launch proxima_swerve_hardware swerve_test.launch.py use_mock_hardware:=true
  ros2 launch proxima_swerve_hardware swerve_test.launch.py candle_serial:=<numer> can_datarate:=2M

Startuje joint_state_broadcaster (tylko czyta stany). Kontrolery komend
(steer_position_controller, wheel_velocity_controller) są ładowane jako nieaktywne:
  ros2 control switch_controllers --activate steer_position_controller wheel_velocity_controller

Startuje też GUI z suwakami dla tych kontrolerów (swerve_command_gui, przyciski Aktywuj /
Dezaktywuj). Bez ekranu (np. przez SSH): gui:=false.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = 'proxima_swerve_hardware'

    declared_args = [
        DeclareLaunchArgument(
            'use_mock_hardware',
            default_value='false',
            description='true = mock_components/GenericSystem zamiast prawdziwych napędów',
        ),
        DeclareLaunchArgument(
            'candle_serial',
            default_value='209337924B31',
            description='Numer seryjny CANdle (candletool candle discover); pusty = pierwszy',
        ),
        DeclareLaunchArgument(
            'can_datarate',
            default_value='2M',
            description='Datarate CAN FD: 1M, 2M, 5M albo 8M (jak w configu napędów)',
        ),
        DeclareLaunchArgument(
            'modules_file',
            default_value=PathJoinSubstitution(
                [FindPackageShare('proxima_description'), 'config', 'swerve_modules.yaml']
            ),
            description='YAML z modułami i CAN ID napędów',
        ),
        DeclareLaunchArgument('rviz', default_value='false', description='Uruchom RViz'),
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Uruchom GUI z suwakami dla kontrolerów komend',
        ),
    ]

    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name='xacro')]),
            ' ',
            PathJoinSubstitution(
                [FindPackageShare(pkg), 'testing', 'urdf', 'swerve_test.urdf.xacro']
            ),
            ' use_mock_hardware:=',
            LaunchConfiguration('use_mock_hardware'),
            ' candle_serial:=',
            LaunchConfiguration('candle_serial'),
            ' can_datarate:=',
            LaunchConfiguration('can_datarate'),
            ' modules_file:=',
            LaunchConfiguration('modules_file'),
        ]
    )
    robot_description = {
        'robot_description': ParameterValue(robot_description_content, value_type=str)
    }

    controllers_file = PathJoinSubstitution(
        [FindPackageShare(pkg), 'testing', 'config', 'swerve_test_controllers.yaml']
    )

    # robot_state_publisher publikuje /robot_description, z którego korzysta controller_manager
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='both',
        parameters=[robot_description],
    )

    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        output='both',
        parameters=[controllers_file],
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
    )

    # Załadowane i skonfigurowane, ale NIEAKTYWNE: nic nie wysyłają, dopóki ich nie włączysz.
    command_controllers_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'steer_position_controller',
            'wheel_velocity_controller',
            '--inactive',
            '--controller-manager',
            '/controller_manager',
        ],
        output='both',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='log',
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    # Kontrolery komend i RViz startują, gdy broadcaster działa (sprzęt przeszedł activate)
    after_jsb = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[command_controllers_spawner, rviz],
        )
    )

    # GUI: jointy bierze z tego samego pliku kontrolerów co controller_manager. Może startować
    # od razu, bo samo czeka na /joint_states i na aktywację kontrolerów.
    command_gui = Node(
        package=pkg,
        executable='swerve_command_gui',
        output='screen',
        parameters=[{'controllers_file': controllers_file}],
        condition=IfCondition(LaunchConfiguration('gui')),
    )

    return LaunchDescription(
        declared_args
        + [
            robot_state_publisher,
            control_node,
            joint_state_broadcaster_spawner,
            after_jsb,
            command_gui,
        ]
    )
