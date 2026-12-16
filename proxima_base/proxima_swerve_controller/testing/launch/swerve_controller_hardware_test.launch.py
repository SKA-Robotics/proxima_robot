"""
Test kontrolera swerve na prawdziwych napędach MAB (hardware interface proxima_swerve_hardware).

Użycie:
  ros2 launch proxima_swerve_controller swerve_controller_hardware_test.launch.py
  ros2 launch proxima_swerve_controller swerve_controller_hardware_test.launch.py \
    candle_serial:=<numer> can_datarate:=2M
  ros2 launch proxima_swerve_controller swerve_controller_hardware_test.launch.py \
    activate_controller:=false

Startuje joint_state_broadcaster, a po nim proxima_swerve_controller. Po aktywacji kontroler
najpierw sprowadza skręt do 0 (homing), dopiero potem jedzie według cmd_vel.
activate_controller:=false ładuje kontroler jako nieaktywny, włączasz go ręcznie:
  ros2 control switch_controllers --activate proxima_swerve_controller

Startuje też rqt_robot_steering (cmd_vel jako TwistStamped).
Bez ekranu (np. przez SSH): gui:=false.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition, UnlessCondition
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
    pkg = 'proxima_swerve_controller'

    declared_args = [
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
            description='YAML z modułami i CAN ID napędów (kontroler potrzebuje wszystkich 4)',
        ),
        DeclareLaunchArgument(
            'activate_controller',
            default_value='true',
            description='false = kontroler załadowany jako nieaktywny (bez homingu i jazdy)',
        ),
        DeclareLaunchArgument('rviz', default_value='false', description='Uruchom RViz'),
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Uruchom rqt_robot_steering',
        ),
    ]

    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name='xacro')]),
            ' ',
            PathJoinSubstitution(
                [FindPackageShare(pkg), 'testing', 'urdf', 'swerve_controller_test.urdf.xacro']
            ),
            ' use_mock_hardware:=false',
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
        [FindPackageShare(pkg), 'testing', 'config', 'swerve_controller_test_controllers.yaml']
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
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='both',
    )

    swerve_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['proxima_swerve_controller', '--controller-manager', '/controller_manager'],
        output='both',
        condition=IfCondition(LaunchConfiguration('activate_controller')),
    )

    # Załadowany i skonfigurowany, ale NIEAKTYWNY: nic nie wysyła, dopóki go nie włączysz.
    swerve_controller_inactive_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'proxima_swerve_controller',
            '--inactive',
            '--controller-manager',
            '/controller_manager',
        ],
        output='both',
        condition=UnlessCondition(LaunchConfiguration('activate_controller')),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='log',
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    # Kontroler swerve i RViz startują, gdy broadcaster działa (sprzęt przeszedł activate)
    after_jsb = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[swerve_controller_spawner, swerve_controller_inactive_spawner, rviz],
        )
    )

    robot_steering = Node(
        package='rqt_robot_steering',
        executable='rqt_robot_steering',
        name='proxima_robot_steering',
        output='screen',
        remappings=[('/cmd_vel', '/proxima_swerve_controller/cmd_vel')],
        condition=IfCondition(LaunchConfiguration('gui')),
    )

    return LaunchDescription(
        declared_args
        + [
            robot_state_publisher,
            control_node,
            joint_state_broadcaster_spawner,
            after_jsb,
            robot_steering,
        ]
    )
