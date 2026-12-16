from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_demo_launch


def launch_setup(context):
    hw = LaunchConfiguration('hw').perform(context)
    moveit_config = (
        MoveItConfigsBuilder('proxima', package_name='proxima_moveit_config')
        .robot_description(mappings={'ros2_control_hardware_type': hw})
        .to_moveit_configs()
    )
    return generate_demo_launch(moveit_config).entities


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'hw',
                default_value='mock_components',
                choices=['mock_components', 'moteus', 'real'],
                description='mock_components: wszystko mock | ' \
                'moteus: joint 1-3 sprzet | ' \
                'real: joint 1-6 sprzet',
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
