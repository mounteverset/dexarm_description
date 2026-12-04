"""Spawn ros2_control controllers (and controller_manager when not in simulation)."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


ARGUMENTS = [
    DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        choices=['true', 'false'],
        description='Use simulation clock.',
    ),
    DeclareLaunchArgument(
        'use_fake_hardware',
        default_value='true',
        choices=['true', 'false'],
        description='Start robot with mock hardware mirroring commands to states.',
    ),
]


def generate_launch_description():
    is_simulation = LaunchConfiguration('use_sim_time')
    use_fake_hardware = LaunchConfiguration('use_fake_hardware')
    pkg_share = get_package_share_directory('dexarm_description')

    controller_manager_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([pkg_share, 'launch', 'controller_manager.launch.py']),
        ]),
        launch_arguments=[
            ('use_sim_time', is_simulation),
            ('use_fake_hardware', use_fake_hardware),
        ],
        condition=UnlessCondition(is_simulation),
    )

    spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            'arm_controller',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '10',
        ],
        output='screen',
    )

    return LaunchDescription([*ARGUMENTS, controller_manager_launch, spawner])
