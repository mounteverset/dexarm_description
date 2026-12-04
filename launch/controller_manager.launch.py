"""Launch ros2_control controller_manager for the DexArm."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue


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

    robot_description_content = Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]),
        ' ',
        PathJoinSubstitution([pkg_share, 'urdf', 'dexarm.xacro']),
        ' is_simulation:=', is_simulation,
        ' use_fake_hardware:=', use_fake_hardware,
    ])
    robot_description = {
        'robot_description': ParameterValue(robot_description_content, value_type=str),
    }

    robot_controllers = PathJoinSubstitution([pkg_share, 'config', 'ros2_controller.yaml'])

    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[robot_description, {'use_sim_time': is_simulation}],
        output='screen',
    )

    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[robot_controllers],
        output='both',
    )

    return LaunchDescription([*ARGUMENTS, rsp_node, control_node])
