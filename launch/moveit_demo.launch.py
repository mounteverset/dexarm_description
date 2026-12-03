"""Launch MoveIt with mock hardware or the bare DexArm on USB serial."""

import math
from pathlib import Path
from xml.etree import ElementTree

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile
from moveit_configs_utils import MoveItConfigsBuilder


def configure_real_model(moveit, can_move, motion_center):
    semantic = moveit.robot_description_semantic
    srdf = ElementTree.fromstring(semantic['robot_description_semantic'])
    for element in list(srdf):
        if (element.get('name') == 'gripper' or element.tag == 'end_effector'
                or element.tag == 'group_state'
                or 'Suction' in (element.get('link1'), element.get('link2'))):
            srdf.remove(element)
    semantic['robot_description_semantic'] = ElementTree.tostring(srdf, encoding='unicode')

    if not can_move:
        return
    center = [float(angle) for angle in motion_center.split()]
    if len(center) != 3 or not all(math.isfinite(angle) for angle in center):
        raise ValueError('motion_center requires three finite angles in radians')
    description = moveit.robot_description
    urdf = ElementTree.fromstring(description['robot_description'])
    planning_limits = moveit.joint_limits['robot_description_planning']['joint_limits']
    # Leave room for encoder quantization inside the driver's +/-0.035 rad window.
    for name, angle in zip(('bases', 'B_Rot-In_1', 'Join-In_2'), center):
        limit = urdf.find(f"./joint[@name='{name}']/limit")
        if angle - 0.035 < float(limit.get('lower')) or angle + 0.035 > float(limit.get('upper')):
            raise ValueError(f'motion_center for {name} is too close to the URDF joint limit')
        limit.set('lower', str(angle - 0.030))
        limit.set('upper', str(angle + 0.030))
        limit.set('velocity', '0.06')
        planning_limits[name].update(max_velocity=0.06, max_acceleration=0.20)
    description['robot_description'] = ElementTree.tostring(urdf, encoding='unicode')


def bringup(context):
    hardware = LaunchConfiguration('hardware').perform(context)
    real = hardware == 'real'
    motion = LaunchConfiguration('allow_motion').perform(context)
    can_move = not real or motion == 'true'
    center = LaunchConfiguration('motion_center').perform(context)
    namespace = f'/dexarm_{hardware}'
    context.launch_configurations['move_group_namespace'] = namespace

    package = 'dexarm_description'
    config_dir = Path(get_package_share_directory(package)) / 'config'
    moveit = (
        MoveItConfigsBuilder('dexarm', package_name=package)
        .robot_description(
            file_path='urdf/dexarm.xacro',
            mappings={
                'is_simulation': 'false',
                'use_fake_hardware': 'false' if real else 'true',
                'use_vacuum_suction': 'false' if real else 'true',
                'port': LaunchConfiguration('port').perform(context),
                'allow_motion': motion,
                'motion_center': center,
            },
        )
        .planning_pipelines(pipelines=['ompl'])
        .trajectory_execution(
            file_path='config/moveit_controllers.yaml', moveit_manage_controllers=False
        )
        .planning_scene_monitor(publish_robot_description_semantic=True)
        .to_moveit_configs()
    )
    if real:
        configure_real_model(moveit, can_move, center)
    tf_remaps = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    controllers = ['joint_state_broadcaster'] + (['arm_controller'] if can_move else [])

    nodes = [
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            namespace=namespace,
            arguments=['--frame-id', 'world', '--child-frame-id', 'B_Fix'],
            remappings=tf_remaps,
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=namespace,
            parameters=[moveit.robot_description],
            remappings=tf_remaps,
        ),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            namespace=namespace,
            parameters=[str(config_dir / 'ros2_controller.yaml')],
            output='screen',
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            namespace=namespace,
            arguments=[
                *controllers,
                '--controller-manager', f'{namespace}/controller_manager',
                '--controller-manager-timeout', '10',
            ],
            output='screen',
        ),
        Node(
            package='moveit_ros_move_group',
            executable='move_group',
            namespace=namespace,
            parameters=[moveit.to_dict(), {'allow_trajectory_execution': can_move}],
            remappings=tf_remaps,
            output='screen',
        ),
    ]
    if LaunchConfiguration('rviz').perform(context) == 'true':
        rviz_config = ParameterFile(config_dir / 'moveit.rviz', allow_substs=True)
        nodes.extend([
            RegisterEventHandler(OnShutdown(
                on_shutdown=[OpaqueFunction(function=lambda _: rviz_config.cleanup())],
            )),
            Node(
                package='rviz2',
                executable='rviz2',
                namespace=namespace,
                arguments=['-d', str(rviz_config.evaluate(context))],
                parameters=[moveit.to_dict()],
                remappings=tf_remaps,
                # RViz's YAML parser needs decimal points even on a decimal-comma desktop.
                additional_env={'LC_ALL': 'C.UTF-8'},
            ),
        ])
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('hardware', default_value='mock', choices=['mock', 'real']),
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('allow_motion', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('motion_center', default_value='unset'),
        OpaqueFunction(function=bringup),
    ])
