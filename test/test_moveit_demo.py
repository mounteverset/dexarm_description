"""Integration test for the namespaced mock MoveIt bringup."""

import os
import random
import signal
import subprocess
import time

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from moveit_msgs.srv import GetPositionFK, GetPositionIK
import pytest
import rclpy
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState


JOINTS = ('bases', 'B_Rot-In_1', 'Join-In_2')


def test_moveit_plans_and_executes_joint_goal_on_mock(tmp_path, monkeypatch):
    """Solve a tool position and execute a joint goal through the mock controller."""
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('ROS_DOMAIN_ID', str(random.randrange(101, 200)))
    launch_log = tmp_path / 'moveit.log'
    with launch_log.open('w') as log:
        launch = subprocess.Popen(
            ['ros2', 'launch', 'dexarm_description', 'moveit_demo.launch.py', 'rviz:=false'],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
        )

    def wait_for(condition, timeout=15):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and launch.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.1)
            if condition():
                return
        pytest.fail(launch_log.read_text())

    node = None
    try:
        rclpy.init()
        node = rclpy.create_node('dexarm_moveit_test', namespace='/dexarm_mock')
        measured = {}

        def receive_positions(message):
            measured.update(zip(message.name, message.position))

        node.create_subscription(JointState, 'joint_states', receive_positions, 10)
        move_group = ActionClient(node, MoveGroup, 'move_action')
        controller = ActionClient(
            node, FollowJointTrajectory, 'arm_controller/follow_joint_trajectory'
        )
        wait_for(lambda: move_group.server_is_ready() and controller.server_is_ready()
                 and all(joint in measured for joint in JOINTS))
        assert [measured[joint] for joint in JOINTS] == pytest.approx([0.0, 0.0, 0.0])

        target = [0.20, 0.30, 0.25]
        fk = node.create_client(GetPositionFK, 'compute_fk')
        ik = node.create_client(GetPositionIK, 'compute_ik')
        wait_for(lambda: fk.service_is_ready() and ik.service_is_ready())
        fk_request = GetPositionFK.Request()
        fk_request.header.frame_id = 'world'
        fk_request.fk_link_names = ['EE']
        fk_request.robot_state.joint_state.name = list(JOINTS)
        fk_request.robot_state.joint_state.position = target
        fk_result = fk.call_async(fk_request)
        wait_for(fk_result.done)
        assert fk_result.result().error_code.val == MoveItErrorCodes.SUCCESS

        ik_request = GetPositionIK.Request()
        ik_request.ik_request.group_name = 'arm'
        ik_request.ik_request.ik_link_name = 'EE'
        ik_request.ik_request.pose_stamped = fk_result.result().pose_stamped[0]
        ik_request.ik_request.pose_stamped.pose.orientation.z = 0.0
        ik_request.ik_request.pose_stamped.pose.orientation.w = 1.0
        ik_request.ik_request.robot_state.joint_state.name = list(JOINTS)
        ik_request.ik_request.robot_state.joint_state.position = [0.1, 0.2, 0.15]
        ik_result = ik.call_async(ik_request)
        wait_for(ik_result.done)
        assert ik_result.result().error_code.val == MoveItErrorCodes.SUCCESS
        solution = ik_result.result().solution.joint_state
        by_name = dict(zip(solution.name, solution.position))
        assert [by_name[joint] for joint in JOINTS] == pytest.approx(target, abs=0.01)

        goal = MoveGroup.Goal()
        goal.request.group_name = 'arm'
        goal.request.start_state.is_diff = True
        goal.request.allowed_planning_time = 3.0
        goal.request.max_velocity_scaling_factor = 0.4
        goal.request.max_acceleration_scaling_factor = 0.4
        goal.request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=position, tolerance_above=0.005,
                            tolerance_below=0.005, weight=1.0)
            for name, position in zip(JOINTS, target)
        ])]
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True

        request = move_group.send_goal_async(goal)
        wait_for(request.done)
        assert request.result().accepted, launch_log.read_text()
        result = request.result().get_result_async()
        wait_for(result.done)
        assert result.result().status == GoalStatus.STATUS_SUCCEEDED, launch_log.read_text()
        assert result.result().result.error_code.val == MoveItErrorCodes.SUCCESS
        assert result.result().result.planned_trajectory.joint_trajectory.points
        wait_for(lambda: [measured[joint] for joint in JOINTS] == pytest.approx(target, abs=0.01))
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        if launch.poll() is None:
            launch.send_signal(signal.SIGINT)
            try:
                launch.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(launch.pid, signal.SIGKILL)
                launch.wait(timeout=2)
