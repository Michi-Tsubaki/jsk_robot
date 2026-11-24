#!/usr/bin/env python3
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory, GripperCommand
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint


TARGETS = {
    'left': [-2.96668062, -37.88772105, -31.15381364, 94.751154, 0.87538035, 46.53959265, -27.14538346],
    'right': [3.09927809, -37.96251581, 30.99259759, 94.87589584, -1.30620944, 46.33068956, 27.61944829],
}
JOINTS = ['s0', 's1', 'e0', 'e1', 'w0', 'w1', 'w2']


def wait(node, future, timeout):
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        raise RuntimeError('Action response timed out')
    return future.result()


def execute(node, clients, goals, timeout):
    pending = [client.send_goal_async(goal) for client, goal in zip(clients, goals)]
    try:
        handles = [wait(node, future, 5.0) for future in pending]
        if not all(handle.accepted for handle in handles):
            raise RuntimeError('Action goal rejected')
        results = [handle.get_result_async() for handle in handles]
        deadline = time.monotonic() + timeout
        while not all(future.done() for future in results):
            if time.monotonic() >= deadline:
                raise RuntimeError('Motion timed out')
            rclpy.spin_once(node, timeout_sec=0.1)
            for future in results:
                if future.done() and future.result().status != GoalStatus.STATUS_SUCCEEDED:
                    raise RuntimeError(f'Action failed: {future.result().result}')
        for future in results:
            response = future.result()
            result = response.result
            success = result.error_code == 0 if isinstance(result, FollowJointTrajectory.Result) else result.reached_goal
            if response.status != GoalStatus.STATUS_SUCCEEDED or not success:
                raise RuntimeError(f'Action failed: {result}')
    except BaseException:
        for future in pending:
            try:
                handle = wait(node, future, 2.0)
                if handle.accepted:
                    wait(node, handle.cancel_goal_async(), 2.0)
            except Exception as error:
                node.get_logger().error(f'Could not confirm cancellation: {error}')
        raise


rclpy.init()
node = rclpy.create_node('baxter_init_pose')
try:
    arms = [ActionClient(node, FollowJointTrajectory, f'/robot/limb/{side}/follow_joint_trajectory') for side in TARGETS]
    grippers = [ActionClient(node, GripperCommand, f'/robot/end_effector/{side}_gripper/gripper_action') for side in TARGETS]
    for client in arms + grippers:
        if not client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('Arm or gripper action server unavailable')
    states = []
    node.create_subscription(JointState, '/robot/joint_states', states.append, qos_profile_sensor_data)
    deadline = time.monotonic() + 5.0
    while True:
        rclpy.spin_once(node, timeout_sec=0.1)
        if states:
            state = states.pop()
            states.clear()
            age = (node.get_clock().now().nanoseconds - state.header.stamp.sec * 10**9 - state.header.stamp.nanosec) / 1e9
            positions = dict(zip(state.name, state.position))
            if 0 <= age < 1 and all(math.isfinite(positions.get(f'{side}_{joint}', math.nan)) for side in TARGETS for joint in JOINTS):
                break
        if time.monotonic() >= deadline:
            raise RuntimeError('Fresh joint states unavailable')

    goals = []
    for side, angles in TARGETS.items():
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [f'{side}_{joint}' for joint in JOINTS]
        goal.trajectory.points = [
            JointTrajectoryPoint(positions=[positions[name] for name in goal.trajectory.joint_names], velocities=[0.0] * 7),
            JointTrajectoryPoint(positions=[math.radians(angle) for angle in angles], velocities=[0.0] * 7,
                                 time_from_start=Duration(sec=2, nanosec=500000000)),
        ]
        goals.append(goal)
    node.get_logger().info('init_pose: arms 2.5s, then both grippers 50%')
    execute(node, arms, goals, 12.5)
    goal = GripperCommand.Goal()
    goal.command.position = 50.0
    goal.command.max_effort = 30.0
    execute(node, grippers, [goal] * len(grippers), 25.0)
    node.get_logger().info('init_pose completed')
except (RuntimeError, KeyboardInterrupt) as error:
    raise SystemExit(str(error) or 'Interrupted')
finally:
    node.destroy_node()
    rclpy.shutdown()
