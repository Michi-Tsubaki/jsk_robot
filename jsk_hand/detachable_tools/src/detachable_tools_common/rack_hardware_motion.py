"""Plan a rack observation move locally and send it to NEXTAGE's full-body action."""

from contextlib import contextmanager
import fcntl
import os
from pathlib import Path
from tempfile import gettempdir
from threading import Event, Lock, Thread
import time

import numpy as np
import rclpy
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import WrenchStamped
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from skrobot.collision import SelfCollision, mesh_pair_distance
from skrobot.coordinates import Coordinates
from scipy.spatial.transform import Rotation, Slerp
import trimesh

from agentic_mp.robots.nextage.interface import NextageInterface
from agentic_mp.robots.nextage.joints import JOINT_NAMES

from .fork_simulation import observation_wrist_pose, pose_error, transform
from .rack_live_vision import RackLiveVision, TagNotFound, live_tag_id
from .rack_workcell_sim import load_simulation_model


LEFT_JOINTS = tuple(f'LARM_JOINT{i}' for i in range(6))
RIGHT_JOINTS = tuple(f'RARM_JOINT{i}' for i in range(6))
WRIST_ROLL_INDEX = JOINT_NAMES.index('LARM_JOINT5')
MAX_SPEED = .15  # rad/s
CLEARANCE = .01  # metres, to the modeled workcell
JOG_PERIOD = .05
JOG_SPEED = .25  # rad/s
DIRECT_COMMAND = '/fullbody_controller/command'
DIRECT_ACTION = '/fullbody_controller/follow_joint_trajectory_action'
ADMITTANCE_MANAGER = '/nextage_control/controller_manager/list_controllers'
ADMITTANCE_COMMAND = '/nextage_control/fullbody_controller/joint_trajectory'
ADMITTANCE_ACTION = '/nextage_control/fullbody_controller/follow_joint_trajectory'


def time_path(path):
    """Use a minimum-jerk profile along the collision-checked joint path."""
    along = np.r_[0., np.cumsum(np.abs(np.diff(path, axis=0)).max(axis=1))]
    distance = along[-1]
    if distance < 1e-4:
        return np.empty(0), np.empty((0, path.shape[1]))
    # The minimum-jerk profile peaks at 1.875 times its average speed.
    duration = max(.2, 1.875 * distance / MAX_SPEED)
    fractions = np.linspace(0., 1., int(np.ceil(duration / .08)) + 1)[1:]
    progress = fractions ** 3 * (10. - 15. * fractions + 6. * fractions ** 2)
    return fractions * duration, np.column_stack([
        np.interp(progress * distance, along, column) for column in path.T])


def observation_pose(station, config, fork_to_wrist):
    fork = transform(station['fork_xyz'], config['fork_rpy'])
    options = {**config, **station}
    exchange = station.get('hardware_exchange') or {}
    recorded = exchange.get('observation_wrist_xyz')
    if recorded is not None:
        if 'observation_wrist_rpy' in exchange:
            return transform(recorded, exchange['observation_wrist_rpy'])
        pose = fork @ fork_to_wrist
        pose[:3, 3] = recorded
        return pose
    if 'hardware_observation_yaw_deg' in options:
        options['observation_yaw_deg'] = options['hardware_observation_yaw_deg']
    return observation_wrist_pose(fork @ fork_to_wrist, fork, options)


def world_bounds(mesh, pose):
    corners = trimesh.transform_points(trimesh.bounds.corners(mesh.bounds), pose)
    return corners.min(axis=0), corners.max(axis=0)


@contextmanager
def claim_controller(domain):
    """Serialize commands from the Viser and EusLisp processes on this host."""
    path = Path(gettempdir()) / f'nextage-rack-fullbody-{os.getuid()}-{domain}.lock'
    fd = os.open(path, os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
    try:
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError('別のラック動作が実行中です。') from exc
        yield
    finally:
        os.close(fd)


class RackPlanner:
    def __init__(self, robot_xml, rack_path, boxes):
        self.robot = load_simulation_model(robot_xml)
        self.joints = {joint.name: joint for joint in self.robot.joint_list}
        self.left = [self.joints[name] for name in LEFT_JOINTS]
        self.wrist = self.left[-1].child_link
        links = {link.name: link for link in self.robot.link_list if link.collision_mesh is not None}
        self.body_collision_links = [link for name, link in links.items() if not name.startswith('parked_')]
        self.payload = ()
        self.contact_pairs = frozenset()
        self.clearance = CLEARANCE
        self.moving_links = {}
        for name, link in links.items():
            ancestor = link
            while ancestor is not None:
                if ancestor is self.left[0].child_link:
                    self.moving_links[name] = link
                    break
                ancestor = ancestor.parent
        if not self.moving_links:
            raise RuntimeError('No left-arm collision geometry in the NEXTAGE model')
        articulated = {joint.child_link for joint in self.robot.joint_list}
        self.rigid_roots = {}
        for name, link in links.items():
            while link not in articulated and link.parent is not None:
                link = link.parent
            self.rigid_roots[name] = link
        self.self_collision = SelfCollision(
            self.robot, {name: link.collision_mesh for name, link in links.items()
                         if not name.startswith('parked_')}, margin=0., confirm=True)
        obstacles = []
        for name, pose, dims, _ in boxes:
            obstacles.append((name, trimesh.creation.box(extents=dims), pose))
        for name in ('rack_frame', 'rack_forks'):
            mesh = trimesh.load_mesh(rack_path / f'{name}.stl')
            mesh.apply_scale(.001)
            obstacles.append((name, mesh, np.eye(4)))
        for name, link in links.items():
            if name.startswith('parked_'):
                obstacles.append((name, link.collision_mesh, link.worldcoords().T()))
        self.nominal_obstacles = obstacles
        self.place_rack(np.eye(4))

    def place_rack(self, correction):
        self.obstacles = [(name, mesh, correction @ pose if name.startswith(
            ('rack_', 'parked_', 'Tag ')) else pose)
            for name, mesh, pose in self.nominal_obstacles]
        self.bounds = np.asarray([world_bounds(mesh, pose) for _, mesh, pose in self.obstacles])

    def set_angles(self, joints, angles):
        for joint, angle in zip(joints, angles, strict=True):
            joint.joint_angle(float(angle))

    def set_body(self, current):
        body = [self.joints[name] for name in JOINT_NAMES]
        if any(not joint.min_angle <= angle <= joint.max_angle
               for joint, angle in zip(body, current, strict=True)):
            raise RuntimeError('実機の関節角がモデルの関節範囲外です。')
        self.set_angles(body, current)
        return np.array([current[JOINT_NAMES.index(name)] for name in LEFT_JOINTS])

    def solve(self, target, names=LEFT_JOINTS, *, iterations=120, position_tolerance=None):
        joints = [self.joints[name] for name in names]
        wrist = joints[-1].child_link
        goal = Coordinates(pos=target[:3, 3], rot=target[:3, :3])
        result = self.robot.inverse_kinematics(
            goal, move_target=wrist, joint_list=joints, stop=iterations, warn_if_fail=False,
            thre=None if position_tolerance is None else position_tolerance / 2,
            rthre=None if position_tolerance is None else .0005)
        pos, rot = pose_error(wrist.worldcoords().T(), target)
        if result is False or pos > (position_tolerance or .001) or rot > .01:
            return None
        return np.array([joint.joint_angle() for joint in joints])

    def plan(self, current, target, seed, cancelled):
        start = self.set_body(current)
        failure = 'Scikit-Robot の IK が成立しませんでした。'
        for initial in (start, seed):
            if cancelled.is_set():
                raise RuntimeError('計画をキャンセルしました。')
            self.set_angles(self.left, initial)
            end = self.solve(target)
            if end is None:
                continue
            count = int(np.ceil(np.max(np.abs(end - start)) / .02)) + 2
            path = np.linspace(start, end, count)
            try:
                self.check_path(path, cancelled)
            except ValueError as exc:
                failure = str(exc)
                continue
            return time_path(path)
        raise RuntimeError(failure)

    def plan_cartesian(self, current, target, cancelled):
        start_q = self.set_body(current)
        start = self.wrist.worldcoords().T()
        distance, angle = pose_error(start, target)
        count = max(2, int(np.ceil(max(distance / .004, angle / .02))))
        interpolate = Slerp([0., 1.], Rotation.from_matrix([start[:3, :3], target[:3, :3]]))
        path = [start_q]
        for fraction in np.linspace(0., 1., count + 1)[1:]:
            if cancelled.is_set():
                raise RuntimeError('計画をキャンセルしました。')
            step = transform((1. - fraction) * start[:3, 3] + fraction * target[:3, 3])
            step[:3, :3] = interpolate(fraction).as_matrix()
            angles = self.solve(step)
            if angles is None:
                raise RuntimeError('手首の直線軌道で IK が成立しません。')
            samples = int(np.ceil(np.max(np.abs(angles - path[-1])) / .02))
            path.extend(np.linspace(path[-1], angles, max(2, samples + 1))[1:])
        self.check_path(path, cancelled)
        return time_path(np.asarray(path))

    def plan_wrist_roll(self, current, angle, cancelled):
        start = self.set_body(current)
        wrist_joint = self.left[-1]
        if not wrist_joint.min_angle <= angle <= wrist_joint.max_angle:
            raise ValueError('手首の探索角が関節範囲外です。')
        end = start.copy()
        end[-1] = angle
        count = int(np.ceil(abs(angle - start[-1]) / .02)) + 2
        path = np.linspace(start, end, count)
        self.check_path(path, cancelled)
        return time_path(path)

    def check_path(self, path, cancelled):
        for angles in path:
            if cancelled.is_set():
                raise RuntimeError('計画をキャンセルしました。')
            self.set_angles(self.left, angles)
            for pair in self.self_collision.new_pairs():
                first, second = pair
                if (any(name in self.moving_links for name in pair)
                        and self.rigid_roots[first] is not self.rigid_roots[second]):
                    raise ValueError(f'自己干渉を検出しました。{", ".join(sorted(pair))}')
            moving = [(link.name, link.collision_mesh, link.worldcoords().T())
                      for link in self.moving_links.values()]
            wrist = self.wrist.worldcoords().T()
            for name, mesh, offset in self.payload:
                pose = wrist @ offset
                moving.append((name, mesh, pose))
                lower, upper = world_bounds(mesh, pose)
                for link in self.body_collision_links:
                    if (name, link.name) in self.contact_pairs:
                        continue
                    link_pose = link.worldcoords().T()
                    other_min, other_max = world_bounds(link.collision_mesh, link_pose)
                    gap = np.maximum(other_min - upper, lower - other_max)
                    if (np.all(gap < self.clearance) and
                            mesh_pair_distance(mesh, link.collision_mesh, pose, link_pose) < self.clearance):
                        raise ValueError(f'保持工具との干渉を検出しました。{name} / {link.name}')
            for link_name, mesh, pose in moving:
                lower, upper = world_bounds(mesh, pose)
                gap = np.maximum(self.bounds[:, 0] - upper, lower - self.bounds[:, 1])
                candidates, = np.nonzero(np.all(gap < self.clearance, axis=1))
                for index in candidates:
                    name, obstacle, fixed_pose = self.obstacles[index]
                    if ((link_name, name) not in self.contact_pairs and
                            mesh_pair_distance(mesh, obstacle, pose, fixed_pose) < self.clearance):
                        raise ValueError(f'作業セルのクリアランス不足。{link_name} / {name}')


class RackMotion:
    def __init__(self, interface, planner, config, jog_interface=None, *,
                 admittance=False, admittance_action=None, admittance_jog=None):
        self.interface = interface
        self.jog_interface = jog_interface
        self.admittance = admittance
        self.admittance_action = admittance_action
        self.admittance_jog = admittance_jog
        self.admittance_controllers = (interface.create_client(ListControllers, ADMITTANCE_MANAGER)
                                       if admittance_action is not None else None)
        self.planner = planner
        self.config = config
        self.vision = RackLiveVision(interface, config)
        self.cancel_requested = Event()
        self.busy = Lock()

    def cancel(self):
        self.cancel_requested.set()

    def set_admittance(self, enabled):
        if enabled and self.admittance_action is None:
            raise RuntimeError('アドミッタンス参照入力が設定されていません。')
        with self.busy:
            self.admittance = bool(enabled)

    @property
    def action_interface(self):
        return self.admittance_action if self.admittance else self.interface

    def check_command_path(self):
        publishers = self.interface.get_publishers_info_by_topic(DIRECT_COMMAND)
        names = {item.node_name for item in publishers}
        if 'admittance_transport' in names:
            raise RuntimeError('nextage_tutorials の単独アドミッタンスを停止してください。')
        if not self.admittance and 'nextage_topic_hardware' in names:
            raise RuntimeError('実機のアドミッタンス経路が起動中です。アドミッタンスを選んでください。')
        if self.admittance and 'nextage_topic_hardware' not in names:
            raise RuntimeError('agentic_mp の実機用アドミッタンス経路が見つかりません。')
        if self.admittance and names - {'nextage_topic_hardware'}:
            raise RuntimeError('別のノードが全身コントローラの指令トピックを使用しています。')

    def check_admittance_chain(self):
        service = self.admittance_controllers
        if service is None or not service.wait_for_service(timeout_sec=2.):
            raise RuntimeError('着脱用の参照経路の状態を取得できません。'
                               'Viser の「着脱用の参照経路を起動」を押してください。')
        request = service.call_async(ListControllers.Request())
        deadline = time.monotonic() + 2.
        while not request.done() and time.monotonic() < deadline:
            time.sleep(.02)
        if not request.done():
            request.cancel()
            raise RuntimeError('アドミッタンスのコントローラ状態を取得できません。')
        states = {state.name: state for state in request.result().controller}
        required = ('fullbody_controller', 'left_admittance', 'right_admittance')
        inactive = [name for name in required if name not in states or states[name].state != 'active']
        if inactive:
            raise RuntimeError(f'着脱用の参照コントローラが停止中です（{", ".join(inactive)}）。'
                               '参照経路のログを確認し、参照経路だけを停止してから起動し直してください。')
        references = {f'{controller}/{joint}/position'
                      for controller, joints in (('left_admittance', LEFT_JOINTS),
                                                 ('right_admittance', RIGHT_JOINTS))
                      for joint in joints}
        if not references.issubset(states['fullbody_controller'].claimed_interfaces):
            raise RuntimeError('全身軌道コントローラが両腕のアドミッタンス参照入力に接続されていません。')

    def fresh_state(self):
        try:
            return dict(zip(JOINT_NAMES, self.interface.read_joints(), strict=True))
        except RuntimeError:
            return None

    def reference_action_is_ready(self):
        return self.admittance_action._action.server_is_ready()

    def check_output_ready(self):
        if self.admittance:
            self.check_admittance_chain()
        if not self.action_interface._action.wait_for_server(timeout_sec=2.):
            if self.admittance:
                raise RuntimeError('着脱用の参照コントローラの軌道アクションを待っています。'
                                   '「参照アクション」が接続済みになってからサーボオンを押してください。')
            raise RuntimeError(f'軌道アクション {DIRECT_ACTION} が見つかりません。')
        self.interface.wait_for_state(timeout=2.)
        self.check_command_path()

    @contextmanager
    def wrist_jog(self, names):
        indices = [JOINT_NAMES.index(name) for name in names]
        with self.busy, claim_controller(self.interface.context.get_domain_id()):
            node = self.admittance_jog if self.admittance else self.jog_interface
            if node is None:
                raise RuntimeError('手首の追従用 ROS ノードがありません。')
            self.check_output_ready()
            sent = False

            def step(target):
                nonlocal sent
                if self.cancel_requested.is_set():
                    return False
                measured = np.asarray(node.read_joints())
                self.planner.set_body(measured)
                wrist = self.planner.joints[names[-1]].child_link.worldcoords().T()
                displacement = target[:3, 3] - wrist[:3, 3]
                rotation = Rotation.from_matrix(target[:3, :3] @ wrist[:3, :3].T).as_rotvec()
                distance, angle = np.linalg.norm(displacement), np.linalg.norm(rotation)
                if distance < .0008 and angle < .008:
                    return True
                wrist[:3, 3] += displacement * min(1., .004 / max(distance, 1e-8))
                wrist[:3, :3] = Rotation.from_rotvec(
                    rotation * min(1., .025 / max(angle, 1e-8))).as_matrix() @ wrist[:3, :3]
                solution = self.planner.solve(wrist, names, iterations=30)
                if solution is None or not np.isfinite(solution).all():
                    return False
                joints = [self.planner.joints[name] for name in names]
                if any(not joint.min_angle <= value <= joint.max_angle
                       for joint, value in zip(joints, solution, strict=True)):
                    return False
                difference = solution - measured[indices]
                if np.max(np.abs(difference)) > .20:
                    return False
                limit = JOG_PERIOD * JOG_SPEED
                command = measured.copy()
                command[indices] += np.clip(difference, -limit, limit)
                if not self.cancel_requested.is_set():
                    self.check_command_path()
                    node.command_joints(command, 2 * JOG_PERIOD, start=measured)
                    sent = True
                return True

            private_publisher = node._publisher
            if not self.admittance:
                from trajectory_msgs.msg import JointTrajectory

                node._publisher = node.create_publisher(JointTrajectory, DIRECT_COMMAND, 10)
            try:
                deadline = time.monotonic() + 3.
                while not node._publisher.get_subscription_count():
                    if self.cancel_requested.is_set() or time.monotonic() >= deadline:
                        raise RuntimeError('手首追従の指令トピックに接続できません。')
                    time.sleep(.025)
                yield step
            finally:
                try:
                    if sent:
                        self.check_command_path()
                        measured = node.read_joints()
                        node.command_joints(measured, 2 * JOG_PERIOD, start=measured)
                finally:
                    if node._publisher is not private_publisher:
                        node.destroy_publisher(node._publisher)
                        node._publisher = private_publisher

    def go(self, target, seed, *, execute):
        with self.busy:
            current = self.interface.wait_for_state()
            times, path = self.planner.plan(current, target, seed, self.cancel_requested)
            if not len(times):
                return 'すでに観測姿勢にいます。'
            if not execute:
                return f'計画済み {len(times)} 点、{times[-1]:.1f} 秒。'
            with claim_controller(self.interface.context.get_domain_id()):
                self.send(current, times, path)
            return '観測姿勢に到達しました。'

    def go_fixed(self, station, overhead, *, execute):
        profile = station.get('hardware_fixed_approach')
        if profile is None:
            return self.go(overhead, station['initial_seed'], execute=execute)

        planner = self.planner
        berth = trimesh.creation.box(extents=profile['occupied_bay_size'])
        waypoint = overhead.copy()
        waypoint[:3, 3] = profile['waypoint_xyz']
        stop = overhead.copy()
        stop[2, 3] = profile['stop_z']
        if not 0. < overhead[2, 3] - stop[2, 3] < self.config['lift_distance']:
            raise ValueError('固定下降距離が設定範囲外です。')
        with self.busy, claim_controller(self.interface.context.get_domain_id()):
            original = planner.nominal_obstacles
            planner.nominal_obstacles = [*original, (
                'occupied Generic bay', berth, transform(profile['occupied_bay_center']))]
            try:
                planner.place_rack(np.eye(4))
                current = self.interface.wait_for_state()
                planner.set_body(current)
                start = planner.wrist.worldcoords().T()
                error, angle = pose_error(start, stop)
                if error < .0015 and angle < .01:
                    return 'すでに固定位置にいます。'
                aligned = (np.linalg.norm(start[:2, 3] - stop[:2, 3]) < .003 and
                           start[2, 3] >= stop[2, 3] and angle < .01)
                legs = ([(stop, True)] if aligned else
                        [(waypoint, False), (overhead, True), (stop, True)])
                state = current
                planned = []
                for target, cartesian in legs:
                    if cartesian:
                        times, path = planner.plan_cartesian(state, target, self.cancel_requested)
                    else:
                        times, path = planner.plan(state, target, station['initial_seed'],
                                                   self.cancel_requested)
                    planned.append((state, target, times, path))
                    if len(path):
                        state = list(state)
                        for name, value in zip(LEFT_JOINTS, path[-1], strict=True):
                            state[JOINT_NAMES.index(name)] = value
                if not execute:
                    return f'固定位置 Z={stop[2, 3]*1000:.0f} mm まで計画済み。'

                for index, (state, target, times, path) in enumerate(planned):
                    if not len(times):
                        continue
                    if index == len(planned) - 1:
                        current = self.interface.wait_for_state()
                        times, path = planner.plan_cartesian(current, target, self.cancel_requested)
                        if len(times):
                            with self.fixed_descent_guard(profile['force_change_n']) as guard:
                                self.send(current, times, path, guard=guard)
                    else:
                        self.send(state, times, path)
                planner.set_body(self.interface.wait_for_state())
                error, angle = pose_error(planner.wrist.worldcoords().T(), stop)
                if error > .003 or angle > .025:
                    raise RuntimeError('手首が固定位置の終点に達していません。')
                return f'固定位置 Z={stop[2, 3]*1000:.0f} mm に到達しました。'
            finally:
                planner.nominal_obstacles = original
                planner.place_rack(np.eye(4))

    @contextmanager
    def fixed_descent_guard(self, max_change):
        sample = None

        def read_force(message):
            nonlocal sample
            force = message.wrench.force
            vector = np.array([force.x, force.y, force.z])
            if np.isfinite(vector).all():
                sample = time.monotonic(), vector

        def fresh_force():
            latest = sample
            if latest is None or time.monotonic() - latest[0] > .4:
                raise RuntimeError('左手力センサの最新のフィードバックがありません。')
            return latest[1]

        subscription = self.interface.create_subscription(
            WrenchStamped, '/left_ft/force_torque', read_force, qos_profile_sensor_data)
        try:
            deadline = time.monotonic() + 2.
            while sample is None and not self.cancel_requested.is_set() and time.monotonic() < deadline:
                time.sleep(.02)
            baseline = fresh_force()

            def guard():
                if np.linalg.norm(fresh_force() - baseline) > max_change:
                    raise RuntimeError('左手の力変化が設定した上限を超えました。')

            yield guard
        finally:
            self.interface.destroy_subscription(subscription)

    def approach_rack(self, station, fork_to_wrist, on_phase):
        stand_off = self.config['hardware_preseat_distance']
        if not .025 <= stand_off < self.config['lift_distance']:
            raise RuntimeError('差し込み前の退避距離は 25 mm 以上に設定してください。')
        with self.busy, claim_controller(self.interface.context.get_domain_id()):
            if station.get('hardware_tool', station['tool']) != station['tool']:
                tag_id = live_tag_id(station)
                on_phase(f'WAIT_FOR_APRILTAG：現在の姿勢で実機の Tag {tag_id} を待機')
                stopped = self.interface.wait_for_state()
                fork = self.vision.read_fork(
                    station, stopped, self.interface.read_joints, self.cancel_requested)
                x, y, z = fork[:3, 3] * 1000
                return (f'Tag {tag_id} 検出。フォーク位置 {x:.1f}, {y:.1f}, {z:.1f} mm。'
                        '実機の工具に対応する衝突モデルが必要です。')
            target = observation_pose(station, self.config, fork_to_wrist)
            seed = station['initial_seed']
            on_phase('OBSERVE：観測姿勢へ移動')
            current = self.interface.wait_for_state()
            times, path = self.planner.plan(current, target, seed, self.cancel_requested)
            if len(times):
                self.send(current, times, path)
            on_phase('WAIT_FOR_APRILTAG：実機のタグ検出を待機')
            fork = self.find_fork(station, on_phase)
            nominal = transform(station['fork_xyz'], self.config['fork_rpy'])
            self.planner.place_rack(fork @ np.linalg.inv(nominal))
            try:
                dock = fork @ fork_to_wrist
                above = dock.copy()
                above[:3, 3] += fork[:3, 2] * self.config['lift_distance']
                on_phase('ABOVE_PARKED_TOOL：検出したフォークの上へ移動')
                current = self.interface.wait_for_state()
                times, path = self.planner.plan(current, above, seed, self.cancel_requested)
                if len(times):
                    self.send(current, times, path)
                preseat = dock.copy()
                preseat[:3, 3] += fork[:3, 2] * stand_off
                on_phase('LOWER_TO_PRESEAT：脱着位置の手前まで下降')
                current = self.interface.wait_for_state()
                times, path = self.planner.plan_cartesian(current, preseat, self.cancel_requested)
                if len(times):
                    self.send(current, times, path)
                return f'PRESEAT：脱着位置の {stand_off*1000:.0f} mm 上で停止しました。'
            finally:
                self.planner.place_rack(np.eye(4))

    def find_fork(self, station, on_phase):
        read = self.interface.read_joints
        reference = self.interface.wait_for_state()
        offsets = self.config.get('tag_search_wrist_offsets_deg', ())
        try:
            return self.vision.read_fork(station, reference, read, self.cancel_requested)
        except TagNotFound as exc:
            if not offsets or not self.vision.camera_pose_available():
                raise RuntimeError(f'{exc} 観測位置で停止しました。') from exc

        def plan_roll(angle):
            current = self.interface.wait_for_state()
            stationary = np.delete(np.subtract(current, reference), WRIST_ROLL_INDEX)
            if np.max(np.abs(stationary)) > .01:
                raise RuntimeError('探索中に手首以外の関節角が変わりました。')
            times, path = self.planner.plan_wrist_roll(current, angle, self.cancel_requested)
            return current, times, path

        reference_angle = reference[WRIST_ROLL_INDEX]
        for offset in offsets:
            try:
                current, times, path = plan_roll(reference_angle + np.deg2rad(offset))
            except ValueError as exc:
                on_phase(f'SCAN_WRIST：{offset:+g}° をスキップ。{exc}')
                continue
            on_phase(f'SCAN_WRIST：LARM_JOINT5 を待機角から {offset:+g}° に移動')
            if len(times):
                self.send(current, times, path)
            stopped = self.interface.wait_for_state()
            try:
                return self.vision.read_fork(station, stopped, read, self.cancel_requested)
            except TagNotFound:
                continue

        try:
            current, times, path = plan_roll(reference_angle)
        except ValueError as exc:
            raise RuntimeError(f'AprilTag を検出できず、待機角に戻る軌道も成立しません。{exc}') from exc
        if len(times):
            on_phase('RETURN_WRIST：LARM_JOINT5 を待機角に戻す')
            self.send(current, times, path)
        raise RuntimeError(f'AprilTag {live_tag_id(station)} を検出できず、観測位置で停止しました。')

    def send(self, current, times, path, guard=None):
        self.check_output_ready()
        action = self.action_interface
        if np.max(np.abs(np.subtract(current, self.interface.read_joints()))) > .01:
            raise RuntimeError('計画後に関節角が変わりました。再度計画してください。')
        if self.cancel_requested.is_set():
            raise RuntimeError('実行をキャンセルしました。')
        if guard is not None:
            guard()
        done = Event()
        guard_errors = []

        def watch_cancel():
            while not done.wait(.05):
                if not guard_errors:
                    try:
                        self.check_command_path()
                        if guard is not None:
                            guard()
                    except RuntimeError as exc:
                        guard_errors.append(exc)
                        self.cancel_requested.set()
                if self.cancel_requested.is_set() and action.cancel() is not None:
                    return

        watcher = Thread(target=watch_cancel, daemon=True)
        watcher.start()
        try:
            action.send_trajectory(path.tolist(), times.tolist(), names=LEFT_JOINTS, start=current)
        except (RuntimeError, TimeoutError):
            if guard_errors:
                raise guard_errors[0]
            raise
        finally:
            done.set()
            watcher.join()
        if guard_errors:
            raise guard_errors[0]
        deadline = time.monotonic() + 1.
        while time.monotonic() < deadline:
            final = self.fresh_state()
            if final is not None and all(abs(final[name] - value) <= .02
                                         for name, value in zip(LEFT_JOINTS, path[-1], strict=True)):
                return
            time.sleep(.03)
        raise RuntimeError('実機の関節角が計画の終点に達していません。')


@contextmanager
def rack_motion(robot_xml, rack_path, boxes, config, *, enable_jog=False, admittance=False):
    planner = RackPlanner(robot_xml, rack_path, boxes)
    context = Context()
    rclpy.init(args=[], context=context)
    executor = SingleThreadedExecutor(context=context)
    speed = float(max([MAX_SPEED, *(station.get('hardware_taught_detach', {}).get('max_joint_speed', MAX_SPEED)
                                  for station in config.get('stations', {}).values())]))
    nodes = []

    def make_interface(name, mode, command, action, limit, timeout):
        node = NextageInterface(context=context, cli_args=['--ros-args', '-r', f'__node:={name}'],
                                parameter_overrides=[
            Parameter('command_mode', value=mode), Parameter('command_topic', value=command),
            Parameter('action_name', value=action), Parameter('max_joint_speed', value=limit),
            Parameter('state_timeout', value=timeout),
        ])
        executor.add_node(node)
        nodes.append(node)
        return node

    interface = make_interface('nextage_interface', 'action', '~/unused_command',
                               DIRECT_ACTION, speed, 1.)
    admittance_action = None
    if enable_jog or admittance:
        admittance_action = make_interface('nextage_admittance_interface', 'action', '~/unused_command',
                                            ADMITTANCE_ACTION, speed, 1.)
    jog_interface = admittance_jog = None
    if enable_jog:
        jog_interface = make_interface('nextage_wrist_jog', 'topic', '~/unused_command',
                                       DIRECT_ACTION, JOG_SPEED, .35)
        admittance_jog = make_interface('nextage_admittance_jog', 'topic', ADMITTANCE_COMMAND,
                                        ADMITTANCE_ACTION, JOG_SPEED, .35)
    thread = Thread(target=executor.spin, daemon=True)
    thread.start()
    motion = RackMotion(interface, planner, config, jog_interface, admittance=admittance,
                        admittance_action=admittance_action, admittance_jog=admittance_jog)
    try:
        yield motion
    finally:
        motion.cancel()
        with motion.busy:
            executor.shutdown()
            thread.join()
            for node in reversed(nodes):
                node.destroy_node()
            context.try_shutdown()
