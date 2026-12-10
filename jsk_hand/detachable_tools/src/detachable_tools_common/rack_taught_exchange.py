"""Replay the taught left-hand tool exchange without force feedback."""

from contextlib import contextmanager
from pathlib import Path
import time

from controller_manager_msgs.srv import ListControllers
import numpy as np
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation, Slerp
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger
import yaml

from hand_controller.hand_interface import HandInterface
from .fork_simulation import pose_error, transform
from .rack_exchange_io import DETACH_JOINT
from .rack_hardware_motion import JOINT_NAMES, LEFT_JOINTS, claim_controller


@contextmanager
def detacher_pulse(motion, *, attach=False):
    """Operate the left latch and update the hand manager after encoder motion."""
    node = motion.interface
    name = 'joint_group_effort_controller'
    client = node.create_client(ListControllers, '/lhand/controller_manager/list_controllers')
    tool = node.create_client(Trigger, f'/lhand/set_tool/{"forceps" if attach else "detacher"}')
    pub = node.create_publisher(Float64MultiArray, f'/lhand/{name}/commands', 10)
    hand = None

    def receive(msg):
        nonlocal hand
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        if 0. <= node.get_clock().now().nanoseconds*1e-9 - stamp < .5:
            hand = (time.monotonic(), dict(zip(msg.name, msg.position)))

    sub = node.create_subscription(JointState, '/lhand/joint_states', receive, qos_profile_sensor_data)

    def wait(test, timeout):
        end = time.monotonic() + timeout
        while not test():
            if motion.cancel_requested.is_set():
                raise RuntimeError('デタッチをキャンセルしました。')
            if time.monotonic() >= end:
                raise RuntimeError('左手のデタッチャの状態を受信できません。')
            time.sleep(.025)

    def angle():
        sample = hand
        if sample is None or time.monotonic() - sample[0] > .4 or DETACH_JOINT not in sample[1]:
            raise RuntimeError('サイドギアの関節状態が途切れました。')
        value = sample[1][DETACH_JOINT]
        if not np.isfinite(value):
            raise RuntimeError('サイドギアの関節角が無効です。')
        return value

    def pulse(duration):
        direction = -1. if attach else 1.
        current = direction * HandInterface.DETACH_CURRENT_MA
        effort = HandInterface.detach_effort_from_current(current)
        before = angle()
        try:
            end = time.monotonic() + duration
            while time.monotonic() < end:
                if motion.cancel_requested.is_set():
                    raise RuntimeError('サイドギアを停止しました。')
                angle()
                pub.publish(Float64MultiArray(data=[effort]))
                time.sleep(.025)
        finally:
            for _ in range(4):
                pub.publish(Float64MultiArray(data=[0.]))
                time.sleep(.025)
        if direction * (angle() - before) < .05:
            raise RuntimeError('指定方向へのサイドギアの回転を確認できません。')
        updated = tool.call_async(Trigger.Request())
        wait(updated.done, 15.)
        response = updated.result()
        if not response.success:
            raise RuntimeError(f'左手の工具状態を切り替えられません。{response.message}')

    try:
        if not client.wait_for_service(timeout_sec=3.) or not tool.wait_for_service(timeout_sec=3.):
            raise RuntimeError('左手のコントローラに接続できません。')
        future = client.call_async(ListControllers.Request())
        wait(future.done, 3.)
        states = future.result().controller
        if not any(item.name == name and item.state == 'active'
                   and list(item.claimed_interfaces) == [f'{DETACH_JOINT}/effort'] for item in states):
            raise RuntimeError('左手サイドギアのコントローラを有効にしてください。')
        wait(lambda: hand is not None and pub.get_subscription_count() > 0, 4.)
        if attach and 'lhand_forceps_joint' in hand[1]:
            raise RuntimeError('左手にはすでに Forceps が登録されています。')
        if not attach and 'lhand_forceps_joint' not in hand[1]:
            raise RuntimeError('左手の Forceps を検出できません。')
        angle()
        yield pulse
    finally:
        node.destroy_subscription(sub)
        node.destroy_publisher(pub)
        node.destroy_client(client)
        node.destroy_client(tool)


class TaughtExchange:
    def __init__(self, motion, station, execute, on_phase):
        self.motion, self.station, self.execute, self.on_phase = motion, station, execute, on_phase
        self.planner = motion.planner
        self.profile = station['hardware_taught_detach']
        document = yaml.safe_load(Path(self.profile['waypoints_file']).read_text())
        self.points = document['waypoints']
        self.transitions = document['transitions']
        self.current = motion.interface.wait_for_state()
        self.speed = self.profile['max_joint_speed']
        self.release_duration = self.profile['release_duration_s']
        if not 0. < self.release_duration <= 1.:
            raise ValueError('サイドギアの解除指令は 1 秒以内に設定してください。')
        if not 0. < self.speed <= .40:
            raise ValueError('教示軌道の速度上限は 0.40 rad/s 以下にしてください。')

    def wrist(self):
        self.planner.set_body(self.current)
        return self.planner.wrist.worldcoords().T()

    def pose(self, name):
        point = self.points[name]
        if point['reference_frame'] != 'WAIST' or point['link'] != 'LARM_JOINT5_Link':
            raise ValueError(f'{name} の座標系が教示動作と合いません。')
        result = transform(point['position_m'])
        result[:3, :3] = Rotation.from_quat(point['quaternion_xyzw']).as_matrix()
        if not np.isfinite(result).all():
            raise ValueError(f'{name} に無効な座標があります。')
        return result

    def send(self, times, path):
        if not len(times):
            return
        if self.execute:
            self.motion.send(self.current, times, path)
            self.current = self.motion.interface.wait_for_state()
        else:
            current = dict(zip(JOINT_NAMES, self.current, strict=True))
            current.update(zip(LEFT_JOINTS, path[-1], strict=True))
            self.current = [current[name] for name in JOINT_NAMES]

    def linear(self, target, seconds, *, wrist_swing_deg=0.):
        if not np.isfinite(seconds) or seconds <= 0:
            raise ValueError('教示区間の時間は正の秒数で指定してください。')
        start = self.wrist()
        distance, angle = pose_error(start, target)
        if distance < .0004 and angle < .004:
            return
        ticks = np.linspace(0., 1., 101)
        progress = ticks**3 * (10. - 15.*ticks + 6.*ticks**2)
        interpolate = Slerp([0., 1.], Rotation.from_matrix([start[:3, :3], target[:3, :3]]))
        path = [self.planner.set_body(self.current)]
        for fraction in progress[1:]:
            if self.motion.cancel_requested.is_set():
                raise RuntimeError('教示軌道をキャンセルしました。')
            pose = transform((1.-fraction)*start[:3, 3] + fraction*target[:3, 3])
            pose[:3, :3] = interpolate(fraction).as_matrix()
            angles = self.planner.solve(pose, iterations=60, position_tolerance=.00008)
            if angles is None:
                raise RuntimeError('教示軌道の IK が成立しません。')
            angles[-1] += np.deg2rad(wrist_swing_deg) * np.sin(2*np.pi*fraction)
            if any(not joint.min_angle <= angle <= joint.max_angle
                   for joint, angle in zip(self.planner.left, angles, strict=True)):
                raise RuntimeError('教示軌道が関節範囲を超えます。')
            path.append(angles)
        path = np.asarray(path)
        speed = min(self.speed, self.motion.interface.max_joint_speed)
        duration = max(seconds, 1.02 * np.abs(np.diff(path, axis=0)).max()*100/speed)
        self.send(ticks[1:]*duration, path[1:])
        distance, angle = pose_error(self.wrist(), target)
        if distance > .0015 or angle > .012:
            raise RuntimeError('教示した手首位置に到達できませんでした。')

    def go_clear(self):
        clear = self.pose('waypoint0-3')
        seed = [self.points['waypoint0-3']['fullbody_joint_positions_rad'][name] for name in LEFT_JOINTS]
        times, path = self.planner.plan(self.current, clear, seed, self.motion.cancel_requested)
        self.send(times, path)

    def enter(self, start):
        actual = self.wrist()
        distance, angle = pose_error(actual, start)
        if distance < .008 and angle < .025:
            self.linear(start, 1.)
            return
        clear = self.pose('waypoint0-3')
        lifted = self.pose('waypoint0-2')
        if 'preparepoint0' in self.points and pose_error(actual, self.pose('preparepoint0'))[0] <= .005:
            self.linear(lifted, 2.)
            actual = self.wrist()
        if min(pose_error(actual, point)[0] for point in (clear, lifted)) > .005:
            self.go_clear()
        above = start.copy()
        above[2, 3] = clear[2, 3]
        self.linear(above, 2.5)
        self.linear(start, 2.)

    def tag_correction(self):
        feedback = self.profile.get('tag_feedback', {})
        if not feedback.get('enabled') or not self.execute:
            return np.zeros(3)
        reference = np.asarray(feedback['reference_fork_xyz'], dtype=float)
        if reference.shape != (3,) or not np.isfinite(reference).all():
            raise ValueError('AprilTag の教示時フォーク座標を設定してください。')
        self.on_phase('APRILTAG：ドック手前の位置補正')
        fork = self.motion.vision.read_fork(self.station, self.current,
                                           self.motion.interface.read_joints,
                                           self.motion.cancel_requested)
        offset = fork[:3, 3] - reference
        if np.linalg.norm(offset) > .003:
            raise RuntimeError('AprilTag の補正量が 3 mm を超えました。')
        offset[2] = 0.
        return offset

    def cycle(self, pulse):
        dock = self.pose('dockpoint0')
        approach_time = self.transitions['waypoint0-1_to_dockpoint0']['duration_s']
        feedback = self.profile.get('tag_feedback', {})
        offset = np.zeros(3)
        dock_distance, dock_angle = pose_error(self.wrist(), dock)
        if dock_distance <= .0015 and dock_angle <= .012:
            if np.linalg.norm(self.tag_correction()) > .001:
                raise RuntimeError('ドック位置と AprilTag の位置が合いません。')
        else:
            self.on_phase('WAYPOINT0-1')
            entrance = self.pose('waypoint0-1')
            entrance[[0, 2], 3] = dock[[0, 2], 3]
            self.enter(entrance)
            if feedback.get('enabled') and self.execute:
                before_dock = dock.copy()
                before_dock[1, 3] -= .01
                self.linear(before_dock, .85*approach_time)
                offset = self.tag_correction()
                approach_time *= .15
            dock[:3, 3] += offset
            self.linear(dock, approach_time)
        self.on_phase('DOCKPOINT0')
        self.on_phase('DETACH：サイドギアを解除方向へ')
        if pulse is not None:
            pulse(self.release_duration)
        self.on_phase('WAYPOINT0-2')
        lift = self.pose('waypoint0-2')
        lift[:2, 3] = dock[:2, 3]
        self.linear(lift, self.profile['lift_duration_s'])
        self.linear(self.pose('waypoint0-2'), .8)
        self.on_phase('WAYPOINT0-3')
        self.linear(self.pose('waypoint0-3'), self.transitions['waypoint0-2_to_waypoint0-3']['duration_s'])

    def attach(self, pulse):
        profile = self.station['hardware_taught_attach']
        target = self.pose(profile['seated_waypoint'])
        original_prepare = self.pose('preparepoint0')
        prepare = target.copy()
        prepare[2, 3] += .02
        actual = self.wrist()
        if min(pose_error(actual, point)[0] for point in (prepare, original_prepare)) > .008:
            lift = self.pose('waypoint0-2')
            clear = self.pose('waypoint0-3')
            if min(pose_error(actual, point)[0] for point in (lift, clear)) > .006:
                self.on_phase('WAYPOINT0-3：合体の開始位置へ移動')
                self.go_clear()
            self.on_phase('WAYPOINT0-2：ドックの上へ移動')
            lift[:2, 3] = prepare[:2, 3]
            self.linear(lift, self.transitions['waypoint0-2_to_waypoint0-3']['duration_s'])
        self.on_phase('PREPAREPOINT0：合体前の高さに移動')
        self.linear(prepare, self.transitions['waypoint0-2_to_preparepoint0']['duration_s'])
        search_depth = profile['search_depth_m']
        swing = profile['wrist_swing_deg']
        tighten_duration = profile['tighten_duration_s']
        if not 0. < search_depth < prepare[2, 3]-target[2, 3] or not 0. < swing <= 3.:
            raise ValueError('合体時の探索深さ、または手首の振り幅を確認してください。')
        if not 0. < tighten_duration <= 1.:
            raise ValueError('サイドギアの締結指令は 1 秒以内に設定してください。')
        offset = self.tag_correction()
        target[:3, 3] += offset
        if np.any(offset):
            prepare[:3, 3] += offset
            self.linear(prepare, 1.)
        entry = target.copy()
        entry[2, 3] += search_depth
        self.on_phase('PREPAREPOINT0：合体位置の手前まで下降')
        self.linear(entry, profile['preinsert_duration_s'])
        self.on_phase(f'INSERT：J5 を ±{swing:g}° 振りながら {search_depth*1000:g} mm 下降')
        self.linear(target, profile['search_duration_s'], wrist_swing_deg=swing)
        if pulse is not None:
            self.on_phase('ATTACH：サイドギアを締結方向へ')
            pulse(tighten_duration)


def run_taught_detach(motion, station, *, execute, on_phase):
    with motion.busy, claim_controller(motion.interface.context.get_domain_id()):
        cycle = TaughtExchange(motion, station, False, on_phase if not execute else lambda _: None)
        cycle.cycle(None)  # Verify the taught strokes before releasing the tool.
        if not execute:
            return 'go-detach: 教示動作の確認が完了しました。'
        with detacher_pulse(motion) as pulse:
            TaughtExchange(motion, station, True, on_phase).cycle(pulse)
        return 'go-detach: waypoint0-3 に到達しました。'


def run_taught_attach(motion, station, *, execute, on_phase):
    with motion.busy, claim_controller(motion.interface.context.get_domain_id()):
        cycle = TaughtExchange(motion, station, False, on_phase if not execute else lambda _: None)
        cycle.attach(None)
        if execute:
            with detacher_pulse(motion, attach=True) as pulse:
                TaughtExchange(motion, station, True, on_phase).attach(pulse)
            return 'go-attach: 左手の Forceps を認識しました。'
        return 'go-attach: J5 の探索と下降軌道を確認しました。'
