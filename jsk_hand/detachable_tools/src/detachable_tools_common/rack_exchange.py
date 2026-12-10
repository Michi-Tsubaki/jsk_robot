"""Reacquire the physical rack tag between short attach/detach moves."""

from pathlib import Path
import time

import numpy as np
from scipy.spatial.transform import Rotation, Slerp
import trimesh

from .fork_simulation import pose_error, transform
from .rack_exchange_io import ExchangeIO
from .rack_hardware_motion import JOINT_NAMES, LEFT_JOINTS, claim_controller
from .rack_live_vision import live_tag_id


FEMALE = ('native_female_ring', 'native_female_collar')
PARKED_BODY, PARKED_MALE = 'parked_exchange_body', 'parked_exchange_male'
HELD_BODY, HELD_MALE = 'held_exchange_body', 'held_exchange_male'
SELECTED_FORK = 'rack_exchange_fork'


def vector(config, name):
    value = np.asarray(config[name], dtype=float)
    if value.shape != (3,) or not np.isfinite(value).all():
        raise ValueError(f'{name} must contain three finite numbers')
    return value


def calibration(station):
    profile = station.get('hardware_exchange')
    if not profile or profile.get('calibrated') is not True:
        raise RuntimeError('このフォークの実機脱着校正（hardware_exchange）がありません。')
    try:
        for field in ('fork_to_tag_xyz', 'fork_to_tag_rpy', 'seated_wrist_xyz', 'seated_wrist_rpy',
                      'entry_offset_xyz', 'observation_wrist_xyz'):
            vector(profile, field)
        if 'observation_wrist_rpy' in profile:
            vector(profile, 'observation_wrist_rpy')
        entry = vector(profile, 'entry_offset_xyz')
        if abs(entry[2]) > .001 or np.linalg.norm(entry) < .025:
            raise ValueError('entry_offset_xyz must be a horizontal fork entrance offset of at least 25 mm')
        if not profile['camera_optical_frame']:
            raise ValueError('A calibrated camera optical frame is required')
        latch = profile['latch']
        intervals = [np.asarray(latch[key], float) for key in ('open_angle_rad', 'locked_angle_rad')]
        if any(pair.shape != (2,) or not np.all(np.isfinite(pair)) or pair[0] >= pair[1]
               for pair in intervals) or not (intervals[0][1] < intervals[1][0]
                                              or intervals[1][1] < intervals[0][0]):
            raise ValueError('Latch angle windows must be finite and disjoint')
        for key in ('attach_effort_nm', 'detach_effort_nm', 'max_force_change_n', 'timeout_s'):
            if not np.isfinite(latch[key]) or not latch[key]:
                raise ValueError(f'{key} must be finite and nonzero')
        if not (latch['attach_effort_nm'] * latch['detach_effort_nm'] < 0
                and 0 < latch['timeout_s'] <= 10 and latch['max_force_change_n'] > 0):
            raise ValueError('Check the calibrated latch directions, timeout and force change')
        if not 0 <= profile.get('blind_final_m', 0.) <= .005:
            raise ValueError('blind_final_m must be in [0, 0.005] m')
        if not 0 < profile.get('clearance_m', .002) <= .01:
            raise ValueError('clearance_m must be in (0, 0.01] m')
        if not .025 <= profile.get('preseat_m', .035) <= .08:
            raise ValueError('preseat_m must be in [0.025, 0.08] m')
        if not 0 < profile['pin_contact_m'] < profile.get('preseat_m', .035):
            raise ValueError('pin_contact_m must be smaller than the measured preseat height')
        for key in ('tool_body_mesh', 'tool_coupler_mesh'):
            if not Path(profile[key]).expanduser().is_file():
                raise ValueError(f'{key}: measured mesh file is missing')
    except (KeyError, TypeError) as exc:
        raise ValueError(f'実機脱着の校正項目が不足しています。{exc}') from exc
    return profile


def translate(pose, offset):
    result = pose.copy()
    result[:3, 3] += offset
    return result


def step_towards(start, end, metres):
    distance, angle = pose_error(start, end)
    ratio = min(1., metres / max(distance, 1e-10), .05 / max(angle, 1e-10))
    step = translate(start, (end[:3, 3] - start[:3, 3]) * ratio)
    step[:3, :3] = Slerp([0., 1.], Rotation.from_matrix([start[:3, :3], end[:3, :3]]))(ratio).as_matrix()
    return step


class ExchangeGeometry:
    """Switch the measured tool meshes between fork and wrist coordinates."""

    def __init__(self, planner, slot, nominal_fork, fork_to_wrist, profile):
        self.planner = planner
        self.original = planner.nominal_obstacles
        self.original_clearance = planner.clearance
        self.nominal_fork = nominal_fork
        self.wrist_to_fork = np.linalg.inv(fork_to_wrist)
        body = trimesh.load_mesh(Path(profile['tool_body_mesh']).expanduser())
        male = trimesh.load_mesh(Path(profile['tool_coupler_mesh']).expanduser())
        for mesh in (body, male):
            if mesh.is_empty or not np.isfinite(mesh.vertices).all() or max(mesh.extents) > 1.:
                raise ValueError('Tool meshes must be nonempty and in metres in the fork frame')
        self.body, self.male = body, male
        self.obstacles = []
        for name, mesh, pose in self.original:
            if name.startswith(f'parked_{slot}_'):
                continue
            if name != 'rack_forks':
                self.obstacles.append((name, mesh, pose))
                continue
            forks = mesh.split(only_watertight=False, repair=False)
            if len(forks) != 3:
                raise ValueError('Expected three separate fork meshes for contact checking')
            index = int(np.argmin([abs(part.centroid[0] - nominal_fork[0, 3]) for part in forks]))
            self.obstacles.extend((SELECTED_FORK if i == index else f'rack_other_fork_{i}', part, pose)
                                  for i, part in enumerate(forks))
        if not any(name == SELECTED_FORK for name, _, _ in self.obstacles):
            raise ValueError('Selected fork collision mesh is missing')
        self.clearance = profile.get('clearance_m', .002)

    def apply(self, fork, held, contact):
        planner = self.planner
        planner.clearance = self.clearance
        planner.nominal_obstacles = list(self.obstacles)
        if held:
            planner.payload = ((HELD_BODY, self.body, self.wrist_to_fork),
                               (HELD_MALE, self.male, self.wrist_to_fork))
            pairs = {(HELD_MALE, name) for name in FEMALE}
            if contact == 'fork':
                pairs.add((HELD_MALE, SELECTED_FORK))
        else:
            planner.payload = ()
            planner.nominal_obstacles.extend(((PARKED_BODY, self.body, self.nominal_fork),
                                              (PARKED_MALE, self.male, self.nominal_fork)))
            pairs = {(name, PARKED_MALE) for name in FEMALE} if contact == 'pin' else set()
        planner.contact_pairs = frozenset(pairs)
        planner.place_rack(fork @ np.linalg.inv(self.nominal_fork))

    def close(self):
        self.planner.payload = ()
        self.planner.contact_pairs = frozenset()
        self.planner.clearance = self.original_clearance
        self.planner.nominal_obstacles = self.original
        self.planner.place_rack(np.eye(4))


class RackExchange:
    def __init__(self, motion, slot, station, profile, execute, on_phase):
        self.motion, self.execute, self.on_phase = motion, execute, on_phase
        self.planner = motion.planner
        self.profile = profile
        self.station = {**station, 'live_camera_optical_frame': profile['camera_optical_frame'],
                        'live_fork_to_tag_xyz': profile['fork_to_tag_xyz'],
                        'live_fork_to_tag_rpy': profile['fork_to_tag_rpy']}
        self.seated = transform(profile['seated_wrist_xyz'], profile['seated_wrist_rpy'])
        nominal = transform(station['fork_xyz'], motion.config['fork_rpy'])
        self.geometry = ExchangeGeometry(self.planner, slot, nominal, self.seated, profile)
        self.current = motion.interface.wait_for_state()
        self.fork = self.read_live_fork()
        self.reference = self.fork.copy()
        self.last_seen = time.monotonic()
        self.steps = 0

    def read_live_fork(self, timeout=None):
        return self.motion.vision.read_fork(self.station, self.current,
                                            self.motion.interface.read_joints,
                                            self.motion.cancel_requested, timeout=timeout)

    def wrist_pose(self):
        self.planner.set_body(self.current)
        return self.planner.wrist.worldcoords().T()

    def goal(self, offset):
        return translate(self.fork @ self.seated, self.fork[:3, :3] @ offset)

    def move_step(self, goal, guard):
        times, path = self.planner.plan_cartesian(self.current, goal, self.motion.cancel_requested)
        if len(times):
            if self.execute:
                self.motion.send(self.current, times, path, guard=guard)
                self.current = self.motion.interface.wait_for_state()
            else:
                values = dict(zip(JOINT_NAMES, self.current, strict=True))
                values.update(zip(LEFT_JOINTS, path[-1], strict=True))
                self.current = [values[name] for name in JOINT_NAMES]
            self.steps += 1
        distance, angle = pose_error(self.wrist_pose(), goal)
        if distance > .003 or angle > .025:
            raise RuntimeError('手首が計画した脱着ステップの終点に達していません。')

    def set_geometry(self, start, end, held, contact):
        if contact == 'pin':
            dock = self.goal(np.zeros(3))
            axis = self.fork[:3, 2]
            heights = [(pose[:3, 3] - dock[:3, 3]) @ axis for pose in (start, end)]
            if min(heights) < -.0015:
                raise RuntimeError('校正された嵌合深さを超える軌道です。')
            if max(heights) > self.profile['pin_contact_m']:
                contact = None
        self.geometry.apply(self.fork, held, contact)

    def phase(self, name, offset, held, guard, *, contact=None, visual=True, step_m=.01, blind=False):
        self.follow(name, lambda: self.goal(offset), held, guard,
                    contact=contact, visual=visual, step_m=step_m, blind=blind)

    def follow(self, name, goal, held, guard, *, contact=None, visual=True, step_m=.01, blind=False):
        self.on_phase(name)
        blind_range = self.profile.get('blind_final_m', 0.) if blind else 0.
        for _ in range(180):
            pose = self.wrist_pose()
            target = goal()
            distance, angle = pose_error(pose, target)
            if distance < .0015 and angle < .01:
                return
            if (blind_range > 0. and distance <= blind_range and angle <= .01 and
                    time.monotonic() - self.last_seen <= 2.):
                self.on_phase('FINAL_STROKE：直前のタグ計測から姿勢を固定して最終ストローク')
                self.set_geometry(pose, target, held, contact)
                self.move_step(target, guard)
                return
            if self.execute and visual:
                estimate = self.read_live_fork()
                translation, rotation = pose_error(estimate, self.reference)
                if translation > .003 or rotation > np.deg2rad(2.):
                    raise RuntimeError('脱着中にタグ位置が変わりました。')
                self.fork, self.last_seen = estimate, time.monotonic()
            target = step_towards(pose, goal(), step_m)
            self.set_geometry(pose, target, held, contact)
            self.move_step(target, guard)
        raise RuntimeError('脱着ステップ数の上限に達しました。')

    def cycle(self, operation, io):
        observation = self.wrist_pose()
        if np.linalg.norm(observation[:3, 3] - self.profile['observation_wrist_xyz']) > .06:
            raise RuntimeError('タグが見える記録済みの観測姿勢から開始してください。')
        observation[:3, 3] = self.profile['observation_wrist_xyz']
        if 'observation_wrist_rpy' in self.profile:
            observation[:3, :3] = Rotation.from_euler(
                'xyz', self.profile['observation_wrist_rpy']).as_matrix()
        held = operation == 'detach'
        zero = np.zeros(3)
        lift = np.array([0., 0., self.profile.get('preseat_m', .035)])
        entry = np.asarray(self.profile['entry_offset_xyz'])
        guard = io.force_guard() if io else None
        if held:
            self.phase('ABOVE_ENTRANCE', entry + lift, True, guard)
            self.phase('LOWER_AT_ENTRANCE', entry, True, guard, step_m=.005)
            self.phase('INSERT_INTO_FORK', zero, True, guard, contact='fork', step_m=.003, blind=True)
        else:
            self.phase('ABOVE_COUPLER', lift, False, guard)
            self.phase('COUPLING_INSERT', zero, False, guard, contact='pin', step_m=.003, blind=True)
        seated_error = pose_error(self.wrist_pose(), self.goal(zero))
        if seated_error[0] > .0015 or seated_error[1] > .01:
            raise RuntimeError('嵌合位置を確認できません。')
        self.on_phase('UNLOCK' if held else 'LOCK')
        if io:
            io.switch(operation, guard)
            guard = io.force_guard()
        if held:
            self.phase('LIFT_CLEAR', lift, False, guard, contact='pin', visual=False, step_m=.005)
        else:
            self.phase('WITHDRAW_FROM_FORK', entry, True, guard, contact='fork', visual=False, step_m=.005)
            self.phase('LIFT_CLEAR', entry + lift, True, guard, visual=False)
        safe = self.wrist_pose()
        safe[2, 3] = max(safe[2, 3], observation[2, 3])
        self.follow('LIFT_TO_OBSERVATION_HEIGHT', lambda: safe, not held, guard, visual=False)
        self.follow('RETURN_TO_OBSERVE', lambda: observation, not held, guard, visual=False)
        return self.steps


def run_exchange(motion, slot, station, operation, *, execute=False, on_phase=print):
    if operation not in ('attach', 'detach'):
        raise ValueError('Choose attach or detach')
    if execute:
        motion.check_output_ready()
    if operation == 'detach' and station.get('hardware_taught_detach'):
        from .rack_taught_exchange import run_taught_detach

        return run_taught_detach(motion, station, execute=execute, on_phase=on_phase)
    if operation == 'attach' and station.get('hardware_taught_attach'):
        from .rack_taught_exchange import run_taught_attach

        return run_taught_attach(motion, station, execute=execute, on_phase=on_phase)
    profile = calibration(station)
    with motion.busy, claim_controller(motion.interface.context.get_domain_id()):
        io = ExchangeIO(motion.interface, profile['latch'], motion.cancel_requested) if execute else None
        try:
            if io is not None:
                io.preflight(operation)
            on_phase(f'OBSERVE：実機の Tag {live_tag_id(station)} を確認')
            cycle = RackExchange(motion, slot, station, profile, execute, on_phase)
            try:
                steps = cycle.cycle(operation, io)
            finally:
                cycle.geometry.close()
        finally:
            if io is not None:
                io.close()
    return f'{operation}: {steps} checked steps' + (' completed' if execute else ' (plan only)')
