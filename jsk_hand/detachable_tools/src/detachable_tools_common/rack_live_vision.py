"""Locate a rack fork from distinct, fresh left-wrist AprilTag transforms."""

import time

import numpy as np
from rclpy.duration import Duration
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from tf2_ros import Buffer, TransformException, TransformListener

from .fork_simulation import pose_error, transform
from .fork_vision import VisionGate


def live_tag_id(station):
    return station.get('live_tag_id', station['tag_id'])


def transform_matrix(message):
    p = message.transform.translation
    q = message.transform.rotation
    result = transform((p.x, p.y, p.z))
    result[:3, :3] = Rotation.from_quat((q.x, q.y, q.z, q.w)).as_matrix()
    return result


class TagNotFound(RuntimeError):
    """No stable, fresh observation at the current wrist angle."""


class RackLiveVision:
    def __init__(self, node, config):
        self.clock = node.get_clock()
        self.buffer = Buffer(cache_time=Duration(seconds=5.), node=node)
        self.listener = TransformListener(self.buffer, node)
        self.camera = config['live_camera_optical_frame']
        self.tag_to_fork = np.linalg.inv(transform(config['fork_to_tag_xyz'], config['fork_to_tag_rpy']))
        self.config = config

    def camera_pose_available(self):
        return self.buffer.can_transform('WAIST', self.camera, Time())

    def read_fork(self, station, stopped_at, read_state, cancelled, *, timeout=None):
        nominal = transform(station['fork_xyz'], self.config['fork_rpy'])
        tag_id = live_tag_id(station)
        frame = station.get('live_tag_frame', f'fork_tag_{tag_id}')
        camera = station.get('live_camera_optical_frame', self.camera)
        tag_to_fork = self.tag_to_fork
        if 'live_fork_to_tag_xyz' in station:
            tag_to_fork = np.linalg.inv(transform(station['live_fork_to_tag_xyz'],
                                                   station['live_fork_to_tag_rpy']))
        gate = None
        start = self.clock.now()
        deadline = time.monotonic() + (self.config.get('vision_timeout_seconds', 4.)
                                      if timeout is None else timeout)
        while time.monotonic() < deadline:
            if cancelled.is_set():
                raise RuntimeError('AprilTag の確認をキャンセルしました。')
            if np.max(np.abs(np.subtract(stopped_at, read_state()))) > .01:
                raise RuntimeError('AprilTag の確認中に実機の関節角が変わりました。')
            try:
                detection = self.buffer.lookup_transform(camera, frame, Time())
                stamp = Time.from_msg(detection.header.stamp, clock_type=start.clock_type)
                now = self.clock.now()
                if stamp <= start + Duration(seconds=.2) or not 0. <= (now - stamp).nanoseconds / 1e9 <= .5:
                    time.sleep(.03)
                    continue
                base_camera = self.buffer.lookup_transform('WAIST', camera, stamp)
            except TransformException:
                time.sleep(.03)
                continue
            pose = transform_matrix(base_camera) @ transform_matrix(detection) @ tag_to_fork
            distance, angle = pose_error(nominal, pose)
            if distance > .035 or angle > np.deg2rad(8.):
                raise RuntimeError(f'AprilTag {tag_id} の位置がラックモデルと合いません。'
                                   f'{distance*1000:.1f} mm / {np.rad2deg(angle):.1f}°')
            if gate is None:
                gate = VisionGate(start.nanoseconds, pose, self.config)
            confirmed = gate.add(stamp.nanoseconds, pose, now.nanoseconds)
            if confirmed is not None:
                poses = list(gate.samples.values())
                pose[:3, 3] = np.mean([p[:3, 3] for p in poses], axis=0)
                pose[:3, :3] = Rotation.from_matrix([p[:3, :3] for p in poses]).mean().as_matrix()
                return pose
            time.sleep(.03)
        raise TagNotFound(f'実機の AprilTag {tag_id} とカメラの TF を取得できません。')
