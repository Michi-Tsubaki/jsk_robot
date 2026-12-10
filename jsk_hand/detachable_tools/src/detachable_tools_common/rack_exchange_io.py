"""Feedback and actuation for a calibrated left-hand rack exchange."""

import time

import numpy as np
from geometry_msgs.msg import WrenchStamped
from rcl_interfaces.srv import GetParameters
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


DETACH_JOINT = 'lhand_detach_joint_0'


class ExchangeIO:
    def __init__(self, node, config, cancelled):
        self.node, self.config, self.cancelled = node, config, cancelled
        self.force = None
        self.angle = None
        controller = config.get('effort_controller', '/lhand/joint_group_effort_controller')
        self.effort = node.create_publisher(Float64MultiArray, controller + '/commands', 1)
        self.params = node.create_client(GetParameters, controller + '/get_parameters')
        self.subscriptions = [
            node.create_subscription(WrenchStamped, config.get('force_topic', '/left_ft/force_torque'),
                                     self.on_force, qos_profile_sensor_data),
            node.create_subscription(JointState, config.get('joint_states_topic', '/lhand/joint_states'),
                                     self.on_joint, qos_profile_sensor_data),
        ]

    def close(self):
        for sub in self.subscriptions:
            self.node.destroy_subscription(sub)
        self.node.destroy_client(self.params)
        self.node.destroy_publisher(self.effort)

    def on_force(self, message):
        value = message.wrench.force
        vector = np.array([value.x, value.y, value.z])
        if np.isfinite(vector).all():
            self.force = (time.monotonic(), vector)

    def on_joint(self, message):
        if DETACH_JOINT in message.name and len(message.name) == len(message.position):
            position = message.position[message.name.index(DETACH_JOINT)]
            if np.isfinite(position):
                self.angle = (time.monotonic(), position)

    def fresh(self, sample, label):
        if sample is None or time.monotonic() - sample[0] > .5:
            raise RuntimeError(f'{label} の最新のフィードバックがありません。')
        return sample[1]

    def preflight(self, operation):
        if not self.params.wait_for_service(timeout_sec=2.) or not self.effort.get_subscription_count():
            raise RuntimeError('左手デタッチャの effort controller が見つかりません。')
        future = self.params.call_async(GetParameters.Request(names=['joints']))
        deadline = time.monotonic() + 2.
        while not future.done() and time.monotonic() < deadline:
            time.sleep(.02)
        response = future.result() if future.done() else None
        if (response is None or len(response.values) != 1
                or list(response.values[0].string_array_value) != [DETACH_JOINT]):
            raise RuntimeError('左手デタッチャ単独の effort controller が必要です。')
        initial = 'open' if operation == 'attach' else 'locked'
        angle = self.fresh(self.angle, 'デタッチャ')
        if not self.in_window(angle, initial):
            raise RuntimeError(f'デタッチャが開始時の {initial} 範囲にありません。')
        self.force_guard()

    def in_window(self, angle, state):
        low, high = self.config[f'{state}_angle_rad']
        return low <= angle <= high

    def force_guard(self):
        baseline = self.fresh(self.force, '左手力センサ')

        def check():
            current = self.fresh(self.force, '左手力センサ')
            if np.linalg.norm(current - baseline) > self.config['max_force_change_n']:
                raise RuntimeError('左手の力変化が設定した上限を超えました。')
        return check

    def switch(self, operation, guard):
        state = 'locked' if operation == 'attach' else 'open'
        effort = self.config[f'{operation}_effort_nm']
        deadline = time.monotonic() + self.config['timeout_s']
        stable = 0
        previous = None
        try:
            while time.monotonic() < deadline:
                if self.cancelled.is_set():
                    raise RuntimeError('デタッチャをキャンセルしました。')
                guard()
                sample = self.angle
                angle = self.fresh(sample, 'デタッチャ')
                if sample[0] != previous:
                    stable = stable + 1 if self.in_window(angle, state) else 0
                    previous = sample[0]
                if stable >= 3:
                    return
                command = 0. if self.in_window(angle, state) else effort
                self.effort.publish(Float64MultiArray(data=[command]))
                time.sleep(.04)
            raise RuntimeError(f'デタッチャの {state} をエンコーダで確認できません。')
        finally:
            self.effort.publish(Float64MultiArray(data=[0.]))
