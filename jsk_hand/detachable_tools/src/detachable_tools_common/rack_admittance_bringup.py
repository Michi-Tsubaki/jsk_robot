"""Run the admittance bringup commands in independent background sessions."""

import os
from pathlib import Path
import signal
import subprocess
from tempfile import mkdtemp
import time

from geometry_msgs.msg import WrenchStamped
import numpy as np
from rclpy.qos import qos_profile_sensor_data


FT_COMPENSATION = ('ros2', 'launch', 'nextage_tutorials', 'ft_compensation.launch.xml')
STANDALONE = ('ros2', 'launch', 'nextage_tutorials', 'admittance_bringup.launch.xml')
ACTIVATE = ('ros2', 'control', 'switch_controllers', '-c', '/admittance/controller_manager',
            '--activate', 'larm_admittance_controller', 'rarm_admittance_controller', '--strict')
RESET = ('ros2', 'service', 'call', '/admittance/reset_fault', 'std_srvs/srv/Trigger', '{}')
REFERENCE = ('ros2', 'launch', 'agentic_mp', 'admittance.launch.xml', 'mock_hardware:=false',
             'left_ft_topic:=/left_ft/force_torque_compensated',
             'right_ft_topic:=/right_ft/force_torque_compensated')

def check_compensated_load(node):
    """Before enabling compliance, require fresh, unloaded wrist readings."""
    readings = {}
    sides = {'left': 'LARM', 'right': 'RARM'}

    def read(side, message):
        if message.header.frame_id == sides[side] + '_FTSENSOR_SENSOR_Link':
            f = message.wrench.force
            force = np.linalg.norm([f.x, f.y, f.z])
            if np.isfinite(force):
                readings[side] = (time.monotonic(), force)

    subscriptions = [node.create_subscription(
        WrenchStamped, f'/{side}_ft/force_torque_compensated',
        lambda message, side=side: read(side, message), qos_profile_sensor_data) for side in sides]
    try:
        deadline = time.monotonic() + 3.
        while len(readings) < len(sides) and time.monotonic() < deadline:
            time.sleep(.025)
        for side in sides:
            if side not in readings or time.monotonic() - readings[side][0] > .25:
                raise RuntimeError(f'{side} の最新の補償済み力覚がありません。')
            if readings[side][1] > 3.:
                raise RuntimeError(f'{side} の補償済み力覚が {readings[side][1]:.1f} N です。'
                                   '手先の荷重を抜いてから有効化してください。')
    finally:
        for subscription in subscriptions:
            node.destroy_subscription(subscription)


class BringupProcesses:
    def __init__(self):
        self.processes = {}
        self.log_dir = None

    def start(self, name, command):
        previous = self.processes.get(name)
        if previous is not None and previous.poll() is None:
            raise RuntimeError('このコマンドはすでに実行中です。')
        if self.log_dir is None:
            root = Path.home() / '.ros' / 'log'
            root.mkdir(parents=True, exist_ok=True)
            self.log_dir = Path(mkdtemp(prefix='rack-admittance-', dir=root))
        logfile = self.log_dir / f'{name}.log'
        if name in ('activate', 'reset-fault'):
            command = ('timeout', '--signal=INT', '12s', *command)
        with logfile.open('a', encoding='utf-8') as stream:
            stream.write(f'\n$ {" ".join(command)}\n')
            stream.flush()
            self.processes[name] = subprocess.Popen(
                command, stdin=subprocess.DEVNULL, stdout=stream, stderr=subprocess.STDOUT,
                start_new_session=True)
        return logfile

    def status(self):
        return '  '.join(f'{name}: {"実行中" if (status := process.poll()) is None else f"終了 ({status})"}'
                         for name, process in self.processes.items())

    def stop(self, name=None):
        processes = self.processes.values() if name is None else (
            process for key, process in self.processes.items() if key == name)
        for process in reversed(tuple(processes)):
            if process.poll() is None:
                try:
                    os.killpg(process.pid, signal.SIGINT)
                except ProcessLookupError:
                    continue

    def close(self):
        self.stop()
        for process in self.processes.values():
            try:
                process.wait(timeout=3.)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(process.pid, signal.SIGTERM)
                except ProcessLookupError:
                    continue
                process.wait(timeout=3.)
