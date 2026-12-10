"""Show the real NEXTAGE and move its left arm to rack observation poses."""

from contextlib import ExitStack
from threading import Lock
import time
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
import viser
import yaml
from agentic_mp.robots.nextage.common import Banner
from agentic_mp.ui.viser_layout import configure_layout

from .rack_admittance_bringup import (
    ACTIVATE, FT_COMPENSATION, REFERENCE, RESET, STANDALONE, BringupProcesses,
    check_compensated_load,
)
from .rack_hardware_motion import JOG_PERIOD, LEFT_JOINTS, RIGHT_JOINTS, observation_pose, rack_motion
from .rack_exchange import run_exchange
from .rack_live_vision import live_tag_id
from .rack_workcell_sim import WorkcellViser


def show_hardware(robot_xml, rack_path, boxes, tag_poses, tag_labels,
                  fork_to_wrist, config, port, open_browser, *, admittance=False):
    view = WorkcellViser(robot_xml, rack_path, boxes, port, tag_poses, tag_labels)
    bringup = BringupProcesses()
    try:
        with rack_motion(robot_xml, rack_path, boxes, config,
                         enable_jog=True, admittance=admittance) as motion:
            run_hardware_view(view, motion, fork_to_wrist, config, open_browser, bringup)
    finally:
        try:
            bringup.close()
        finally:
            view.close()


def run_hardware_view(view, motion, fork_to_wrist, config, open_browser, bringup):
    lock = Lock()
    output_enabled = False
    executing = None
    dragging = None
    jog_target = None
    jogging = False
    gizmos = {}

    gui = view.server.gui
    gui.main_panel.dock_left()
    stop = gui.add_button('緊急停止', color='red', icon=viser.Icon.HAND_STOP, order=-3)
    home = gui.add_button('初期\n姿勢', color='blue', icon=viser.Icon.HOME, order=-2,
                          hint='工具ラックの待機姿勢 waypoint0-3 へ移動します。')
    servo = gui.add_button('サーボ\nオン', color='green', icon=viser.Icon.POWER, order=-1.5)
    status = gui.add_text('状態', initial_value='サーボオンを押すと実機を操作できます。',
                          multiline=True, disabled=True)
    banner = Banner(view.server)
    admittance_toggle = gui.add_checkbox('アドミッタンス', initial_value=motion.admittance,
                                        hint='ON でアドミッタンス参照入力に軌道を送ります。')

    settings = gui.add_panel()
    settings.dock_below(gui.main_panel)
    with settings.add_tab('設定・キャリブレーション', icon=viser.Icon.SETTINGS):
        feedback = gui.add_text('関節状態', initial_value='受信待ち', disabled=True)
        output = gui.add_text('実機出力', initial_value='OFF', disabled=True)
        visibility = gui.add_dropdown('手首ギズモ', ('両腕', '左腕', '右腕', '非表示'))
        gui.add_markdown('ドラッグ中だけ手首が追従します。')

    rack_panel = gui.add_panel()
    rack_panel.dock_right()
    with rack_panel.add_tab('工具ラック', icon=viser.Icon.TOOL):
        attach_button = gui.add_button('go-attach', color='blue', icon=viser.Icon.LINK,
                                       hint='Tag 0 の工具を装着します。')
        detach_button = gui.add_button('go-detach', color='orange', icon=viser.Icon.UNLINK,
                                       hint='Tag 0 の工具を取り外します。')
        operation = gui.add_dropdown(
            '動作', options=('固定位置', '観測・接近', 'go-attach', 'go-detach'))
        gui.add_markdown('青い点をクリックしてフォークを選びます。')
    with rack_panel.add_tab('アドミッタンス起動', icon=viser.Icon.SETTINGS):
        startup = (
            (gui.add_button('力覚補償を起動'), 'ft-compensation', FT_COMPENSATION),
            (gui.add_button('アドミッタンスを起動'), 'standalone', STANDALONE),
            (gui.add_button('両腕のコントローラを有効化'), 'activate', ACTIVATE),
            (gui.add_button('保護停止を解除'), 'reset-fault', RESET),
            (gui.add_button('着脱用の参照経路を起動'), 'reference', REFERENCE),
        )
        stop_reference = gui.add_button('着脱用の参照経路だけを停止', color='orange')
        stop_bringup = gui.add_button('起動したプロセスを停止', color='orange')
        reference_status = gui.add_text('参照アクション', initial_value='接続待ち', disabled=True)
        bringup_status = gui.add_text('実行状態', initial_value='待機中', disabled=True, multiline=True)
        bringup_log = gui.add_text('ログ', initial_value='', disabled=True, multiline=True)

    configure_layout(view.server, action_buttons=(stop, home, servo),
                     status_fields=(status,), compact_buttons=(attach_button, detach_button),
                     collapsed_panels=(settings,),
                     columns=[([gui.main_panel, settings], [19, 1]), ([rack_panel], [1])])

    @visibility.on_update
    def stop_hidden_gizmo(_):
        nonlocal dragging, jog_target
        with lock:
            if dragging is not None and visibility.value not in ('両腕', dragging[1]):
                dragging = jog_target = None
                motion.cancel()

    def disable_output():
        nonlocal output_enabled, dragging, jog_target
        output_enabled = False
        dragging = None
        jog_target = None
        motion.cancel()
        output.value = 'OFF'
        servo.disabled = executing is not None or jogging

    def add_startup_button(button, name, command):
        @button.on_click
        def start_process(_):
            with lock:
                if executing is not None or jogging or dragging is not None:
                    banner.warn('ロボットが停止してから起動操作をしてください。')
                    return
                try:
                    nodes = {node_name for node_name, _ in motion.interface.get_node_names_and_namespaces()}
                    if name == 'reference' and 'admittance_transport' in nodes:
                        raise RuntimeError('単独のアドミッタンスを停止してください。')
                    if name == 'reference' and 'nextage_topic_hardware' in nodes:
                        raise RuntimeError('着脱用の参照経路はすでに起動しています。'
                                           '再起動する場合は先に参照経路だけを停止してください。')
                    if name == 'standalone' and 'nextage_topic_hardware' in nodes:
                        raise RuntimeError('着脱用の参照経路を停止してください。')
                    if name == 'standalone' and 'admittance_transport' in nodes:
                        raise RuntimeError('単独のアドミッタンスはすでに起動しています。')
                    if name == 'ft-compensation' and {'larm_ft_compensation', 'rarm_ft_compensation'} & nodes:
                        raise RuntimeError('力覚補償はすでに起動しています。')
                    services = dict(motion.interface.get_service_names_and_types())
                    service = {'activate': '/admittance/controller_manager/switch_controller',
                               'reset-fault': '/admittance/reset_fault'}.get(name)
                    if service is not None and service not in services:
                        raise RuntimeError('単独アドミッタンスを起動してから実行してください。'
                                           '着脱用の参照経路は起動時に有効になります。')
                    if name in ('activate', 'reference'):
                        measured = motion.interface.read_joints()
                        time.sleep(.2)
                        if np.max(np.abs(np.subtract(measured, motion.interface.read_joints()))) > .005:
                            raise RuntimeError('両腕が静止してから有効化してください。')
                        check_compensated_load(motion.interface)
                    disable_output()
                    bringup_log.value = str(bringup.start(name, command))
                    banner.clear()
                except (OSError, RuntimeError) as exc:
                    banner.warn(str(exc))

    for button, name, command in startup:
        add_startup_button(button, name, command)

    @stop_reference.on_click
    def stop_reference_process(_):
        with lock:
            disable_output()
            bringup.stop('reference')

    @stop_bringup.on_click
    def stop_processes(_):
        with lock:
            disable_output()
            bringup.stop()

    @admittance_toggle.on_update
    def select_admittance(event):
        if event.client_id is None:
            return
        with lock:
            if executing is not None or jogging or dragging is not None:
                admittance_toggle.value = motion.admittance
                banner.warn('制御経路は停止中に切り替えてください。')
                return
            motion.set_admittance(admittance_toggle.value)
            if output_enabled:
                try:
                    motion.check_output_ready()
                except RuntimeError as exc:
                    disable_output()
                    banner.warn(str(exc))
                    return
            banner.clear()
            status.value = ('アドミッタンス参照入力を選択しました。' if motion.admittance else
                            '直接位置制御を選択しました。')

    @servo.on_click
    def enable_output(_):
        nonlocal output_enabled
        with lock:
            if executing is not None or output_enabled or jogging:
                return
            try:
                motion.check_output_ready()
            except RuntimeError as exc:
                banner.warn(f'実機出力を有効にできませんでした。{exc}')
                return
            output_enabled = True
            servo.disabled = True
            output.value = 'ON'
            banner.clear()
            status.value = 'ギズモまたは工具ラックを操作できます。'

    @stop.on_click
    def cancel(_):
        with lock:
            disable_output()
            bringup.stop()
            banner.warn('緊急停止しました。再開するにはサーボオンを押してください。')
            status.value = '緊急停止'

    @view.server.on_client_disconnect
    def on_disconnect(client):
        with lock:
            if (executing == client.client_id or
                    (dragging is not None and dragging[0] == client.client_id)):
                disable_output()
                status.value = '操作端末が切断されたため実機出力を停止しました。'

    def run_motion(client_id, text, action):
        nonlocal executing
        with lock:
            if executing is not None or dragging is not None or jogging:
                return
            if not output_enabled:
                status.value = 'サーボオンを押すと実機を操作できます。'
                return
            executing = client_id
            motion.cancel_requested.clear()
            banner.clear()
            status.value = text

        def show_phase(phase):
            with lock:
                if output_enabled:
                    status.value = phase

        try:
            show_phase(action(show_phase))
        except (RuntimeError, TimeoutError, ValueError) as exc:
            with lock:
                if output_enabled:
                    banner.warn(f'移動を完了できませんでした。{exc}')
        finally:
            with lock:
                executing = None
                servo.disabled = output_enabled

    def add_gizmo(label, names):
        gizmo = view.server.scene.add_transform_controls(
            f'/Wrist controls/{label}', scale=.10, depth_test=False, visible=False)
        gizmos[label] = (gizmo, view.joints[names[-1]].child_link)

        @gizmo.on_update
        async def move(event):
            nonlocal dragging, jog_target
            with lock:
                if event.phase == 'start':
                    if (output_enabled and executing is None and dragging is None and
                            not jogging and gizmo.visible and event.client_id is not None):
                        dragging = (event.client_id, label)
                        motion.cancel_requested.clear()
                    return
                if dragging != (event.client_id, label):
                    return
                if event.phase == 'end':
                    if event.client_id not in view.server.get_clients():
                        disable_output()
                        status.value = '操作端末が切断されたため実機出力を停止しました。'
                    else:
                        dragging = jog_target = None
                        motion.cancel()
                    return
                target = np.eye(4)
                target[:3, 3] = gizmo.position
                target[:3, :3] = Rotation.from_quat(gizmo.wxyz, scalar_first=True).as_matrix()
                if np.isfinite(target).all():
                    jog_target = (names, target)

    add_gizmo('左腕', LEFT_JOINTS)
    add_gizmo('右腕', RIGHT_JOINTS)

    def add_target(number, station):
        target = observation_pose(station, config, fork_to_wrist)
        fixed_position = target[:3, 3].copy()
        profile = station.get('hardware_fixed_approach')
        if profile is not None:
            fixed_position[2] = profile['stop_z']
        marker = view.server.scene.add_icosphere(
            f'/Rack target {number}', radius=.018,
            position=fixed_position, color=(58, 151, 245))

        @operation.on_update
        def show_target(_):
            marker.position = fixed_position if operation.value == '固定位置' else target[:3, 3]

        @marker.on_click
        def go(event):
            mode = operation.value

            def run(show_phase):
                if mode == '固定位置':
                    return motion.go_fixed(station, target, execute=True)
                if mode == '観測・接近':
                    return motion.approach_rack(station, fork_to_wrist, show_phase)
                return run_exchange(motion, number, station, mode.removeprefix('go-'),
                                    execute=True, on_phase=show_phase)

            run_motion(event.client_id, f'フォーク {number} の軌道を計画中。', run)

    for number, station in config['stations'].items():
        add_target(number, station)

    tag_zero = next(((number, station) for number, station in config['stations'].items()
                     if live_tag_id(station) == 0), None)
    for button, mode in ((attach_button, 'attach'), (detach_button, 'detach')):
        button.disabled = tag_zero is None
        if tag_zero is not None:
            def exchange(event, mode=mode):
                number, station = tag_zero
                run_motion(event.client_id, f'go-{mode} · Tag 0',
                           lambda progress: run_exchange(motion, number, station, mode,
                                                         execute=True, on_phase=progress))
            button.on_click(exchange)

    home.disabled = tag_zero is None or not tag_zero[1].get('hardware_taught_detach')
    if not home.disabled:
        @home.on_click
        def go_home(event):
            def move_home(_):
                profile = tag_zero[1]['hardware_taught_detach']
                point = yaml.safe_load(Path(profile['waypoints_file']).read_text())['waypoints']['waypoint0-3']
                target = np.eye(4)
                target[:3, 3] = point['position_m']
                target[:3, :3] = Rotation.from_quat(point['quaternion_xyzw']).as_matrix()
                seed = [point['fullbody_joint_positions_rad'][name] for name in LEFT_JOINTS]
                return motion.go(target, seed, execute=True)
            run_motion(event.client_id, '初期姿勢へ移動中。', move_home)

    view.viewer.show(open_browser=open_browser)
    last = None
    step = None
    next_graph_check = 0.
    with ExitStack() as jog_session:
        while motion.interface.context.ok():
            tick = time.monotonic()
            positions = motion.fresh_state()
            with lock:
                process_status = bringup.status()
                if process_status and bringup_status.value != process_status:
                    bringup_status.value = process_status
                if tick >= next_graph_check:
                    next_graph_check = tick + .25
                    reference_ready = motion.reference_action_is_ready()
                    connection = '接続済み' if reference_ready else '接続待ち'
                    if reference_status.value != connection:
                        reference_status.value = connection
                    if output_enabled and motion.admittance and not reference_ready:
                        disable_output()
                        status.value = '参照アクションの接続が切れたため実機出力を停止しました。'
                if positions is None and output_enabled:
                    disable_output()
                    status.value = '関節状態を受信できないため実機出力を停止しました。'
                request = jog_target
                if request is not None:
                    jogging = True
            try:
                if request is None and step is not None:
                    jog_session.close()
                    step = None
                    with lock:
                        jogging = False
                        servo.disabled = output_enabled
                        if output_enabled:
                            status.value = '手首の追従を停止しました。'
                elif request is not None:
                    names, target = request
                    if step is None:
                        step = jog_session.enter_context(motion.wrist_jog(names))
                    ok = step(target)
                    with lock:
                        if dragging is not None and output_enabled:
                            status.value = ('手首を追従中。' if ok else 'IK 解が得られず保持中。')
            except (RuntimeError, ValueError) as exc:
                try:
                    jog_session.close()
                except RuntimeError as hold_error:
                    exc = hold_error
                step = None
                with lock:
                    jogging = False
                    disable_output()
                    status.value = f'手首の追従を停止しました。{exc}'
            if (positions is None) != (last is None):
                feedback.value = ('関節状態の更新が停止しました。' if positions is None
                                    else 'ROS 2 /joint_states と同期中')
            if positions is not None and positions != last:
                view.set_joints(positions)
                view.viewer.redraw()
            with lock:
                for label, (gizmo, wrist) in gizmos.items():
                    gizmo.visible = positions is not None and visibility.value in ('両腕', label)
                    if gizmo.visible and dragging is None and executing is None:
                        pose = wrist.worldcoords().T()
                        gizmo.position = pose[:3, 3]
                        gizmo.wxyz = Rotation.from_matrix(pose[:3, :3]).as_quat(scalar_first=True)
            last = positions
            time.sleep(max(0., JOG_PERIOD - (time.monotonic() - tick)))
