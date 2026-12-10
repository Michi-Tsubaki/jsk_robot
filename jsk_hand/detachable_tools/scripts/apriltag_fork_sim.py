#!/usr/bin/env python3
"""Run an isolated ROS 2 / RViz AprilTag camera + Nextage fork simulation.

No controller, action client, or hardware command topic is created. See --help.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sysconfig
import tempfile
import time
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from scipy.spatial.transform import Rotation
from detachable_tools_common.fork_simulation import (
    RightArm, TagCamera, fixed_transform, make_plan, observation_wrist_pose, pose_error,
    replace_male_coupler, transform, split_jsk_model)


def admittance_flag(value):
    flag = value.casefold()
    if flag in ('true', 'false'):
        return flag == 'true'
    raise argparse.ArgumentTypeError('Use true or false for --admittance')


def main(*, viser_demo=False):
    parser = argparse.ArgumentParser(description=(
        "Play NEXTAGE tool exchange in Scikit-Robot's ViserViewer." if viser_demo else __doc__))
    parser.add_argument('--config', type=Path)
    parser.add_argument('--station', type=int, help='Select the fork station in a rack configuration')
    parser.add_argument('--once', action='store_true', help='Exit after one detach/attach cycle')
    if viser_demo:
        parser.add_argument('--hardware', action='store_true',
                            help='Show live joint states and enable full-body observation moves')
        parser.add_argument('--hardware-station', type=int, metavar='N',
                            help='Plan a hardware observation move from the measured joint state')
        parser.add_argument('--execute', action='store_true',
                            help='Send the --hardware-station trajectory after checking the physical workcell')
        parser.add_argument('--admittance', nargs='?', const=True, default=False, type=admittance_flag,
                            help='Send hardware commands to the chained admittance reference controller')
        parser.add_argument('--observe-only', action='store_true',
                            help='For a hardware station command, stop before the live tag phase')
        exchange = parser.add_mutually_exclusive_group()
        exchange.add_argument('--fixed-position', action='store_true',
                              help='Use the recorded station position without AprilTag recognition')
        exchange.add_argument('--go-attach', dest='exchange', action='store_const', const='attach',
                              help='Plan a calibrated visual attach cycle from the observation pose')
        exchange.add_argument('--go-detach', dest='exchange', action='store_const', const='detach',
                              help='Plan the taught or visually calibrated detach cycle')
    else:
        parser.add_argument('--no-rviz', action='store_true')
        parser.add_argument('--loop', action='store_true', help='Repeat the simulation, including AprilTag acquisition')
        parser.add_argument('--viser', action='store_true', help='Show the same simulation in Scikit-Robot Viser')
    parser.add_argument('--viser-port', type=int, default=8771)
    parser.add_argument('--open-browser', action='store_true', help='Open the Scikit-Robot viewer in a browser')
    parser.add_argument('--eus-replay', type=Path, help='Export the scene and the first validated cycle for EusLisp')
    parser.add_argument('--domain-id', type=int,
                        help='ROS domain (simulation defaults to 87, hardware uses ROS_DOMAIN_ID)')
    parser.add_argument('--extra-prefix', type=Path, help='Optional extracted ROS dependency prefix')
    parser.add_argument('--output', type=Path, default=Path(
        '/tmp/nextage_detachable_tool_demo' if viser_demo else '/tmp/apriltag_fork_sim'))
    args = parser.parse_args()
    hardware = viser_demo and (args.hardware or args.hardware_station is not None)
    if viser_demo and args.admittance and not hardware:
        parser.error('--admittance requires --hardware or --hardware-station')
    if viser_demo and args.execute and (args.hardware or args.hardware_station is None):
        parser.error('--execute requires --hardware-station without --hardware')
    if viser_demo and args.observe_only and args.hardware_station is None:
        parser.error('--observe-only requires --hardware-station')
    if viser_demo and args.exchange and (args.hardware_station is None or args.observe_only):
        parser.error('--go-attach and --go-detach require --hardware-station without --observe-only')
    if viser_demo and args.fixed_position and (args.hardware_station is None or args.observe_only):
        parser.error('--fixed-position requires --hardware-station without --observe-only')
    if viser_demo and args.hardware and args.hardware_station is not None:
        parser.error('Choose either --hardware or --hardware-station')
    if hardware and (args.once or args.eus_replay):
        parser.error('--once and --eus-replay require the simulation')
    args.output = args.output.resolve()
    if viser_demo:
        args.viser = True
        args.no_rviz = True
        args.loop = not args.once
    elif args.once and args.loop:
        parser.error('--once and --loop are mutually exclusive')
    if hardware:
        if args.domain_id is not None:
            os.environ['ROS_DOMAIN_ID'] = str(args.domain_id)
    else:
        os.environ['ROS_DOMAIN_ID'] = str(87 if args.domain_id is None else args.domain_id)
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    if args.extra_prefix:
        prefix = str(args.extra_prefix.resolve())
        for key, suffix in [('AMENT_PREFIX_PATH', ''), ('LD_LIBRARY_PATH', '/lib')]:
            os.environ[key] = prefix + suffix + ':' + os.environ.get(key, '')
        multiarch = sysconfig.get_config_var('MULTIARCH')
        os.environ['LD_LIBRARY_PATH'] = prefix + '/lib/' + multiarch + ':' + os.environ['LD_LIBRARY_PATH']
    # ROS is imported only after selecting the discovery settings.
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image, CameraInfo, JointState
    from geometry_msgs.msg import TransformStamped, Point
    from visualization_msgs.msg import Marker, MarkerArray
    from tf2_msgs.msg import TFMessage
    from tf2_ros import TransformBroadcaster
    from ament_index_python.packages import get_package_share_directory, get_package_prefix
    import cv2
    cv2.setNumThreads(1)

    source_share = Path(__file__).resolve().parent.parent
    share = source_share if (source_share / 'config/fork_simulation.yaml').exists() else Path(
        get_package_share_directory('detachable_tools'))
    default_config = 'left_rack_fork_simulation.yaml' if viser_demo else 'fork_simulation.yaml'
    config_path = (args.config or share / 'config' / default_config).resolve()
    rack_config = yaml.safe_load(config_path.read_text())
    rack_offset = np.asarray(rack_config.get('rack_model_offset_xyz', (0., 0., 0.)), dtype=float)
    if rack_offset.shape != (3,) or not np.isfinite(rack_offset).all():
        parser.error('rack_model_offset_xyz must contain three finite WAIST offsets in metres')
    for slot in rack_config.get('stations', {}).values():
        slot['fork_xyz'] = (np.asarray(slot['fork_xyz']) + rack_offset).tolist()
    if hardware:
        for slot in rack_config.get('stations', {}).values():
            profile = slot.get('hardware_taught_detach')
            if profile is not None:
                profile['waypoints_file'] = str(config_path.parent / profile['waypoints_file'])
    config = dict(rack_config)
    station = (args.hardware_station if hardware and args.hardware_station is not None else
               args.station if args.station is not None else config.get('default_station'))
    if station is not None:
        if station not in config.get('stations', {}):
            parser.error(f'No fork station {station} in this configuration')
        config.update(config['stations'][station])
    description = Path(get_package_share_directory('nextage_tutorials')) / 'urdf/JSKNextageOpenGripper.urdf'
    side = config.get('arm', 'right')
    if hardware and (side != 'left' or not config.get('start_parked')
                     or not config.get('rack_workcell') or not config.get('stations')):
        parser.error('--hardware requires the NEXTAGE left-arm rack configuration')
    tool_frame = {'left': 'lhand_base_link', 'right': 'rhand_base_link'}[side]
    urdf, tool_urdf, wrist_to_tool, wrist_to_camera = split_jsk_model(
        description.read_text(), share, side)
    if 'camera_in_force_sensor_xyz' in config:
        robot = ET.fromstring(urdf)
        prefix = 'LARM' if side == 'left' else 'RARM'
        sensor_link = f'{prefix}_FTSENSOR_Link'
        wrist_to_sensor = fixed_transform(robot, f'{prefix}_JOINT5_Link', sensor_link)
        sensor_to_camera = np.linalg.solve(wrist_to_sensor, wrist_to_camera)
        sensor_to_camera[:3, 3] = config['camera_in_force_sensor_xyz']
        camera_joint = robot.find(f"joint[@name='{prefix}_CAMERA_Joint']")
        camera_joint.find('parent').set('link', sensor_link)
        origin = camera_joint.find('origin')
        origin.set('xyz', ' '.join(map(str, sensor_to_camera[:3, 3])))
        origin.set('rpy', ' '.join(map(str, Rotation.from_matrix(
            sensor_to_camera[:3, :3]).as_euler('xyz'))))
        wrist_to_camera = wrist_to_sensor @ sensor_to_camera
        urdf = ET.tostring(robot, encoding='unicode')
    wrist_to_camera = wrist_to_camera @ transform([0, 0, 0], config.get('camera_optical_rpy', [0, 0, 0]))
    fork_truth = transform(config['fork_xyz'], config['fork_rpy'])
    fork_to_tool = transform(config['fork_to_tool_xyz'], config['fork_to_tool_rpy'])
    male_mesh = share / config['male_coupler_mesh'] if config.get('male_coupler_mesh') else None
    if male_mesh is not None:
        tool_urdf = replace_male_coupler(tool_urdf, tool_frame, male_mesh)
    fork_to_wrist = fork_to_tool @ np.linalg.inv(wrist_to_tool)
    parked = []
    tool_labels = {}
    if config.get('start_parked'):
        from detachable_tools_common.rack_tools import (
            TOOL_LABELS, mount_native_female_ring, seat_parked_tools, tool_descriptions)

        robot = ET.fromstring(urdf)
        wrist_link = 'LARM_JOINT5_Link'
        female_link = 'LARM_NEJINEJI_Link'
        ring_face = fixed_transform(robot, wrist_link, female_link) @ transform(config['female_ring_face_xyz'])
        fork_to_wrist[:3, 3] += np.array([0., 0., config['female_ring_seated_z']]) - (
            fork_to_wrist @ ring_face)[:3, 3]
        wrist_to_tool = np.linalg.inv(fork_to_wrist) @ fork_to_tool
        mount_native_female_ring(robot, description.parent.parent / 'meshes/LARM_NEJINEJI.stl',
                                 args.output / 'wrist_meshes')
        tools = tool_descriptions(tool_urdf, share, fork_to_tool, male_mesh)
        tool_urdf = tools[config['tool']]
        tool_labels = {slot['tag_id']: TOOL_LABELS[slot['tool']] for slot in config['stations'].values()}
        parked = [(slot_id, tools[slot['tool']],
                   transform(slot['fork_xyz'], config['fork_rpy']) @ fork_to_tool)
                  for slot_id, slot in config['stations'].items() if hardware or slot_id != station]
        seat_parked_tools(robot, parked)
        urdf = ET.tostring(robot, encoding='unicode')
    from detachable_tools_common.rack_workcell_sim import (
        RackTagStudy, placed_rack_assets, rack_tags, tag_boxes, workcell_boxes)

    if hardware:
        from detachable_tools_common.rack_hardware_motion import observation_pose, rack_motion
        from detachable_tools_common.rack_hardware_viser import show_hardware
        from detachable_tools_common.rack_exchange import run_exchange
        from detachable_tools_common.rack_live_vision import live_tag_id

        nominal_tags = rack_tags(config)
        slots = config['stations'].values()
        tags = {live_tag_id(slot): nominal_tags[slot['tag_id']] for slot in slots}
        if len(tags) != len(config['stations']):
            parser.error('Each hardware rack slot needs a different AprilTag ID')
        boxes = [(name, transform(center), dims, color) for name, center, dims, color in workcell_boxes()]
        boxes.extend(box for tag_id, pose in tags.items() for box in
                     tag_boxes(tag_id, pose, config['tag_size'], config.get('tag_thickness', .002)))
        labels = {}
        for slot in slots:
            model_label = tool_labels[slot['tag_id']]
            hardware_tool = slot.get('hardware_tool', slot['tool'])
            tool_label = (model_label if hardware_tool == slot['tool'] else
                          f'{TOOL_LABELS[hardware_tool]}（実機） / {model_label}（モデル）')
            tag_id = live_tag_id(slot)
            labels[tag_id] = f'Tag {tag_id} · {tool_label}'
        rack_path = placed_rack_assets(share / 'meshes/nextage_rack_workcell', args.output, rack_offset)
        try:
            if args.hardware:
                show_hardware(urdf, rack_path, boxes, tags, labels, fork_to_wrist, rack_config,
                              args.viser_port, args.open_browser, admittance=args.admittance)
            else:
                with rack_motion(urdf, rack_path, boxes, rack_config, admittance=args.admittance) as motion:
                    if args.exchange:
                        print(run_exchange(motion, station, config, args.exchange, execute=args.execute))
                    elif args.fixed_position:
                        target = observation_pose(config, config, fork_to_wrist)
                        print(motion.go_fixed(config, target, execute=args.execute))
                    elif args.execute and not args.observe_only:
                        print(motion.approach_rack(config, fork_to_wrist, print))
                    else:
                        target = observation_pose(config, config, fork_to_wrist)
                        print(motion.go(target, config['initial_seed'], execute=args.execute))
        except KeyboardInterrupt:
            pass
        except (RuntimeError, TimeoutError, ValueError) as exc:
            raise SystemExit(str(exc)) from exc
        return

    arm = RightArm(urdf, side)
    seated_tool = fork_truth @ fork_to_tool
    config['fork_to_wrist_xyz'] = fork_to_wrist[:3, 3].tolist()
    config['fork_to_wrist_rpy'] = Rotation.from_matrix(fork_to_wrist[:3, :3]).as_euler('xyz').tolist()
    initial = observation_wrist_pose(fork_truth @ fork_to_wrist, fork_truth, config)
    q0 = arm.ik(initial, config.get('initial_seed', [-.28, -.20, -1.86, .27, .40, 1.19]))
    camera = TagCamera(config)
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / 'report.json').write_text(json.dumps({'completed': False}) + '\n')
    room = []
    study = rack_path = None
    rack_meshes = []
    observation_detections = {}
    observation_scan = np.empty(0)
    fork_to_tag = transform(config['fork_to_tag_xyz'], config['fork_to_tag_rpy'])
    tag_truth = fork_truth @ fork_to_tag
    tag_poses = rack_tags(config) if station is not None else {config['tag_id']: tag_truth}
    tag_frames = {tag_id: f'fork_tag_{tag_id}' if station is not None else 'fork_tag'
                  for tag_id in tag_poses}
    target_frame = tag_frames[config['tag_id']]
    if config.get('rack_workcell'):
        room = [(name, transform(center), dims, color) for name, center, dims, color in workcell_boxes()]
        rack_path = placed_rack_assets(share / 'meshes/nextage_rack_workcell', args.output, rack_offset)
        rack_meshes = [(rack_path / 'rack_frame.stl', (.64, .69, .73, 1)),
                       (rack_path / 'rack_forks.stl', (.96, .95, .89, 1))]
        study = RackTagStudy(camera, [path for path, _ in rack_meshes], tool_urdf, parked)
        wrist = arm.fk(q0)
        tool_pose = seated_tool if config.get('start_parked') else wrist @ wrist_to_tool
        observation_image = study.scene_image(wrist @ wrist_to_camera, tag_poses, tool_pose)
        observation_detections = study.detections(observation_image)
        if config['tag_id'] not in observation_detections:
            for degrees in config.get('tag_search_wrist_offsets_deg', ()):
                scan = q0.copy()
                delta = np.deg2rad(degrees)
                scan[-1] += delta
                if not arm.lower[-1] <= scan[-1] <= arm.upper[-1]:
                    continue
                image = study.scene_image(arm.fk(scan) @ wrist_to_camera, tag_poses, tool_pose)
                detections = study.detections(image)
                if config['tag_id'] in detections:
                    steps = int(np.ceil(abs(delta) * config['rate'] / min(.15, arm.velocity[-1])))
                    observation_scan = np.linspace(0., delta, steps + 1)[1:]
                    observation_image, observation_detections = image, detections
                    break
        cv2.imwrite(str(args.output / 'observation.png'), observation_image)
        if config['tag_id'] not in observation_detections:
            raise RuntimeError(f'Tag {config["tag_id"]} is unreadable from the observation wrist scan')
    else:
        x, y, z = config['fork_to_tag_xyz']
        legacy_boxes = [
            ('tine left', (-.035, -.045, 0), (.025, .15, .012)),
            ('tine right', (.035, -.045, 0), (.025, .15, .012)),
            ('fork rear', (0, .04, 0), (.095, .025, .012)),
            ('post', (0, .04, -.12), (.035, .035, .24)),
            ('tag bar', (x/2, y+.012, z), (abs(x)+.10, .02, .10)),
            ('tag bar support', (0, (y+.04)/2, z), (.025, abs(y-.04)+.025, .025)),
        ]
        room = [(name, fork_truth @ transform(center), dims, (.45, .5, .55))
                for name, center, dims in legacy_boxes]
    scene_tags = [box for tag_id, pose in tag_poses.items()
                  for box in tag_boxes(tag_id, pose, camera.size, config.get('tag_thickness', .002))]
    station_label = f'Fork {station} / Tag {config["tag_id"]}' if station is not None else 'JSK_NEJINEJI'
    station_label += f' / {tool_labels[config["tag_id"]]}' if tool_labels else ''
    tag_labels = {tag_id: f'Tag {tag_id}' + (f' · {tool_labels[tag_id]}' if tool_labels else '')
                  for tag_id in tag_poses}
    passive = 'RARM' if side == 'left' else 'LARM'
    passive_positions = {f'{passive}_JOINT{i}': value for i, value in ((1, -.3), (2, -1.4), (4, .3))}
    preview = None
    children = []
    logs = []

    def spawn(package, executable, extra):
        binary = Path(get_package_prefix(package)) / 'lib' / package / executable
        log = (args.output / (str(len(children)) + '_' + executable + '.log')).open('w')
        logs.append(log)
        children.append(subprocess.Popen([str(binary), *extra], stdout=log, stderr=log))

    class Simulation(Node):
        def __init__(self):
            super().__init__('apriltag_fork_sim')
            self.q = q0.copy()
            self.scan_index = 0
            self.scan_start = self.q[-1]
            self.broadcaster = TransformBroadcaster(self)
            self.create_subscription(TFMessage, '/tf', self.on_transforms, 20)
            self.joints = self.create_publisher(JointState, 'joint_states', 10)
            self.images = self.create_publisher(Image, 'wrist_camera/image_rect', 10)
            self.info = self.create_publisher(CameraInfo, 'wrist_camera/camera_info', 10)
            self.markers = self.create_publisher(MarkerArray, 'fork_sim/markers', 10)
            self.history = {}
            self.observations = []
            self.observation_saved = False
            self.last_detection = None
            self.pending_detection = None
            self.detect_status = 'no detector transform received'
            self.plan = None
            self.trail = []
            self.index = 0
            self.phase = 'WAIT_FOR_IMAGE_DETECTION'
            self.attached = not config.get('start_parked', False)
            self.fork_estimate = None
            self.parked_tool = None if self.attached else seated_tool.copy()
            self.eus_exported = False
            self.report = {}
            self.done = False
            self.completed_at = None
            self.started = time.monotonic()
            self.previous_phase = None
            self.timer = self.create_timer(1/config['rate'], self.tick)

        def tf(self, parent, child, matrix, stamp):
            msg = TransformStamped()
            msg.header.frame_id, msg.child_frame_id = parent, child
            msg.header.stamp = stamp
            msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = map(float, matrix[:3, 3])
            quat = Rotation.from_matrix(matrix[:3, :3]).as_quat()
            msg.transform.rotation.x, msg.transform.rotation.y, msg.transform.rotation.z, msg.transform.rotation.w = map(float, quat)
            return msg

        def on_transforms(self, msg):
            for tf in msg.transforms:
                if tf.header.frame_id == 'wrist_camera_optical' and tf.child_frame_id == target_frame:
                    self.pending_detection = tf

        def detect(self):
            detected, self.pending_detection = self.pending_detection, None
            if detected is None:
                return
            stamp = detected.header.stamp
            key = stamp.sec*10**9 + stamp.nanosec
            if key == self.last_detection:
                return
            if key not in self.history:
                self.detect_status = f'detector timestamp {key} is outside the camera history'
                return
            self.last_detection = key
            tr, rot = detected.transform.translation, detected.transform.rotation
            camera_tag = transform([tr.x, tr.y, tr.z])
            camera_tag[:3, :3] = Rotation.from_quat([rot.x, rot.y, rot.z, rot.w]).as_matrix()
            # Use camera pose at the image timestamp, never the latest wrist pose.
            cam, phase = self.history[key]
            if self.plan is not None:
                counts = self.report['live_detections_by_phase']
                counts[phase] = counts.get(phase, 0) + 1
                return
            if phase == 'SCAN_WRIST':
                return
            estimate = cam @ camera_tag @ np.linalg.inv(fork_to_tag)
            self.observations.append(estimate)
            if len(self.observations) < 10:
                return
            estimate[:3, 3] = np.mean([p[:3, 3] for p in self.observations], axis=0)
            estimate[:3, :3] = Rotation.from_matrix([p[:3, :3] for p in self.observations]).mean().as_matrix()
            pe, re = pose_error(estimate, fork_truth)
            # Ground truth is used only as a simulation assertion, not as a motion target.
            if pe > .01 or re > np.deg2rad(5):
                raise RuntimeError(f'Perception assertion failed: {pe:.4f} m / {np.rad2deg(re):.2f} deg')
            self.fork_estimate = estimate
            # The fixed rack has a taught docking datum. AprilTag verifies the requested
            # station before the close-fit groove is moved along this calibrated path.
            calibrated = config.get('calibrated_fork_seating', False)
            confirmation_distance = config.get('simulation_tag_confirmation_position_m', .001)
            if calibrated and (pe > confirmation_distance or re > np.deg2rad(1)):
                raise RuntimeError(f'AprilTag pose disagrees with the taught rack position '
                                   f'({pe*1000:.2f} mm / {np.rad2deg(re):.2f}°)')
            self.plan, self.report = make_plan(arm, self.q, fork_truth if calibrated else estimate, config)
            if args.eus_replay and not self.eus_exported:
                from detachable_tools_common.eus_rack_replay import export_replay

                export_replay(args.eus_replay, urdf, tool_urdf, rack_path, room + scene_tags,
                              self.plan, arm, wrist_to_tool, self.parked_tool,
                              passive_positions, config['rate'])
                self.eus_exported = True
            self.trail = [Point(x=float(x), y=float(y), z=float(z))
                          for x, y, z in (arm.fk(q)[:3, 3] for q, _, _ in self.plan)]
            self.report.update(perception_position_error_m=float(pe),
                               perception_rotation_error_deg=float(np.rad2deg(re)),
                               detector_samples=len(self.observations),
                               robot_model=str(description),
                               male_coupler_mesh=config.get('male_coupler_mesh'),
                               calibrated_fork_seating=calibrated,
                               wrist_to_tool=wrist_to_tool.tolist(),
                               wrist_to_camera=wrist_to_camera.tolist(),
                               station=station,
                               tool=config.get('tool'),
                               tag_id=config['tag_id'],
                               tag_pose_waist=tag_truth.tolist(),
                               rack_tags_waist={tag_id: pose[:3, 3].tolist() for tag_id, pose in tag_poses.items()},
                               observation_image_detections=observation_detections,
                               live_detections_by_phase={},
                               fork_estimate=estimate.tolist(),
                               camera_model=('ideal pinhole with rack/gripper sight-line checks' if study else 'ideal pinhole'),
                               collision_checked=False, physics_simulated=False)
            self.get_logger().info(f'{station_label}: error {pe*1000:.2f} mm / {np.rad2deg(re):.2f} deg; validated {len(self.plan)} IK samples')

        def draw(self, stamp):
            markers = []
            def add(kind, matrix, scale, color, text=''):
                m = Marker()
                m.header.frame_id, m.header.stamp = 'WAIST', stamp
                m.ns, m.id, m.type, m.action = 'fork_sim', len(markers), kind, Marker.ADD
                m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, matrix[:3, 3])
                quat = Rotation.from_matrix(matrix[:3, :3]).as_quat()
                m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = map(float, quat)
                m.scale.x, m.scale.y, m.scale.z = map(float, scale)
                m.color.r, m.color.g, m.color.b, m.color.a = map(float, color)
                m.text = text
                markers.append(m)
                return m
            for mesh, color in rack_meshes:
                marker = add(Marker.MESH_RESOURCE, np.eye(4), [.001]*3, color)
                marker.mesh_resource = mesh.as_uri()
            for _, matrix, dims, color in room + scene_tags:
                add(Marker.CUBE, matrix, dims, (*color, 1))
            if station is not None:
                for tag_id, pose in tag_poses.items():
                    add(Marker.TEXT_VIEW_FACING, transform(pose[:3, 3] + [0, .015, .07]),
                        [0, 0, .021], [1, 1, 1, 1], tag_labels[tag_id])
            add(Marker.TEXT_VIEW_FACING, transform([.35, config['fork_xyz'][1], .52]), [0,0,.027], [1,1,1,1],
                station_label + '\n' + self.phase + ('\nLOCKED' if self.attached else '\nRELEASED'))
            if self.trail:
                line = add(Marker.LINE_STRIP, np.eye(4), [.003,0,0], [.2,1,.3,1])
                line.points = self.trail
            self.markers.publish(MarkerArray(markers=markers))

        def tick(self):
            if any(p.poll() is not None for p in children):
                raise RuntimeError(f'A ROS child process exited; inspect {args.output}/*.log')
            self.detect()
            if self.plan is None:
                if self.scan_index < len(observation_scan):
                    self.q[-1] = self.scan_start + observation_scan[self.scan_index]
                    self.scan_index += 1
                    self.phase = 'SCAN_WRIST'
                else:
                    self.phase = 'WAIT_FOR_IMAGE_DETECTION'
                if time.monotonic() - self.started > 30:
                    message = f'No usable AprilTag detection within 30 seconds ({self.detect_status})'
                    if not args.loop:
                        raise RuntimeError(message)
                    self.get_logger().warning(message + '; waiting for the next detection')
                    self.started = time.monotonic()
            elif self.index < len(self.plan):
                self.q, self.phase, attached = self.plan[self.index]
                if self.attached and not attached:
                    self.parked_tool = arm.fk(self.q) @ wrist_to_tool
                self.attached = attached
                self.index += 1
            elif not self.done:
                self.report['completed'] = True
                (args.output / 'report.json').write_text(json.dumps(self.report, indent=2) + '\n')
                self.done = True
                self.completed_at = time.monotonic()
                self.phase = 'COMPLETE'
                self.get_logger().info(f'Cycle complete; report: {args.output / "report.json"}')
            elif args.loop and time.monotonic() - self.completed_at >= 4:
                # Stay at the final observation pose and estimate the rack again from new images.
                self.done = False
                self.plan = None
                self.index = 0
                self.history.clear()
                self.observations.clear()
                self.scan_index = 0
                self.scan_start = self.q[-1]
                self.observation_saved = False
                self.started = time.monotonic()
                self.phase = 'WAIT_FOR_IMAGE_DETECTION'
            if self.phase != self.previous_phase:
                self.get_logger().info(self.phase)
                self.previous_phase = self.phase
            stamp = self.get_clock().now().to_msg()
            wrist = arm.fk(self.q)
            cam = wrist @ wrist_to_camera
            key = stamp.sec*10**9 + stamp.nanosec
            self.history[key] = cam, self.phase
            while len(self.history) > 100:
                del self.history[next(iter(self.history))]
            tool_pose = wrist @ wrist_to_tool if self.attached else self.parked_tool
            self.broadcaster.sendTransform([
                self.tf('WAIST', 'wrist_camera_optical', cam, stamp),
                self.tf('WAIST', 'sim_fork_truth', fork_truth, stamp),
                self.tf('sim_fork_truth', 'sim_tag_mount', fork_to_tag, stamp),
                self.tf('WAIST', tool_frame, tool_pose, stamp)])
            js = JointState()
            js.header.stamp = stamp
            js.name = arm.all_names + ['lhand_joint', 'rhand_joint']
            positions = dict(zip(arm.names, self.q))
            positions.update(passive_positions)
            js.position = [float(positions.get(n, 0)) for n in js.name]
            self.joints.publish(js)
            pixels = study.scene_image(cam, tag_poses, tool_pose) if study else camera.render(cam, tag_truth)
            if self.plan is None and not self.observation_saved:
                cv2.imwrite(str(args.output / 'wrist_camera.png'), pixels)
                self.observation_saved = True
            image = Image()
            image.header.frame_id, image.header.stamp = 'wrist_camera_optical', stamp
            image.height, image.width = pixels.shape
            image.encoding, image.step, image.data = 'mono8', image.width, pixels.tobytes()
            info = CameraInfo()
            info.header = image.header
            info.height, info.width = image.height, image.width
            info.distortion_model, info.d = 'plumb_bob', [0.]*5
            info.k, info.r = camera.k.flatten().tolist(), np.eye(3).flatten().tolist()
            info.p = np.column_stack([camera.k, np.zeros(3)]).flatten().tolist()
            self.info.publish(info)
            self.images.publish(image)
            self.draw(stamp)
            if preview:
                preview.update(positions, tool_pose, pixels, self.phase, self.attached)

    rclpy.init(args=[])
    node = None
    try:
        with tempfile.TemporaryDirectory(prefix='fork_sim_') as tmp:
            params = Path(tmp) / 'params.yaml'
            params.write_text(yaml.safe_dump({
                'robot_state_publisher': {'ros__parameters': {'robot_description': urdf}},
                'tool_state_publisher': {'ros__parameters': {'robot_description': tool_urdf}},
                'apriltag': {'ros__parameters': {
                    'family': '36h11', 'size': config['tag_size'], 'max_hamming': 0,
                    'pose_estimation_method': 'pnp', 'detector.decimate': 1.0,
                    'tag.ids': list(tag_frames), 'tag.frames': list(tag_frames.values()),
                    'tag.sizes': [config['tag_size']] * len(tag_frames)}}}))
            spawn('robot_state_publisher', 'robot_state_publisher', ['--ros-args', '--params-file', str(params)])
            spawn('robot_state_publisher', 'robot_state_publisher', ['--ros-args',
                  '-r', '__node:=tool_state_publisher', '--params-file', str(params),
                  '-r', 'robot_description:=/tool/robot_description'])
            spawn('apriltag_ros', 'apriltag_node', ['--ros-args', '-r', '__node:=apriltag',
                  '--params-file', str(params), '-r', 'image_rect:=/wrist_camera/image_rect',
                  '-r', 'camera_info:=/wrist_camera/camera_info'])
            if not args.no_rviz:
                rviz_config = 'left_rack_fork_sim.rviz' if study else 'apriltag_fork_sim.rviz'
                spawn('rviz2', 'rviz2', ['-d', str(share / 'rviz' / rviz_config)])
            if args.viser:
                from detachable_tools_common.rack_workcell_sim import SimulationViser

                preview = SimulationViser(urdf, tool_urdf, rack_path, room + scene_tags, args.viser_port,
                                          station_label, tag_poses if station is not None else {},
                                          tag_labels, open_browser=args.open_browser)
            node = Simulation()
            while rclpy.ok() and not (args.once and node.done):
                rclpy.spin_once(node, timeout_sec=.1)
    except KeyboardInterrupt:
        pass
    finally:
        for process in children:
            if process.poll() is None:
                process.terminate()
        for process in children:
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        for log in logs:
            log.close()
        if node:
            node.destroy_node()
        if preview:
            preview.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
