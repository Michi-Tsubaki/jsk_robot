"""Assets and AprilTag placement checks for the left-arm simulation."""
from tempfile import mkdtemp
from pathlib import Path

import cv2
import numpy as np

from .fork_geometry import collision_triangles
from .fork_simulation import TagCamera, transform

# Keep the floor datum from the saved agentic_mp sequence.
FLOOR_Z_M = -.97516146394686806
DESK_HEIGHT_M = .70
DESK_TOP_M = FLOOR_Z_M + DESK_HEIGHT_M


def placed_rack_assets(source, output, offset):
    """Translate the rack while leaving the desk and room coordinates fixed."""
    if not any(offset):
        return source
    import trimesh

    output.mkdir(parents=True, exist_ok=True)
    placed = Path(mkdtemp(prefix='rack-model-', dir=output))
    for name in ('rack_frame.stl', 'rack_forks.stl'):
        mesh = trimesh.load_mesh(source / name)
        mesh.apply_translation(np.asarray(offset)*1000.)  # The source STLs are in mm.
        mesh.export(placed / name)
    rack = trimesh.load_scene(source / 'rack_on_desk.glb')
    rack.apply_translation(offset)  # The GLB is in metres.
    rack.export(placed / 'rack_on_desk.glb')
    return placed


def workcell_boxes():
    """Box centers, sizes and colors in WAIST. Front table from agentic_mp."""
    tabletop = (.68, .64, .55)
    metal = (.55, .62, .64)
    yield 'front table', (.50, 0., DESK_TOP_M - .015), (.70, 1.20, .030), tabletop
    yield 'left table return', (.335, .76, DESK_TOP_M - .015), (1.03, .32, .030), tabletop
    leg_height = DESK_HEIGHT_M - .03
    for x, y in ((.19, -.56), (.81, -.56), (.19, .56), (.81, .56),
                 (-.14, .88), (.81, .88)):
        yield f'table leg {x} {y}', (x, y, FLOOR_Z_M + leg_height/2), (.04, .04, leg_height), metal
    yield 'floor', (.30, .30, FLOOR_Z_M - .015), (2.55, 2.40, .030), (.42, .46, .47)
    yield from background_boxes()


def background_boxes():
    """Room behind the robot, split at WAIST Z = 0."""
    yield 'wall below waist', (-.95, .30, -.49), (.05, 2.30, .98), (.73, .72, .67)
    yield 'window panes', (-.976, .30, .58), (.025, 2.30, 1.16), (.64, .75, .80)
    yield 'window sill', (-.912, .30, .02), (.08, 2.33, .04), (.84, .84, .80)
    for y in (-.85, .30, 1.45):
        yield f'window mullion {y}', (-.944, y, .59), (.04, .032, 1.18), (.83, .83, .79)
    for i in range(25):
        yield f'blind slat {i:02}', (-.926, .30, .069 + .043 * i), (.040, 2.27, .020), (.90, .89, .84)


def tag_boxes(tag_id, pose, size, thickness=.002):
    """Printable square with a one-cell quiet border, for both viewers."""
    cell = size / 8
    prefix = f'Tag {tag_id}'
    yield (prefix + ' paper', pose @ transform([0, 0, -thickness/2]),
           (10*cell, 10*cell, thickness), (1, 1, 1))
    bitmap = cv2.resize(TagCamera.tag_bitmap(tag_id), (8, 8), interpolation=cv2.INTER_NEAREST)
    for row, col in np.argwhere(bitmap < 128):
        yield (f'{prefix} ink {row} {col}', pose @ transform([(col-3.5)*cell, (3.5-row)*cell, .00001]),
               (cell, cell, .00002), (0, 0, 0))


def rack_tags(config):
    fork_to_tag = transform(config['fork_to_tag_xyz'], config['fork_to_tag_rpy'])
    return {station['tag_id']: transform(station['fork_xyz'], config['fork_rpy']) @ fork_to_tag
            for station in config['stations'].values()}


class RackTagStudy:
    """Check synthetic images and tag sight lines through rack and gripper meshes."""
    def __init__(self, camera, rack_paths, tool_xml, parked=()):
        import trimesh

        self.camera = camera
        self.rack = trimesh.util.concatenate([
            trimesh.load(path, force='mesh', process=False) for path in rack_paths])
        self.rack.apply_scale(.001)
        obstacles = [self.rack]
        for _, description, pose in parked:
            triangles = np.concatenate(tuple(collision_triangles(description, pose).values()))
            obstacles.append(trimesh.Trimesh(vertices=triangles.reshape(-1, 3),
                                faces=np.arange(triangles.size // 3).reshape(-1, 3), process=False))
        self.rack = trimesh.util.concatenate(obstacles)
        triangles = np.concatenate(tuple(collision_triangles(tool_xml, np.eye(4)).values()))
        self.gripper = trimesh.Trimesh(vertices=triangles.reshape(-1, 3),
                                     faces=np.arange(triangles.size // 3).reshape(-1, 3))
        self.detector = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        half = .625 * camera.size  # Black square plus one white cell on every edge.
        grid = (-half, 0., half)
        self.tag_points = np.array([(x, y, 0.) for x in grid for y in grid])
        self.last_image = None
        self.last_poses = None

    @staticmethod
    def occluded(mesh, origin, points):
        directions = points - origin
        lengths = np.linalg.norm(directions, axis=1)
        hits, rays, _ = mesh.ray.intersects_location(np.broadcast_to(origin, points.shape),
                                                     directions / lengths[:, None], multiple_hits=True)
        return bool(len(rays) and np.any(np.linalg.norm(hits - origin, axis=1) < lengths[rays] - .0003))

    def scene_image(self, camera_pose, tags, tool_pose):
        poses = (camera_pose, tool_pose)
        if self.last_poses is not None and all(np.array_equal(a, b) for a, b in zip(poses, self.last_poses)):
            return self.last_image
        image = np.full((self.camera.height, self.camera.width), 230, np.uint8)
        for tag_id, tag_pose in tags.items():
            projection, _ = self.render(camera_pose, tag_pose, tool_pose, tag_id)
            np.copyto(image, projection, where=projection != 230)
        self.last_poses = poses
        self.last_image = image
        return image

    def render(self, camera_pose, tag_pose, tool_pose, tag_id=None):
        image = self.camera.render(camera_pose, tag_pose, tag_id)
        if image.min() >= 220:
            return image, False
        points = self.tag_points @ tag_pose[:3, :3].T + tag_pose[:3, 3]
        origin = camera_pose[:3, 3]
        rotation = tool_pose[:3, :3]
        translation = tool_pose[:3, 3]
        if (self.occluded(self.rack, origin, points)
                or self.occluded(self.gripper, (origin - translation) @ rotation,
                                 (points - translation) @ rotation)):
            image.fill(230)
            return image, True
        return image, False

    def detections(self, image):
        if hasattr(cv2.aruco, 'ArucoDetector'):
            corners, ids, _ = cv2.aruco.ArucoDetector(self.detector).detectMarkers(image)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(image, self.detector)
        results = {}
        if ids is not None:
            for tag_id, (points,) in zip(ids.ravel(), corners):
                edge = np.linalg.norm(points - np.roll(points, 1, axis=0), axis=1).min()
                margin = min(points[:, 0].min(), points[:, 1].min(),
                             self.camera.width - points[:, 0].max(),
                             self.camera.height - points[:, 1].max())
                results[int(tag_id)] = {'short_edge_px': float(edge), 'image_margin_px': float(margin)}
        return results


def load_simulation_model(xml):
    import xml.etree.ElementTree as ET
    from pathlib import Path

    from ament_index_python.packages import get_package_share_directory
    from skrobot.model import RobotModel

    root = ET.fromstring(xml)
    for mesh in root.findall('.//mesh'):
        uri = mesh.get('filename')
        if uri.startswith('package://'):
            package, relative = uri.removeprefix('package://').split('/', 1)
            mesh.set('filename', str(Path(get_package_share_directory(package)) / relative))
    return RobotModel.from_urdf(ET.tostring(root, encoding='unicode'))


def simulation_scenery(rack_path, boxes):
    import trimesh

    scenery = []
    if rack_path:
        scenery.append(trimesh.load_scene(rack_path / 'rack_on_desk.glb').to_geometry())
    for _, matrix, dims, color in boxes:
        mesh = trimesh.creation.box(extents=dims, transform=matrix)
        mesh.visual.face_colors = (*[round(v*255) for v in color], 255)
        scenery.append(mesh)
    return scenery


class WorkcellViser:
    """Show the rack, tags and NEXTAGE model in Scikit-Robot's Viser viewer."""

    def __init__(self, robot_xml, rack_path, boxes, port, tagged_poses, tag_labels):
        from functools import partial
        from unittest.mock import patch

        import trimesh
        import viser
        from scipy.spatial.transform import Rotation
        from skrobot.model import CascadedLink
        from skrobot.model.primitives import MeshLink
        from skrobot.viewers import ViserViewer

        robot = load_simulation_model(robot_xml)
        self.joints = {joint.name: joint for joint in robot.joint_list}

        # ViserViewer currently constructs ViserServer without forwarding its network options.
        with patch.object(viser, 'ViserServer', partial(viser.ViserServer, host='127.0.0.1', port=port)):
            self.viewer = ViserViewer(draw_grid=False)
        self.viewer.add(CascadedLink(link_list=robot.link_list))
        self.viewer.add(MeshLink(trimesh.util.concatenate(simulation_scenery(rack_path, boxes)), name='Workcell'))

        position = np.array([1.14, 1.20 if rack_path else -.9, .78])
        center = np.array([.10, .34 if rack_path else -.20, .06])
        back = position - center
        distance = np.linalg.norm(back)
        back /= distance
        right = np.cross([0., 0., 1.], back)
        right /= np.linalg.norm(right)
        rotation = np.column_stack((right, np.cross(back, right), back))
        self.viewer.set_camera(angles=Rotation.from_matrix(rotation).as_euler('xyz'),
                               distance=distance, center=center)

        self.server = self.viewer._server
        for tag_id, pose in tagged_poses.items():
            self.server.scene.add_label(f'/Tag label {tag_id}', tag_labels[tag_id],
                                        position=pose[:3, 3] + [0, .015, .07])

    def set_joints(self, positions):
        for name, joint in self.joints.items():
            if name in positions:
                joint.joint_angle(positions[name])

    def close(self):
        self.viewer.close()


class SimulationViser(WorkcellViser):
    """Render the same joint states, tool pose and camera image as RViz."""

    def __init__(self, robot_xml, tool_xml, rack_path, boxes, port, station_label, tagged_poses,
                 tag_labels, open_browser=False):
        from skrobot.model import CascadedLink

        super().__init__(robot_xml, rack_path, boxes, port, tagged_poses, tag_labels)
        tool = load_simulation_model(tool_xml)
        self.tool_root = next(link for link in tool.link_list if link.parent is None or link.parent is tool)
        self.viewer.add(CascadedLink(link_list=tool.link_list))
        with self.server.gui.add_folder('AprilTag simulation'):
            self.server.gui.add_markdown(f'**{station_label}**')
            if rack_path:
                self.server.gui.add_markdown(f'Desk height: {100*DESK_HEIGHT_M:.0f} cm above floor')
            self.status = self.server.gui.add_markdown('')
            self.image = self.server.gui.add_image(np.full((480, 640, 3), 230, dtype=np.uint8),
                                                   label='Wrist camera', format='png')
        self.last_status = None
        self.last_image = None
        self.viewer.show(open_browser=open_browser)

    def update(self, positions, tool_pose, pixels, phase, attached):
        from skrobot.coordinates import Coordinates

        self.set_joints(positions)
        self.tool_root.newcoords(Coordinates(pos=tool_pose[:3, 3], rot=tool_pose[:3, :3]))
        self.viewer.redraw()
        status = f'**{phase}**  \nGripper: {"locked" if attached else "released"}'
        if status != self.last_status:
            self.status.content = status
            self.last_status = status
        if not np.array_equal(pixels, self.last_image):
            self.image.image = cv2.cvtColor(pixels, cv2.COLOR_GRAY2RGB)
            self.last_image = pixels
