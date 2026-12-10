"""Export the validated tool-exchange frames for the EusLisp viewer."""

import json

import numpy as np
from scipy.spatial.transform import Rotation

from .rack_workcell_sim import load_simulation_model, simulation_scenery


def vector(values):
    return '#f(' + ' '.join(f'{v:.9f}' for v in values) + ')'


def export_replay(output, robot_xml, tool_xml, rack_path, boxes, frames, arm,
                  wrist_to_tool, parked_pose, passive_positions, rate):
    from skrobot.coordinates import Coordinates
    import trimesh

    output.mkdir(parents=True, exist_ok=True)
    robot, tool = map(load_simulation_model, (robot_xml, tool_xml))
    tool_root = next(link for link in tool.link_list if link.parent is None or link.parent is tool)
    joints = {joint.name: joint for joint in robot.joint_list}
    for name, value in passive_positions.items():
        joints[name].joint_angle(value)
    mobile = []
    files = []

    def save(mesh, color=None, *, preserve_geometry=False):
        name = f'part_{len(files):03}.stl'
        color = mesh.visual.main_color[:3] / 255 if color is None else color
        if len(mesh.faces) > 12000 and not preserve_geometry:
            try:
                mesh = mesh.simplify_quadric_decimation(face_count=12000)
            except ImportError:
                pass
        mesh.export(output / name)
        files.append(f'({json.dumps(name)} {vector(color)})')

    # Keep the scene colors while merging objects that share a material.
    scenery = {}
    for mesh in simulation_scenery(rack_path, boxes):
        for color in np.unique(mesh.visual.face_colors, axis=0):
            colored = mesh.submesh([(mesh.visual.face_colors == color).all(axis=1)], append=True)
            scenery.setdefault(tuple(color[:3] / 255), []).append(colored)
    for color, meshes in scenery.items():
        save(trimesh.util.concatenate(meshes), color)
    static_count = len(files)
    for link in robot.link_list + tool.link_list:
        mesh = link.concatenated_visual_mesh
        if mesh is not None:
            save(mesh, preserve_geometry=link.name.endswith('yubi_body'))
            mobile.append(link)

    was_attached = parked_pose is None
    with (output / 'trajectory.l').open('w') as stream:
        stream.write(f'({1/rate:.8f} {static_count} (\n' + '\n'.join(files) + '\n) (\n')
        for q, phase, attached in frames:
            for joint, angle in zip(arm.names, q):
                joints[joint].joint_angle(angle)
            tool_pose = arm.fk(q) @ wrist_to_tool
            if attached:
                was_attached = True
            else:
                if was_attached:
                    parked_pose = tool_pose.copy()
                tool_pose = parked_pose
                was_attached = False
            tool_root.newcoords(Coordinates(pos=tool_pose[:3, 3], rot=tool_pose[:3, :3]))
            poses = []
            for link in mobile:
                angles = Rotation.from_matrix(link.worldrot()).as_euler('xyz', suppress_warnings=True)
                poses.append('(' + vector(link.worldpos()*1000) + ' ' + vector(angles[::-1]) + ')')
            stream.write(f'({json.dumps(phase)} ' + ' '.join(poses) + ')\n')
        stream.write('))\n')
