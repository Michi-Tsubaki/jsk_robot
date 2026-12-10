"""Simulation-only rack tool descriptions with a shared screwlock interface."""

from copy import deepcopy
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from .fork_simulation import fixed_transform, transform


TOOL_LABELS = {'yubi': 'YUBI', 'forceps_gripper': 'Gripper + forceps',
               'needle_holder': 'Needle holder', 'generic': 'Generic'}


def add_fixed_link(robot, parent, name, pose):
    urdf_link = ET.SubElement(robot, 'link', name=name)
    joint = ET.SubElement(robot, 'joint', name=name + '_mount', type='fixed')
    ET.SubElement(joint, 'parent', link=parent)
    ET.SubElement(joint, 'child', link=name)
    ET.SubElement(joint, 'origin', xyz=' '.join(map(str, pose[:3, 3])),
                  rpy=' '.join(map(str, Rotation.from_matrix(pose[:3, :3]).as_euler('xyz'))))
    return urdf_link


def add_mesh(link, path, color, scale=1.):
    for kind in ('visual', 'collision'):
        element = ET.SubElement(link, kind)
        geometry = ET.SubElement(element, 'geometry')
        ET.SubElement(geometry, 'mesh', filename=path.as_uri(), scale=' '.join([str(scale)]*3))
        if kind == 'visual':
            material = ET.SubElement(element, 'material', name=link.get('name') + '_color')
            ET.SubElement(material, 'color', rgba=' '.join(map(str, (*color, 1.))))


def mount_native_female_ring(robot, mesh_path, output):
    """Keep the native wrist geometry and show its two rings separately."""
    import trimesh

    wrist = robot.find("link[@name='LARM_NEJINEJI_Link']")
    parts = trimesh.load_mesh(mesh_path).split(only_watertight=False, repair=False)
    rings = []
    for axis_bounds, width in [((17.03, 27.53), 37.75), ((25.03, 34.03), 43.)]:
        matching = [part for part in parts if np.allclose(part.bounds[:, 1], axis_bounds, atol=.02)
                    and np.allclose(part.extents[[0, 2]], width, atol=.05)]
        if len(matching) != 1:
            raise ValueError(f'Expected a unique native wrist ring at axial bounds {axis_bounds}')
        rings.append(matching[0])
    output.mkdir(parents=True, exist_ok=True)
    for geometry in wrist.findall('visual') + wrist.findall('collision'):
        wrist.remove(geometry)
    housing = trimesh.util.concatenate([part for part in parts
                                        if all(part is not ring for ring in rings)])
    housing_path = output / 'native_wrist_housing.stl'
    housing.export(housing_path)
    add_mesh(wrist, housing_path, (.50, .50, .50), scale=.001)
    for part, name, color in (
            (rings[0], 'native_female_ring', (.92, .91, .86)),
            (rings[1], 'native_female_collar', (.86, .85, .80))):
        link = add_fixed_link(robot, wrist.get('name'), name, transform())
        path = output / (name + '.stl')
        part.export(path)
        add_mesh(link, path, color, scale=.001)


def tool_descriptions(gripper_xml, share, fork_to_tool, male_mesh):
    """Express the three tool bodies in the common, replaceable tool frame."""
    gripper = ET.fromstring(gripper_xml)
    asset = share / 'meshes/nextage_rack_workcell'
    root_name = 'lhand_base_link'
    male_name = 'lhand_screwlock_male_1'
    coupler_pose = fixed_transform(gripper, root_name, male_name)

    # Reuse the recorded 3D-COSI hold in the gripper tip frame.
    tip = fixed_transform(gripper, root_name, 'lhand_tip_link')
    hold = transform([-.0005, -.0368137122, .0445235401])
    hold[:3, :3] = Rotation.from_quat(
        [-.6157108425, .6157108425, -.3477070009, -.3477070009]).as_matrix()
    held = add_fixed_link(gripper, root_name, 'held_tissue_forceps', tip @ hold)
    add_mesh(held, asset / 'held_tissue_forceps.stl', (.76, .78, .8))
    for name, sign in [('lhand_finger_11', -1), ('lhand_finger_13', 1)]:
        joint = next(
            item for item in gripper.findall('joint') if item.find('child').get('link') == name)
        joint.set('type', 'fixed')
        joint.find('origin').set('xyz', f'{sign*.0070578128} 0 0')
        for item in list(joint):
            if item.tag not in ('parent', 'child', 'origin'):
                joint.remove(item)
    for item in list(gripper):
        if item.tag not in ('joint', 'link', 'material'):
            gripper.remove(item)

    needle = ET.fromstring((share / 'urdf/lhand_needle_holder.urdf').read_text().replace(
        'package://detachable_tools/', share.as_uri() + '/'))
    for item in list(needle):
        if item.tag not in ('joint', 'link', 'material') or item.get('name') in (
                'lhand_detach_link_0', 'lhand_detach_joint_0', 'lhand_base_link'):
            needle.remove(item)
    needle_body = 'needle_direct_mount'
    for joint in needle.findall('joint'):
        if joint.find('parent').get('link') == root_name:
            joint.find('parent').set('link', needle_body)
    ET.SubElement(needle, 'link', name=root_name)
    inverse = np.linalg.inv(fork_to_tool)
    # Turn the body 90 degrees from the side-facing layout. The original
    # -10.5 mm flange plane now meets the common male's -3.675 mm lower face.
    add_fixed_link(needle, root_name, needle_body, inverse @ transform([0, 0, .006825]))

    yubi = ET.Element('robot', name='rack_yubi')
    ET.SubElement(yubi, 'link', name=root_name)
    # CAD rear-face center (-15, -39, -31) mm. Point the fingers down and
    # turn the broad housing clear of the rack crossbar.
    yubi_pose = transform([-.031, .015, -.057675], [-np.pi/2, 0, np.pi/2])
    body = add_fixed_link(yubi, root_name, 'yubi_body', inverse @ yubi_pose)
    add_mesh(body, asset / 'yubi_body.stl', (.72, .72, .76), scale=.001)

    for robot in (needle, yubi):
        male = add_fixed_link(robot, root_name, male_name, coupler_pose)
        add_mesh(male, male_mesh, (.60, .62, .65), scale=.001)
    # Seat on the recessed top face, 15 mm below the common male.
    gap = .015
    spacer = add_fixed_link(yubi, root_name, 'yubi_top_adapter',
                            inverse @ transform([0, 0, -.003675-gap/2]))
    for kind in ('visual', 'collision'):
        geometry = ET.SubElement(ET.SubElement(spacer, kind), 'geometry')
        ET.SubElement(geometry, 'cylinder', radius='.009', length=str(gap))
    return {key: ET.tostring(robot, encoding='unicode') for key, robot in
            [('yubi', yubi), ('forceps_gripper', gripper), ('needle_holder', needle)]}


def seat_parked_tools(robot, parked):
    """Attach parked tools to WAIST for visualization without joint state inputs."""
    for station, tool_xml, pose in parked:
        prefix = f'parked_{station}_'
        source = ET.fromstring(tool_xml)
        root = add_fixed_link(robot, 'WAIST', prefix + 'lhand_base_link', pose)
        for link in source.findall('link'):
            if link.get('name') == 'lhand_base_link':
                root.extend(deepcopy(list(link)))
            else:
                link.set('name', prefix + link.get('name'))
                robot.append(link)
        for joint in source.findall('joint'):
            joint.set('name', prefix + joint.get('name'))
            joint.set('type', 'fixed')
            for element in list(joint):
                if element.tag in ('parent', 'child'):
                    element.set('link', prefix + element.get('link'))
                elif element.tag != 'origin':
                    joint.remove(element)
            robot.append(joint)
        robot.extend(source.findall('material'))
