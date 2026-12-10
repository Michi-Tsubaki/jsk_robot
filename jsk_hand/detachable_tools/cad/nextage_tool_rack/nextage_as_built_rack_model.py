"""Photo-derived Nextage rack assembly, in WAIST millimetres.

Source: figs/Image_*.jpeg and the accepted 150 mm-pitch TCP map. The white
fork in the photos is station 3; stations 1 and 2 are matching planned copies.
MISUMI 40-series dimensions are a visual reference, not a part identification.
Frame lengths, bracket, foot and fastener details are provisional photo estimates.
Fork throat and seating offset retain the uncalibrated existing fork CAD datum.
Manufacturing tolerance, printed polymer and mounting loads are unspecified.
"""
from pathlib import Path

from build123d import Box, Color, Compound, Cylinder, Pos, Rot


# Placement confirmed in the left-hand reachability map.
first_tcp_x_mm = 50.0
pitch_mm = 150.0
station_count = 3
tcp_y_mm = 550.0
tcp_z_mm = 200.0

# Existing tool/fork model, config/nextage_fork_api.yaml (nominal).
seat_below_tcp_mm = 15.0
seat_radius_mm = 20.5
fork_thickness_mm = 8.0
mouth_depth_mm = 40.0

# Approximate frame and bracket geometry inferred from the photos.
extrusion_mm = 40.0
slot_opening_mm = 10.0
slot_pocket_mm = 18.0
slot_depth_mm = 8.0
slot_lip_mm = 3.0
core_hole_mm = 7.0
rail_behind_seat_mm = 58.0
upright_end_offset_mm = 65.0
base_z_mm = -190.0
upright_above_fork_mm = 145.0
foot_length_mm = 185.0
fork_width_mm = 64.0
mount_overhang_mm = 5.0
web_height_mm = 36.0
web_thickness_mm = 5.0
web_hole_mm = 6.0
bolt_pitch_mm = 35.0
bolt_hole_mm = 6.6
bolt_head_d_mm = 10.0
bolt_head_h_mm = 4.5
brace_width_mm = 27.0
brace_leg_mm = 26.0
brace_thickness_mm = 5.0
gauge_relief_mm = .05

frame_color = Color(.08, .09, .10)
foot_color = Color(.59, .63, .65)
fork_color = Color(.95, .94, .89)
planned_color = Color(.80, .84, .86)
metal_color = Color(.65, .66, .62)


def stations():
    return [(first_tcp_x_mm + i * pitch_mm, tcp_y_mm, tcp_z_mm - seat_below_tcp_mm)
            for i in range(station_count)]


def frame_dimensions():
    first, *_, last = stations()
    return (first[0] - upright_end_offset_mm, last[0] + upright_end_offset_mm,
            tcp_y_mm + rail_behind_seat_mm,
            first[2] - (fork_thickness_mm + extrusion_mm) / 2)


def colored(shape, label, color):
    shape.label = label
    shape.color = color
    return shape


def extrusion(length_mm):
    """Simplified four-sided T-slotted extrusion along local Z."""
    half_mm = extrusion_mm / 2
    profile = Box(extrusion_mm, extrusion_mm, length_mm)
    window = Pos(0, half_mm, 0) * Box(slot_opening_mm, slot_depth_mm * 2, length_mm * 2)
    recess = Pos(0, half_mm - (slot_depth_mm + slot_lip_mm) / 2, 0) * Box(
        slot_pocket_mm, slot_depth_mm - slot_lip_mm, length_mm * 2)
    for i in range(4):
        rotation = Rot(Z=90 * i)
        profile -= rotation * window
        profile -= rotation * recess
    profile -= Cylinder(core_hole_mm / 2, length_mm * 2)
    return profile


def fork_bracket(x_mm, y_mm, z_mm, rail_y_mm):
    rail_front_mm = rail_y_mm - extrusion_mm / 2
    front_mm = y_mm - mouth_depth_mm
    back_mm = rail_y_mm + extrusion_mm / 2 + mount_overhang_mm
    bracket = Pos(x_mm, (front_mm + back_mm) / 2, z_mm) * Box(
        fork_width_mm, back_mm - front_mm, fork_thickness_mm)
    bore = Pos(x_mm, y_mm, z_mm) * Cylinder(seat_radius_mm, fork_thickness_mm * 2)
    throat = Pos(x_mm, front_mm, z_mm) * Box(
        seat_radius_mm * 2, mouth_depth_mm * 2, fork_thickness_mm * 2)
    bracket = bracket - bore - throat
    web_z_mm = z_mm - (fork_thickness_mm + web_height_mm) / 2
    web_y_mm = rail_front_mm - web_thickness_mm / 2
    web = Pos(x_mm, web_y_mm, web_z_mm) * Box(fork_width_mm, web_thickness_mm, web_height_mm)
    web -= Pos(x_mm, web_y_mm, web_z_mm) * Rot(X=90) * Cylinder(web_hole_mm / 2, web_thickness_mm * 2)
    bracket += web
    for sign in (-1, 1):
        bracket -= Pos(x_mm + sign * bolt_pitch_mm / 2, rail_y_mm, z_mm) * Cylinder(
            bolt_hole_mm / 2, fork_thickness_mm * 2)
    return bracket


def build(table_top_mm=None, reference_holder=False):
    left_mm, right_mm, rail_y_mm, rail_z_mm = frame_dimensions()
    if reference_holder:
        # The holder web ends at WAIST Y=604 and its mounting pad underside is Z=179.
        rail_y_mm, rail_z_mm = 604 + extrusion_mm / 2, 179 - extrusion_mm / 2
    half_mm = extrusion_mm / 2
    upright_y_mm = rail_y_mm + extrusion_mm
    upright_front_mm = upright_y_mm - half_mm
    span_mm = right_mm - left_mm - extrusion_mm
    mid_x_mm = (left_mm + right_mm) / 2
    foot_bottom_mm = base_z_mm if table_top_mm is None else table_top_mm
    base_center_mm = foot_bottom_mm + half_mm
    fork_z_mm = stations()[0][2]
    top_mm = fork_z_mm + upright_above_fork_mm
    vertical_mm = top_mm - foot_bottom_mm
    bottom_rail = extrusion(span_mm)
    front_rail = extrusion(right_mm - left_mm + extrusion_mm)
    vertical = extrusion(vertical_mm)
    feet = extrusion(foot_length_mm)
    parts = [
        colored(Pos(mid_x_mm, rail_y_mm, rail_z_mm) * Rot(Y=90) * front_rail, 'Fork crossbar', frame_color),
        colored(Pos(mid_x_mm, upright_y_mm, base_center_mm) * Rot(Y=90) * bottom_rail,
                'Bottom crossbar', frame_color),
    ]
    for x_mm, sign, end in ((left_mm, 1, 'near'), (right_mm, -1, 'far')):
        parts.append(colored(Pos(x_mm, upright_y_mm, (foot_bottom_mm + top_mm) / 2) * vertical,
                             f'{end} upright', frame_color))
        parts.append(colored(Pos(x_mm, upright_y_mm + half_mm + foot_length_mm / 2, base_center_mm)
                             * Rot(X=-90) * feet, f'{end} foot', foot_color))
        rail_bottom_mm = rail_z_mm - half_mm
        upper_lip = Pos(x_mm, upright_front_mm - brace_leg_mm / 2,
                        rail_bottom_mm - brace_thickness_mm / 2) * Box(
                            brace_width_mm, brace_leg_mm, brace_thickness_mm)
        upper_leg = Pos(x_mm, upright_front_mm - brace_thickness_mm / 2,
                        rail_bottom_mm - brace_leg_mm / 2) * Box(
                            brace_width_mm, brace_thickness_mm, brace_leg_mm)
        parts.append(colored(upper_lip + upper_leg, f'{end} front frame bracket', metal_color))
        inner_x_mm = x_mm + sign * half_mm
        bottom_top_mm = base_center_mm + half_mm
        base_lip = Pos(inner_x_mm + sign * brace_leg_mm / 2, upright_y_mm,
                       bottom_top_mm + brace_thickness_mm / 2) * Box(
                           brace_leg_mm, brace_width_mm, brace_thickness_mm)
        base_leg = Pos(inner_x_mm + sign * brace_thickness_mm / 2, upright_y_mm,
                       bottom_top_mm + brace_leg_mm / 2) * Box(
                           brace_thickness_mm, brace_width_mm, brace_leg_mm)
        parts.append(colored(base_lip + base_leg, f'{end} base frame bracket', metal_color))
    for i, (x_mm, y_mm, z_mm) in enumerate(stations(), 1):
        state = 'photo reference' if i == station_count else 'planned copy'
        color = fork_color if i == station_count else planned_color
        if not reference_holder:
            parts.append(colored(fork_bracket(x_mm, y_mm, z_mm, rail_y_mm), f'Fork {i} ({state})', color))
        screw_y, screw_z, screw_pitch = (y_mm + 69, z_mm - 2, 25) if reference_holder else (
            rail_y_mm, z_mm + fork_thickness_mm / 2, bolt_pitch_mm)
        for sign in (-1, 1):
            head = Pos(x_mm + sign * screw_pitch / 2, screw_y,
                       screw_z + bolt_head_h_mm / 2) * Cylinder(
                           bolt_head_d_mm / 2, bolt_head_h_mm)
            parts.append(colored(head, f'Fork {i} top fastener {sign:+}', metal_color))
    return Compound(children=parts, label='Nextage photo-derived rack')


def interfaces():
    return []


def checks():
    centers = stations()
    _, y_mm, z_mm = centers[-1]
    span = (z_mm - fork_thickness_mm / 2, z_mm + fork_thickness_mm / 2)
    return [
        {'feature': 'Three seat centers and 150 mm pitch',
         'clear': {'cylinder': (seat_radius_mm - gauge_relief_mm) * 2, 'axis': 'z',
                   'at': [(x, y) for x, y, _ in centers], 'span': span}},
        {'feature': 'Negative-Y entry corridor',
         'clear': {'box': (2 * (seat_radius_mm - gauge_relief_mm), mouth_depth_mm * 2, fork_thickness_mm),
                   'at': [(x, y - mouth_depth_mm, z) for x, y, z in centers]}},
        {'feature': 'Two tines per fork',
         'material': {'box': (web_thickness_mm, mouth_depth_mm / 2, fork_thickness_mm / 2),
                      'at': [(x + sign * (seat_radius_mm + fork_width_mm / 2) / 2,
                              y_mm - mouth_depth_mm / 2, z_mm)
                             for x, _, _ in centers for sign in (-1, 1)]},
         'min_mm3': web_thickness_mm * mouth_depth_mm * fork_thickness_mm / 10},
    ]


def export_viser(path, assembly=None):
    """Write a Z-up, metre-scale coloured mesh for Viser."""
    import numpy as np
    import trimesh

    scene = trimesh.Scene()
    for component in (build() if assembly is None else assembly).children:
        vertices, triangles = component.tessellate(.08, .12)
        mesh = trimesh.Trimesh(vertices=np.asarray([tuple(v) for v in vertices]) / 1000.,
                               faces=triangles, process=False)
        mesh.visual.face_colors = np.round(np.asarray(tuple(component.color)) * 255).astype(np.uint8)
        scene.add_geometry(mesh, geom_name=component.label)
    scene.export(path)


def export_workcell(output, desk_top_mm):
    """Use the SolidWorks holder tessellation in the RViz and Viser meshes."""
    import numpy as np
    import trimesh
    from build123d import export_stl

    output.mkdir(parents=True, exist_ok=True)
    frame = build(table_top_mm=desk_top_mm, reference_holder=True)
    frame_path = output / 'rack_frame.stl'
    export_stl(frame, frame_path)
    holder = trimesh.load_mesh(Path(__file__).with_name('solidworks_fork_holder.stl'))
    forks = []
    scene = trimesh.Scene()
    for part in frame.children:
        vertices, triangles = part.tessellate(.08, .12)
        mesh = trimesh.Trimesh(vertices=np.asarray([tuple(v) for v in vertices]) / 1000.,
                               faces=triangles, process=False)
        mesh.visual.face_colors = np.round(np.asarray(tuple(part.color)) * 255).astype(np.uint8)
        scene.add_geometry(mesh, geom_name=part.label)
    for i, center in enumerate(stations(), 1):
        placed = holder.copy()
        placed.apply_translation(center)
        forks.append(placed.copy())
        placed.apply_scale(.001)
        placed.visual.face_colors = (242, 240, 227, 255)
        scene.add_geometry(placed, geom_name=f'Fork {i}')
    trimesh.util.concatenate(forks).export(output / 'rack_forks.stl')
    scene.export(output / 'rack_on_desk.glb')


if __name__ == '__main__':
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--desk-meshes', type=Path, help='Export the rack with its feet on a desk')
    parser.add_argument('--desk-top-mm', type=float, default=-275.16146394686806,
                        help='Desk surface Z in WAIST millimetres')
    args = parser.parse_args()
    output = args.desk_meshes
    if output is None:
        export_viser(Path(__file__).with_name('nextage_as_built_rack.glb'))
    else:
        export_workcell(output, args.desk_top_mm)
