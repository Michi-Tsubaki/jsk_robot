"""Export the rack's YUBI body without its original side-mounted screwlock."""

from pathlib import Path

import numpy as np
import trimesh


def main():
    share = Path(__file__).resolve().parents[2]
    source = share / 'meshes/yubi/yubi_xc330_front_flat_with_interface.stl'
    destination = share / 'meshes/nextage_rack_workcell/yubi_body.stl'
    mesh = trimesh.load_mesh(source)
    components = trimesh.graph.connected_components(
        mesh.face_adjacency, nodes=np.arange(len(mesh.faces)))

    # The original 37 mm screwlock (threads and eight pins) is a single
    # CAD shell on the -Y face. Bounds are in the source's millimetres.
    coupler_bounds = [[-33.5, -54., -49.5], [3.5, -39., -12.5]]
    couplers = []
    for faces in components:
        if len(faces) == 33000:
            vertices = mesh.vertices[mesh.faces[faces]]
            bounds = [vertices.min(axis=(0, 1)), vertices.max(axis=(0, 1))]
            if np.allclose(bounds, coupler_bounds, atol=.05, rtol=0.):
                couplers.append(faces)
    if len(couplers) != 1:
        raise ValueError('Expected one original YUBI screwlock shell')

    keep = np.ones(len(mesh.faces), dtype=bool)
    keep[couplers[0]] = False
    mesh.update_faces(keep)
    mesh.remove_unreferenced_vertices()
    mesh.export(destination)


if __name__ == '__main__':
    main()
