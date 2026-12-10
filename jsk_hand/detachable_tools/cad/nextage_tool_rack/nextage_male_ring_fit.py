"""Apply the ring clearance relief to the simulated long screwlock male."""
import argparse
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import trimesh
import yaml

from detachable_tools_common.fork_simulation import fixed_transform, transform


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('urdf', type=Path, help='JSKNextageOpenGripper.urdf')
    args = parser.parse_args()
    share = Path(__file__).resolve().parents[2]
    config = yaml.safe_load((share / 'config/left_rack_fork_simulation.yaml').read_text())
    robot = ET.parse(args.urdf).getroot()
    fork_to_male = (transform(config['fork_to_tool_xyz'], config['fork_to_tool_rpy'])
                    @ fixed_transform(robot, 'lhand_base_link', 'lhand_screwlock_male_1'))
    fork_to_male[:3, 3] *= 1000
    assets = share / 'meshes/nextage_rack_workcell'
    male = trimesh.load_mesh(assets / 'long_screwlock_male.stl')
    male.apply_transform(fork_to_male)

    # Blend in the relief between Z=7 and 8 mm, above the two fork shoulders.
    # The pins sit within the radius limit and retain their exact CAD geometry.
    radii = np.linalg.norm(male.vertices[:, :2], axis=1)
    blend = np.clip((male.vertices[:, 2] - 7.), 0., 1.)
    scale = np.minimum(1., 17.7 / np.maximum(radii, 1e-9))
    male.vertices[:, :2] *= (1. - blend * (1. - scale))[:, None]

    male.apply_transform(np.linalg.inv(fork_to_male))
    male.export(assets / 'long_screwlock_male_ring_fit.stl')


if __name__ == '__main__':
    main()
