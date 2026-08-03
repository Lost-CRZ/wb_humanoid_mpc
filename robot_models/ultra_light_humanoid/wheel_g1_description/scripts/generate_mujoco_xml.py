#!/usr/bin/env python3
"""Generate a portable MuJoCo MJCF model from wheel_g1.urdf.xacro."""

from __future__ import annotations

import argparse
import re
import tempfile
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory


PACKAGE_URI = re.compile(r"package://([^/]+)/([^\"']+)")
WHEEL_BODIES = {
    'left_F_wheel_link',
    'left_R_wheel_link',
    'right_F_wheel_link',
    'right_R_wheel_link',
}


def _parse_args() -> argparse.Namespace:
    package_share = Path(get_package_share_directory('wheel_g1_description'))
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--xacro',
        type=Path,
        default=package_share / 'urdf' / 'wheel_g1.urdf.xacro',
        help='Input wheel-G1 xacro file',
    )
    parser.add_argument(
        '--output',
        type=Path,
        default=package_share / 'mujoco' / 'wheel_g1.xml',
        help='Output MJCF file',
    )
    parser.add_argument('--left-mount-xyz', default='0.039 0 0.0406')
    parser.add_argument('--left-mount-rpy', default='0 0 0')
    parser.add_argument('--right-mount-xyz', default='0.039 0 0.0406')
    parser.add_argument('--right-mount-rpy', default='0 0 0')
    return parser.parse_args()


def _resolve_package_uris(urdf: str) -> str:
    def replace(match: re.Match[str]) -> str:
        package, relative_path = match.groups()
        return str(Path(get_package_share_directory(package)) / relative_path)

    return PACKAGE_URI.sub(replace, urdf)


def _add_simulation_scene(output: Path) -> None:
    tree = ET.parse(output)
    root = tree.getroot()
    asset = root.find('./asset')
    worldbody = root.find('./worldbody')
    pelvis = root.find("./worldbody/body[@name='pelvis']")
    if asset is None or worldbody is None or pelvis is None:
        raise RuntimeError('Generated MJCF has no asset/worldbody/pelvis')

    asset.insert(
        0,
        ET.Element(
            'texture',
            {
                'name': 'ground_checker',
                'type': '2d',
                'builtin': 'checker',
                'rgb1': '0.16 0.18 0.22',
                'rgb2': '0.55 0.58 0.62',
                'width': '512',
                'height': '512',
            },
        ),
    )
    asset.insert(
        1,
        ET.Element(
            'material',
            {
                'name': 'ground_material',
                'texture': 'ground_checker',
                'texrepeat': '20 20',
                'texuniform': 'true',
                'reflectance': '0.1',
            },
        ),
    )

    worldbody.insert(
        0,
        ET.Element(
            'geom',
            {
                'name': 'ground',
                'type': 'plane',
                'size': '5 5 0.1',
                'material': 'ground_material',
                'friction': '1.0 0.01 0.001',
                'solref': '0.004 1',
                'solimp': '0.95 0.99 0.001',
            },
        ),
    )
    pelvis.insert(0, ET.Element('freejoint', {'name': 'floating_base_joint'}))

    contact = ET.Element('contact')
    # MuJoCo treats an STL collision mesh as a convex hull by default.  The
    # ULH base is a non-convex frame, so its hull overlaps the knee and its own
    # caster wheels even though the visible meshes do not.  These are internal
    # assembly pairs and must not generate contact impulses.
    for side in ('left', 'right'):
        platform = f'{side}_ulh_attach_link'
        for other in (
            f'{side}_knee_link',
            f'{side}_F_turn_link',
            f'{side}_F_wheel_link',
            f'{side}_R_turn_link',
            f'{side}_R_wheel_link',
        ):
            contact.append(
                ET.Element(
                    'exclude',
                    {'body1': platform, 'body2': other},
                )
            )
    root.insert(list(root).index(worldbody), contact)

    # The source URDF has visual meshes but no collision elements for the
    # rubber hands.  A padded primitive is more stable for ground contact than
    # a detailed STL convex hull during an uncontrolled fall.
    for side in ('left', 'right'):
        hand = root.find(f".//body[@name='{side}_rubber_hand']")
        if hand is None:
            raise RuntimeError(f'Generated MJCF has no {side} rubber hand')
        hand_geom = hand.find(f"./geom[@mesh='{side}_rubber_hand']")
        if hand_geom is None:
            raise RuntimeError(f'Generated MJCF has no {side} hand mesh')
        hand_geom.set('contype', '0')
        hand_geom.set('conaffinity', '0')
        hand.append(
            ET.Element(
                'geom',
                {
                    'name': f'{side}_hand_collision',
                    'type': 'box',
                    'pos': '0.05 0 0',
                    'size': '0.075 0.065 0.08',
                    'rgba': '0 0 0 0',
                    'group': '3',
                    'density': '0',
                    'friction': '1.0 0.01 0.001',
                    'solref': '0.004 1',
                    'solimp': '0.95 0.99 0.001',
                },
            )
        )

    tree.write(output, encoding='utf-8', xml_declaration=True)


def _ground_wheels(output: Path, mujoco, clearance: float = 0.001) -> float:
    """Find a free-base height where a wheel is just above the ground."""
    model = mujoco.MjModel.from_xml_path(str(output))
    data = mujoco.MjData(model)

    ground_id = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_GEOM, 'ground'
    )
    free_joint_id = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_JOINT, 'floating_base_joint'
    )
    wheel_body_ids = {
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
        for name in WHEEL_BODIES
    }
    if ground_id < 0 or free_joint_id < 0 or -1 in wheel_body_ids:
        raise RuntimeError('Ground, floating base, or wheel bodies are missing')

    qpos_address = int(model.jnt_qposadr[free_joint_id])

    def wheels_touch(height: float) -> bool:
        data.qpos[:] = model.qpos0
        data.qvel[:] = 0.0
        data.qpos[qpos_address + 2] = height
        mujoco.mj_forward(model, data)
        for contact_id in range(data.ncon):
            contact = data.contact[contact_id]
            if contact.geom1 == ground_id:
                other_geom = contact.geom2
            elif contact.geom2 == ground_id:
                other_geom = contact.geom1
            else:
                continue
            if int(model.geom_bodyid[other_geom]) in wheel_body_ids:
                return True
        return False

    no_contact_height = 2.0
    if wheels_touch(no_contact_height):
        raise RuntimeError('Wheels contact the ground at the search upper bound')

    contact_height = no_contact_height
    while contact_height > -2.0 and not wheels_touch(contact_height):
        no_contact_height = contact_height
        contact_height -= 0.01
    if contact_height <= -2.0 and not wheels_touch(contact_height):
        raise RuntimeError('Could not find wheel-to-ground contact height')

    for _ in range(30):
        midpoint = 0.5 * (no_contact_height + contact_height)
        if wheels_touch(midpoint):
            contact_height = midpoint
        else:
            no_contact_height = midpoint

    grounded_height = no_contact_height + clearance
    tree = ET.parse(output)
    pelvis = tree.getroot().find("./worldbody/body[@name='pelvis']")
    if pelvis is None:
        raise RuntimeError('Generated MJCF has no pelvis body')
    pelvis.set('pos', f'0 0 {grounded_height:.9g}')
    tree.write(output, encoding='utf-8', xml_declaration=True)
    return grounded_height


def _make_mjcf_portable(output: Path) -> None:
    tree = ET.parse(output)
    root = tree.getroot()

    for mesh in root.findall('./asset/mesh'):
        file_name = mesh.get('file')
        if not file_name:
            continue
        path = Path(file_name)
        path_text = path.as_posix()
        if '/g1_description/meshes/' in path_text:
            mesh.set('file', f'assets/g1/{path.name}')
        elif '/ulh01/meshes/' in path_text:
            mesh.set('file', f'assets/ulh01/{path.name}')
        else:
            raise RuntimeError(f'Unexpected mesh source in generated MJCF: {path}')

    ET.indent(tree, space='  ')
    tree.write(output, encoding='utf-8', xml_declaration=True)


def main() -> None:
    try:
        import mujoco
        import xacro
    except ImportError as exc:
        raise SystemExit(
            'This generator requires the Python packages mujoco and xacro. '
            'Run it from a ROS-sourced environment containing MuJoCo.'
        ) from exc

    args = _parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)

    mappings = {
        'left_mount_xyz': args.left_mount_xyz,
        'left_mount_rpy': args.left_mount_rpy,
        'right_mount_xyz': args.right_mount_xyz,
        'right_mount_rpy': args.right_mount_rpy,
    }
    document = xacro.process_file(str(args.xacro), mappings=mappings)
    root = document.documentElement
    compiler_nodes = root.getElementsByTagName('compiler')
    if compiler_nodes:
        compiler = compiler_nodes[0]
        compiler.setAttribute('fusestatic', 'false')
        compiler.setAttribute('discardvisual', 'false')
        compiler.setAttribute('strippath', 'false')
        # Package URIs are resolved to absolute paths below.  A meshdir from
        # the source URDF would otherwise be prepended by MuJoCo's importer.
        if compiler.hasAttribute('meshdir'):
            compiler.removeAttribute('meshdir')

    resolved_urdf = _resolve_package_uris(document.toxml())
    with tempfile.TemporaryDirectory(prefix='wheel_g1_mujoco_') as temp_dir:
        urdf_path = Path(temp_dir) / 'wheel_g1.urdf'
        urdf_path.write_text(resolved_urdf, encoding='utf-8')
        model = mujoco.MjModel.from_xml_path(str(urdf_path))
        mujoco.mj_saveLastXML(str(args.output), model)

    _add_simulation_scene(args.output)
    base_height = _ground_wheels(args.output, mujoco)
    _make_mjcf_portable(args.output)
    print(
        f'Generated {args.output} '
        f'with floating base at z={base_height:.4f} m'
    )


if __name__ == '__main__':
    main()
