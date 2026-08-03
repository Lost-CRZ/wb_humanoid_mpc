#!/usr/bin/env python3
"""Validate wheel-G1 body topology and movable-joint forward kinematics."""

from __future__ import annotations

import argparse
from pathlib import Path

from ament_index_python.packages import get_package_share_directory


EXPECTED_ULH_PARENTS = {
    'left_ulh_attach_link': 'left_ankle_roll_link',
    'left_F_turn_link': 'left_ulh_attach_link',
    'left_F_wheel_link': 'left_F_turn_link',
    'left_R_turn_link': 'left_ulh_attach_link',
    'left_R_wheel_link': 'left_R_turn_link',
    'right_ulh_attach_link': 'right_ankle_roll_link',
    'right_F_turn_link': 'right_ulh_attach_link',
    'right_F_wheel_link': 'right_F_turn_link',
    'right_R_turn_link': 'right_ulh_attach_link',
    'right_R_wheel_link': 'right_R_turn_link',
}


def _parse_args() -> argparse.Namespace:
    package_share = Path(get_package_share_directory('wheel_g1_description'))
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--model',
        type=Path,
        default=package_share / 'mujoco' / 'wheel_g1.xml',
        help='MJCF model to validate',
    )
    parser.add_argument('--tolerance', type=float, default=1e-8)
    return parser.parse_args()


def _name(mujoco, model, object_type, object_id: int) -> str:
    value = mujoco.mj_id2name(model, object_type, object_id)
    return value if value is not None else f'<unnamed:{object_id}>'


def main() -> None:
    try:
        import mujoco
        import numpy as np
    except ImportError as exc:
        raise SystemExit(
            'This test requires the Python packages mujoco and numpy.'
        ) from exc

    args = _parse_args()
    model = mujoco.MjModel.from_xml_path(str(args.model))
    data = mujoco.MjData(model)

    topology_errors = []
    for child_name, expected_parent_name in EXPECTED_ULH_PARENTS.items():
        child_id = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_BODY, child_name
        )
        expected_parent_id = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_BODY, expected_parent_name
        )
        if child_id < 0 or expected_parent_id < 0:
            topology_errors.append(
                f'missing body: child={child_name}, parent={expected_parent_name}'
            )
            continue
        actual_parent_id = int(model.body_parentid[child_id])
        if actual_parent_id != expected_parent_id:
            actual_name = _name(
                mujoco, model, mujoco.mjtObj.mjOBJ_BODY, actual_parent_id
            )
            topology_errors.append(
                f'{child_name}: expected parent {expected_parent_name}, '
                f'got {actual_name}'
            )

    if topology_errors:
        raise AssertionError('\n'.join(topology_errors))

    tested_joints = []
    failed_joints = []
    movable_types = {
        int(mujoco.mjtJoint.mjJNT_HINGE),
        int(mujoco.mjtJoint.mjJNT_SLIDE),
    }

    for joint_id in range(model.njnt):
        if int(model.jnt_type[joint_id]) not in movable_types:
            continue

        joint_name = _name(
            mujoco, model, mujoco.mjtObj.mjOBJ_JOINT, joint_id
        )
        body_id = int(model.jnt_bodyid[joint_id])
        qpos_address = int(model.jnt_qposadr[joint_id])

        data.qpos[:] = model.qpos0
        mujoco.mj_forward(model, data)
        position_before = data.xpos[body_id].copy()
        rotation_before = data.xmat[body_id].copy()

        limited = bool(model.jnt_limited[joint_id])
        if limited:
            lower, upper = model.jnt_range[joint_id]
            baseline = min(max(0.0, lower), upper)
            delta = max(min(0.05, 0.25 * (upper - lower)), args.tolerance * 10)
            target = min(upper, baseline + delta)
            if abs(target - baseline) <= args.tolerance:
                target = max(lower, baseline - delta)
            data.qpos[qpos_address] = baseline
            mujoco.mj_forward(model, data)
            position_before = data.xpos[body_id].copy()
            rotation_before = data.xmat[body_id].copy()
        else:
            target = 0.05

        data.qpos[qpos_address] = target
        mujoco.mj_forward(model, data)
        change = max(
            float(np.linalg.norm(data.xpos[body_id] - position_before)),
            float(np.linalg.norm(data.xmat[body_id] - rotation_before)),
        )
        tested_joints.append(joint_name)
        if change <= args.tolerance:
            failed_joints.append(f'{joint_name} (change={change:.3e})')

    if failed_joints:
        raise AssertionError(
            'Forward kinematics did not move these joint bodies: '
            + ', '.join(failed_joints)
        )

    print(
        f'PASS: {model.nbody} bodies, {model.njnt} joints; '
        f'validated {len(EXPECTED_ULH_PARENTS)} ULH parent links and '
        f'kinematics for {len(tested_joints)} movable joints.'
    )


if __name__ == '__main__':
    main()
