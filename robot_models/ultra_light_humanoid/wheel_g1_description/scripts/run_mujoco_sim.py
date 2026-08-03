#!/usr/bin/env python3
"""Load wheel_g1.xml in MuJoCo and simulate until interrupted."""

from __future__ import annotations

import argparse
import time
from pathlib import Path

from ament_index_python.packages import get_package_share_directory


def _parse_args() -> argparse.Namespace:
    package_share = Path(get_package_share_directory('wheel_g1_description'))
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--model',
        type=Path,
        default=package_share / 'mujoco' / 'wheel_g1.xml',
        help='MJCF model to load',
    )
    parser.add_argument(
        '--realtime-factor',
        type=float,
        default=1.0,
        help='Simulation speed relative to wall time (default: 1.0)',
    )
    return parser.parse_args()


def main() -> None:
    try:
        import mujoco
        import mujoco.viewer
    except ImportError as exc:
        raise SystemExit(
            'This runner requires the Python package mujoco with viewer support.'
        ) from exc

    args = _parse_args()
    if args.realtime_factor <= 0.0:
        raise SystemExit('--realtime-factor must be greater than zero')
    if not args.model.is_file():
        raise SystemExit(f'MuJoCo model does not exist: {args.model}')

    model = mujoco.MjModel.from_xml_path(str(args.model))
    data = mujoco.MjData(model)
    frame_period = model.opt.timestep / args.realtime_factor

    print(
        f'Loaded {args.model} ({model.nbody} bodies, {model.njnt} joints).\n'
        'Simulation is running; close the viewer or press Ctrl+C to stop.'
    )

    try:
        with mujoco.viewer.launch_passive(model, data) as viewer:
            while viewer.is_running():
                step_start = time.perf_counter()
                mujoco.mj_step(model, data)
                viewer.sync()
                remaining = frame_period - (time.perf_counter() - step_start)
                if remaining > 0.0:
                    time.sleep(remaining)
    except KeyboardInterrupt:
        pass

    print('MuJoCo simulation stopped.')


if __name__ == '__main__':
    main()
