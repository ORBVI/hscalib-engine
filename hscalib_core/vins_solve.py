# SPDX-License-Identifier: MPL-2.0
"""Four-direction 4VL Kalibr orchestration with the ROS-free Kalibr build.

Runs in the Kalibr Python environment (``scripts/kalibr_native.py --mode solve``).
``kalibr`` is the command prefix that runs one Kalibr CLI by name; the CLI flags
are the production flags of the former ROS1 container.
"""

import argparse
import json
from pathlib import Path
import subprocess
import time


def save(path, data):
    temporary = path.with_suffix('.json.tmp')
    temporary.write_text(json.dumps(data, allow_nan=False, indent=2) + '\n')
    temporary.replace(path)


def commands(kalibr, bag, imu, iterations):
    common = ['--bag', str(bag), '--target', str(bag.parent / 'target.yaml'), '--dont-show-report']
    yield 'camera', [
        *kalibr, 'kalibr_calibrate_cameras', *common,
        '--topics', '/stereo/left', '/stereo/right', '--models', 'pinhole-radtan', 'pinhole-radtan',
    ]
    # At 20 Hz the initial IMU correlation can be off by a frame (~50 ms).
    # Allow that correction plus Kalibr's usual 30 ms, keeping time estimation on.
    yield 'imucam', [
        *kalibr, 'kalibr_calibrate_imu_camera', *common,
        '--cams', str(bag.with_name(bag.stem + '-camchain.yaml')), '--imu', str(imu),
        '--max-iter', str(iterations), '--timeoffset-padding', '0.08',
    ]


def solve(source, kalibr, opencv_version=None):
    import yaml

    params = json.loads(source.read_text())['parameters']
    if params.get('solve_profile'):
        raise ValueError(f"VINS 求解配置 {params['solve_profile']} 没有原生实现")
    root = source.parent
    out = root / 'output'
    board = params['board']
    spacing = board['square_mm'] / 1000
    target = dict(target_type='checkerboard', targetCols=board['columns'], targetRows=board['rows'],
                  rowSpacingMeters=spacing, colSpacingMeters=spacing)
    (out / 'target.yaml').write_text(yaml.safe_dump(target))
    imu = root / 'inputs/imu.yaml'
    noise = yaml.safe_load(imu.read_text())
    if noise.get('rostopic') != '/timesync/imu/data' or not noise.get('update_rate', 0) > 0:
        raise ValueError('IMU YAML topic/rate mismatch')
    progress = root / 'solve-progress.json'
    results = []
    for pair in range(4):
        # Kalibr writes its reports beside the bag. Keep the inputs untouched.
        bag = out / f'{pair}.bag'
        bag.symlink_to(root / 'inputs' / bag.name)
        try:
            for stage, command in commands(kalibr, bag, imu, params['max_iterations']):
                state = json.loads(progress.read_text())
                state.update(vins_pair_id=pair, vins_stage=stage, updated_unix_ms=round(time.time() * 1000))
                save(progress, state)
                print(f'pair {pair}: {stage}', flush=True)
                with (out / f'{pair}-{stage}.log').open('wb') as log:
                    subprocess.run(command, cwd=out, stdout=log, stderr=subprocess.STDOUT, check=True)
            results.append(yaml.safe_load((out / f'{pair}-camchain-imucam.yaml').read_text()))
        finally:
            bag.unlink()
    save(out / 'kalibr-results.json', dict(pairs=results, imu=noise,
                                           **({'opencv_version': opencv_version} if opencv_version else {})))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--mode', choices=['solve'], required=True)
    parser.add_argument('--job-input', type=Path, required=True)
    parser.add_argument('--kalibr', nargs='+', required=True, help='command prefix that runs a Kalibr CLI by name')
    args = parser.parse_args()
    solve(args.job_input, args.kalibr)
