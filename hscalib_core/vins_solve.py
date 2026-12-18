# SPDX-License-Identifier: MPL-2.0
"""Kalibr stereo camera and IMU solve of one bag, with every Kalibr setting passed in.

The engine does not know products or directions. The caller passes one parameter set per bag
(``parameters`` checks it; ``examples/vins/`` has two sets for reference), and each solve
writes the set back next to its results.

Runs in the Kalibr Python environment (``scripts/kalibr_native.py``). ``kalibr`` is the
command prefix that runs one Kalibr CLI by name.
"""

import argparse
import copy
import json
import math
from pathlib import Path
import re
import subprocess
import time


# Camera models of kalibr_calibrate_cameras.
CAMERA_MODELS = ('pinhole-radtan', 'pinhole-equi', 'pinhole-fov', 'omni-none', 'omni-radtan',
                 'eucm-none', 'ds-none')
IMU_NOISE = ('accelerometer_noise_density', 'accelerometer_random_walk',
             'gyroscope_noise_density', 'gyroscope_random_walk')
SCHEMA = {
    'cameras': ('topics', 'models'),
    'board': ('columns', 'rows', 'square_mm'),
    'imu': ('topic', 'update_rate_hz', *IMU_NOISE),
    'camera_stage': ('bag_from_to', 'bag_freq'),
    'imu_stage': ('bag_from_to', 'bag_freq', 'timeoffset_padding_s', 'max_iterations'),
}


def _require(condition, message):
    if not condition:
        raise ValueError(message)


def _number(value, name, low=0.0, strict=True):
    _require(type(value) in (int, float) and math.isfinite(value)
             and (value > low if strict else value >= low), f'{name} 无效：{value!r}')
    return value


def _window(stage, name):
    span = stage['bag_from_to']
    if span is not None:
        _require(isinstance(span, list) and len(span) == 2, f'{name}.bag_from_to 须为 [开始, 结束] 秒或 null')
        _number(span[0], f'{name}.bag_from_to[0]', strict=False)
        _number(span[1], f'{name}.bag_from_to[1]', low=span[0])
    if stage['bag_freq'] is not None:
        _number(stage['bag_freq'], f'{name}.bag_freq')


def parameters(data):
    """Check one parameter set and return a copy. Every key is required; null turns a window off."""
    _require(isinstance(data, dict) and set(data) == set(SCHEMA),
             f'VINS 求解参数须含且仅含 {", ".join(SCHEMA)}')
    for group, keys in SCHEMA.items():
        _require(isinstance(data[group], dict) and set(data[group]) == set(keys),
                 f'VINS 求解参数 {group} 须含且仅含 {", ".join(keys)}')
    cameras = data['cameras']
    topics, models = cameras['topics'], cameras['models']
    _require(isinstance(topics, list) and len(topics) == 2 and len(set(topics)) == 2
             and all(isinstance(t, str) and t.startswith('/') for t in topics), 'cameras.topics 须为两个不同的话题')
    _require(isinstance(models, list) and len(models) == 2 and all(m in CAMERA_MODELS for m in models),
             'cameras.models 须为两个 Kalibr 相机模型：' + ', '.join(CAMERA_MODELS))
    board = data['board']
    _require(all(type(board[k]) is int and 2 <= board[k] <= 64 for k in ('columns', 'rows')), '棋盘内角点行列数超出范围')
    _number(board['square_mm'], 'board.square_mm')
    imu = data['imu']
    _require(isinstance(imu['topic'], str) and imu['topic'].startswith('/') and imu['topic'] not in topics,
             'imu.topic 无效')
    if imu['update_rate_hz'] != 'measured':
        _number(imu['update_rate_hz'], 'imu.update_rate_hz（正数或 "measured"）')
    for key in IMU_NOISE:
        _number(imu[key], 'imu.' + key)
    _window(data['camera_stage'], 'camera_stage')
    stage = data['imu_stage']
    _window(stage, 'imu_stage')
    _number(stage['timeoffset_padding_s'], 'imu_stage.timeoffset_padding_s', strict=False)
    _require(type(stage['max_iterations']) is int and 0 < stage['max_iterations'] <= 1000,
             'imu_stage.max_iterations 须为 1～1000 的整数')
    return copy.deepcopy(data)


def _flags(stage):
    flags = []
    if stage['bag_from_to'] is not None:
        flags += ['--bag-from-to', *(repr(float(x)) for x in stage['bag_from_to'])]
    if stage['bag_freq'] is not None:
        flags += ['--bag-freq', repr(float(stage['bag_freq']))]
    return flags


def files(bag):
    """Kalibr names its outputs after the bag; the engine adds its inputs and logs beside them."""
    stem = str(bag.with_suffix(''))
    return dict(target=Path(f'{stem}-target.yaml'), imu=Path(f'{stem}-imu-input.yaml'),
                camchain=Path(f'{stem}-camchain.yaml'), imucam=Path(f'{stem}-camchain-imucam.yaml'),
                results=Path(f'{stem}-results-imucam.txt'), log=lambda stage: Path(f'{stem}-{stage}.log'))


def commands(kalibr, bag, params):
    paths = files(bag)
    common = ['--bag', str(bag), '--target', str(paths['target']), '--dont-show-report']
    cameras = params['cameras']
    yield 'camera', [*kalibr, 'kalibr_calibrate_cameras', *common, '--topics', *cameras['topics'],
                     '--models', *cameras['models'], *_flags(params['camera_stage'])]
    stage = params['imu_stage']
    yield 'imucam', [*kalibr, 'kalibr_calibrate_imu_camera', *common, '--cams', str(paths['camchain']),
                     '--imu', str(paths['imu']), '--max-iter', str(stage['max_iterations']),
                     '--timeoffset-padding', repr(float(stage['timeoffset_padding_s'])), *_flags(stage)]


def imu_rate(stamps_ns):
    """Mean rate of the header stamps over the whole bag: (n - 1) / (last - first)."""
    stamps = sorted(stamps_ns)
    _require(len(stamps) > 1 and stamps[-1] > stamps[0], 'IMU 数据不足，无法实测频率')
    return (len(stamps) - 1) / ((stamps[-1] - stamps[0]) / 1e9)


def imu_stamps(bag, topic):
    from rosbags.rosbag1 import Reader
    from rosbags.typesys import Stores, get_typestore

    store = get_typestore(Stores.ROS1_NOETIC)
    with Reader(Path(bag)) as reader:
        connections = [c for c in reader.connections if c.topic == topic]
        _require(connections, f'bag 中没有 IMU 话题 {topic}')
        stamps = []
        for connection, _, raw in reader.messages(connections=connections):
            stamp = store.deserialize_ros1(raw, connection.msgtype).header.stamp
            stamps.append(stamp.sec * 1_000_000_000 + stamp.nanosec)
        return stamps


def optimization(log_text, results_text):
    """Iterations and objective from the IMU–camera log, mean reprojection error from the results file."""
    objective = re.findall(r'^\[([0-9.]+)\]: J: ([0-9.eE+-]+)', log_text, re.M)
    _require(objective, 'Kalibr 日志中没有优化过程')
    mean = {f'cam{i}': float(m) for i, m in
            re.findall(r'^Reprojection error \(cam(\d)\) \[px\]:\s+mean ([^,\s]+)', results_text, re.M)}
    _require(set(mean) == {'cam0', 'cam1'}, 'Kalibr 结果中没有重投影误差')
    return dict(iterations=int(float(objective[-1][0])), returncode=0, reprojection_mean_px=mean,
                initial_objective=float(objective[0][1]), final_objective=float(objective[-1][1]))


def solve_bag(kalibr, bag, params, on_stage=None):
    """Run both Kalibr stages on ``bag``; outputs go beside it. Returns the record for the results file."""
    import yaml

    params = parameters(params)
    paths = files(bag)
    board = params['board']
    spacing = board['square_mm'] / 1000
    paths['target'].write_text(yaml.safe_dump(dict(
        target_type='checkerboard', targetCols=board['columns'], targetRows=board['rows'],
        rowSpacingMeters=spacing, colSpacingMeters=spacing)))
    imu = params['imu']
    stamps = imu_stamps(bag, imu['topic'])
    measured = imu_rate(stamps)
    rate = measured if imu['update_rate_hz'] == 'measured' else imu['update_rate_hz']
    # Kalibr's IMU YAML keys (Kalibr's stream-name key comes first).
    noise = {'rostopic': imu['topic'], 'update_rate': rate, **{k: imu[k] for k in IMU_NOISE}}
    paths['imu'].write_text(yaml.safe_dump(noise))
    for stage, command in commands(kalibr, bag, params):
        if on_stage:
            on_stage(stage)
        with paths['log'](stage).open('wb') as log:
            subprocess.run(command, cwd=bag.parent, stdout=log, stderr=subprocess.STDOUT, check=True)
    stage = params['imu_stage']
    return dict(
        parameters=params, imu=noise,
        sampling=dict(interval_s=stage['bag_from_to'], image_selection_rate_hz=stage['bag_freq'],
                      imu_samples=len(stamps), measured_imu_rate_hz=measured, imu_rate_hz=rate),
        optimization=optimization(paths['log']('imucam').read_text(errors='replace'),
                                  paths['results'].read_text(errors='replace')),
        camchain_imucam=yaml.safe_load(paths['imucam'].read_text()))


def save(path, data):
    temporary = path.with_suffix('.json.tmp')
    temporary.write_text(json.dumps(data, allow_nan=False, indent=2) + '\n')
    temporary.replace(path)


def solve(source, kalibr, opencv_version=None):
    """Job step: solve every exported bag with its own parameter set (``parameters.solve``)."""
    request = json.loads(source.read_text())
    root = source.parent
    out = root / 'output'
    progress = root / 'solve-progress.json'
    sets = request['parameters']['solve']
    solves = []
    for exported in request['export_dependencies']:
        pair = exported['pair_id']
        # Kalibr writes its reports beside the bag. Keep the inputs untouched.
        bag = out / f'{pair}.bag'
        bag.symlink_to(root / 'inputs' / bag.name)

        def report(stage, pair=pair):
            state = json.loads(progress.read_text())
            state.update(vins_pair_id=pair, vins_stage=stage, updated_unix_ms=round(time.time() * 1000))
            save(progress, state)
            print(f'pair {pair}: {stage}', flush=True)

        try:
            solves.append(dict(pair_id=pair, **solve_bag(kalibr, bag, sets[str(pair)], report)))
        finally:
            bag.unlink()
    save(out / 'kalibr-results.json', dict(
        pairs=[s.pop('camchain_imucam') for s in solves], solves=solves,
        **({'opencv_version': opencv_version} if opencv_version else {})))


def main(argv, kalibr, opencv_version=None):
    """``kalibr_native.py --mode bag``: one bag, one parameter file, results in a new directory."""
    parser = argparse.ArgumentParser(prog='kalibr_native.py --mode bag')
    parser.add_argument('--bag', type=Path, required=True)
    parser.add_argument('--parameters', type=Path, required=True, help='JSON parameter set, see examples/vins/')
    parser.add_argument('--output', type=Path, required=True, help='new or empty directory')
    args = parser.parse_args(argv)
    params = parameters(json.loads(args.parameters.read_text()))
    bag = args.bag.resolve(strict=True)
    args.output.mkdir(parents=True, exist_ok=True)
    if any(args.output.iterdir()):
        parser.error(f'--output must be a new or empty directory: {args.output}')
    link = args.output.resolve() / bag.name
    link.symlink_to(bag)
    try:
        record = solve_bag(kalibr, link, params, lambda stage: print(stage, flush=True))
    finally:
        link.unlink()
    if opencv_version:
        record['opencv_version'] = opencv_version
    save(args.output / f'{bag.stem}-solve.json', record)
    return 0
