"""The VINS solve takes every Kalibr setting from the caller and records it with the results."""
import copy
import json
from pathlib import Path

import pytest

from hscalib_core import vins_solve

ROOT = Path(__file__).resolve().parent.parent
EXAMPLES = ROOT / 'examples' / 'vins'
FOUR = json.loads((EXAMPLES / '4vl-four-directions.json').read_text())
LITE = json.loads((EXAMPLES / 'lite-front-right-historical.json').read_text())


def flag(command, name, count=1):
    index = command.index(name)
    return command[index + 1:index + 1 + count]


def test_examples_are_valid_parameter_sets():
    for path in EXAMPLES.glob('*.json'):
        assert vins_solve.parameters(json.loads(path.read_text()))


def test_four_direction_example_gives_the_former_4vl_flags(tmp_path):
    stages = dict(vins_solve.commands(['py', 'kalibr_native.py', '--run'], tmp_path / '2.bag', FOUR))
    camera, imucam = stages['camera'], stages['imucam']
    assert camera[:4] == ['py', 'kalibr_native.py', '--run', 'kalibr_calibrate_cameras']
    assert flag(camera, '--topics', 2) == ['/stereo/left', '/stereo/right']
    assert flag(camera, '--models', 2) == ['pinhole-radtan', 'pinhole-radtan']
    assert flag(camera, '--target') == [str(tmp_path / '2-target.yaml')]
    assert imucam[3] == 'kalibr_calibrate_imu_camera'
    assert flag(imucam, '--cams') == [str(tmp_path / '2-camchain.yaml')]
    assert flag(imucam, '--imu') == [str(tmp_path / '2-imu-input.yaml')]
    assert flag(imucam, '--max-iter') == ['30']
    assert flag(imucam, '--timeoffset-padding') == ['0.08']
    for command in (camera, imucam):
        assert '--dont-show-report' in command
        assert '--bag-from-to' not in command and '--bag-freq' not in command


def test_historical_lite_example_gives_the_historical_flags(tmp_path):
    stages = dict(vins_solve.commands(['kalibr'], tmp_path / '0.bag', LITE))
    camera, imucam = stages['camera'], stages['imucam']
    assert '--bag-from-to' not in camera and '--bag-freq' not in camera
    assert flag(imucam, '--bag-from-to', 2) == ['32.664', '128.664']
    assert flag(imucam, '--bag-freq') == ['15.0']
    assert flag(imucam, '--timeoffset-padding') == ['0.03']
    assert flag(imucam, '--max-iter') == ['30']


def test_camera_stage_window_and_other_topics_and_models_are_passed(tmp_path):
    params = copy.deepcopy(FOUR)
    params['cameras'] = dict(topics=['/a/image', '/b/image'], models=['pinhole-equi', 'omni-radtan'])
    params['camera_stage'] = dict(bag_from_to=[1, 20.5], bag_freq=4)
    camera = dict(vins_solve.commands(['kalibr'], tmp_path / 'x.bag', params))['camera']
    assert flag(camera, '--topics', 2) == ['/a/image', '/b/image']
    assert flag(camera, '--models', 2) == ['pinhole-equi', 'omni-radtan']
    assert flag(camera, '--bag-from-to', 2) == ['1.0', '20.5'] and flag(camera, '--bag-freq') == ['4.0']


def test_camera_views_keep_bag_order_unless_shuffle_is_asked_for(tmp_path):
    def camera(**stage):
        params = copy.deepcopy(LITE)
        params['camera_stage'] = dict(bag_from_to=None, bag_freq=None, **stage)
        return dict(vins_solve.commands(['kalibr'], tmp_path / 'x.bag', params))['camera']

    # Left out, shuffle is off and no seed is passed; the parameters record both.
    assert '--no-shuffle' in camera() and '--python-seed' not in camera()
    assert vins_solve.parameters(dict(LITE, camera_stage=dict(bag_from_to=None, bag_freq=None)))['camera_stage'] == \
        dict(bag_from_to=None, bag_freq=None, shuffle=False, seed=None)
    shuffled = camera(shuffle=True, seed=7)
    assert '--no-shuffle' not in shuffled and flag(shuffled, '--python-seed') == ['7']
    assert '--no-shuffle' not in camera(shuffle=True)
    # The IMU stage has no random order to fix.
    imucam = dict(vins_solve.commands(['kalibr'], tmp_path / 'x.bag', LITE))['imucam']
    assert '--no-shuffle' not in imucam and '--python-seed' not in imucam


@pytest.mark.parametrize('change, message', [
    (lambda p: p.pop('imu_stage'), '须含且仅含'),
    (lambda p: p['imu_stage'].pop('timeoffset_padding_s'), 'imu_stage'),
    (lambda p: p['imu'].update(extra=1), 'imu'),
    (lambda p: p['imu'].update(update_rate_hz='nominal'), 'update_rate_hz'),
    (lambda p: p['imu'].update(gyroscope_noise_density=0), 'gyroscope_noise_density'),
    (lambda p: p['imu'].update(topic='/stereo/left'), 'imu.topic'),
    (lambda p: p['imu_stage'].update(bag_from_to=[50, 40]), 'bag_from_to'),
    (lambda p: p['imu_stage'].update(bag_from_to=[-1, 40]), 'bag_from_to'),
    (lambda p: p['imu_stage'].update(bag_freq=0), 'bag_freq'),
    (lambda p: p['imu_stage'].update(max_iterations=True), 'max_iterations'),
    (lambda p: p['cameras'].update(topics=['/x', '/x']), 'topics'),
    (lambda p: p['cameras'].update(models=['pinhole-radtan', 'kb4']), 'models'),
    (lambda p: p['board'].update(columns=1), '棋盘'),
    (lambda p: p['camera_stage'].update(shuffle=1), 'shuffle'),
    (lambda p: p['camera_stage'].update(seed=-1), 'seed'),
    (lambda p: p['camera_stage'].update(seed=2**32), 'seed'),
    (lambda p: p['camera_stage'].update(seed=1.5), 'seed'),
    (lambda p: p['camera_stage'].update(order='bag'), 'camera_stage'),
])
def test_parameters_are_complete_and_checked(change, message):
    params = copy.deepcopy(LITE)
    change(params)
    with pytest.raises(ValueError, match=message):
        vins_solve.parameters(params)


def test_measured_imu_rate_is_samples_over_the_header_span():
    # 106860 samples over 133.8 s: the measured rate of the historical front-right job (798.4636 Hz).
    stamps = [round(i * 1e9 / 798.4636037087291) + 1_700_000_000_000_000_000 for i in range(106860)]
    assert vins_solve.imu_rate(reversed(stamps)) == pytest.approx(798.4636037087291, rel=1e-9)
    with pytest.raises(ValueError):
        vins_solve.imu_rate([5])


def test_optimization_summary_is_read_from_kalibr_output():
    log = ('Initializing\n[0.0]: J: 271040\n[1]: J: 11255.2, dJ: 259785, deltaX: 0.28\n'
           '[10]: J: 994.944, dJ: 0.005, deltaX: 0.0027\n')
    results = ('Reprojection error (cam0) [px]:     mean 0.1267, median 0.1, std: 0.08\n'
               'Reprojection error (cam1) [px]:     mean 0.1304, median 0.1, std: 0.08\n')
    assert vins_solve.optimization(log, results) == dict(
        iterations=10, returncode=0, reprojection_mean_px=dict(cam0=0.1267, cam1=0.1304),
        initial_objective=271040.0, final_objective=994.944)
