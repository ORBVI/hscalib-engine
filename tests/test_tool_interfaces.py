"""The Python interfaces pass explicit parameters to the algorithm tools and return their outputs."""
import json
import os
import stat
import sys
from pathlib import Path

import pytest

from hscalib_core import fast, kalibr, tscm
from hscalib_core._run import ToolError

EXAMPLES = Path(__file__).resolve().parents[1] / 'examples'
RING = json.loads((EXAMPLES / 'tscm/four-camera-ring.json').read_text(encoding='utf-8'))


def script(path, body):
    path.write_text(f'#!{sys.executable}\nimport json, sys\nfrom pathlib import Path\nargs = sys.argv[1:]\n{body}\n')
    path.chmod(path.stat().st_mode | stat.S_IXUSR)
    return path


def value(args, flag):
    return args[args.index(flag) + 1]


@pytest.mark.skipif(os.name == 'nt', reason='fake tools are POSIX scripts')
def test_tscm_passes_the_board_and_returns_the_report(tmp_path):
    tool = script(tmp_path / 'TSCM_Calib', '''
Path(args[args.index('--output') + 1]).parent.mkdir(parents=True, exist_ok=True)
Path(args[args.index('--output') + 1]).write_text('cam0: []\\n')
Path(args[args.index('--report') + 1]).write_text(json.dumps(dict(
    schema_version='tscm-report-v1', opencv_version='4.13.0', args=args)))
''')
    result = tscm.calibrate(tool, tmp_path / 'data', tmp_path / 'out', **RING, columns=11, rows=8, square_mm=50,
                            max_images=40)
    args = result['report']['args']
    assert value(args, '--cameras') == 'front,right,rear,left'
    assert value(args, '--pairs') == 'front:right,right:rear,rear:left,left:front'
    assert value(args, '--reference') == 'front'
    assert (value(args, '--target-cols'), value(args, '--target-rows'), value(args, '--square-size-mm')) == ('11', '8', '50.0')
    assert value(args, '--max-images') == '40' and value(args, '--dataset') == str(tmp_path / 'data')
    assert result['opencv_version'] == '4.13.0' and result['physical'] == tmp_path / 'out/tscm_physical.yaml'


@pytest.mark.skipif(os.name == 'nt', reason='fake tools are POSIX scripts')
def test_tscm_failure_raises_with_the_tool_output(tmp_path):
    tool = script(tmp_path / 'TSCM_Calib', 'print("Calibration failed: too few views"); sys.exit(9)')
    with pytest.raises(ToolError, match='too few views') as error:
        tscm.calibrate(tool, tmp_path, tmp_path / 'out', cameras=['a'], pairs=[], columns=11, rows=8, square_mm=50)
    assert error.value.returncode == 9


@pytest.mark.skipif(os.name == 'nt', reason='fake tools are POSIX scripts')
def test_tscm_layout_is_the_callers(tmp_path):
    tool = script(tmp_path / 'TSCM_Calib', '''
Path(args[args.index('--report') + 1]).parent.mkdir(parents=True, exist_ok=True)
Path(args[args.index('--report') + 1]).write_text(json.dumps(dict(args=args)))
''')
    three = tscm.calibrate(tool, tmp_path / 'd', tmp_path / 'o1', cameras=['a', 'b', 'c'], pairs=[('b', 'c'), ('a', 'b')],
                           reference='b', columns=9, rows=6, square_mm=30)['report']['args']
    assert (value(three, '--cameras'), value(three, '--pairs'), value(three, '--reference')) == ('a,b,c', 'b:c,a:b', 'b')
    one = tscm.calibrate(tool, tmp_path / 'd', tmp_path / 'o2', cameras=['solo'], pairs=[], columns=9, rows=6,
                         square_mm=30)['report']['args']
    assert '--pairs' not in one and '--reference' not in one
    for bad in (dict(cameras=['a,b'], pairs=[]), dict(cameras=['a', 'b'], pairs=[('a', 'x')]),
                dict(cameras=['a/b'], pairs=[]), dict(cameras=['a'], pairs=[], reference='z'), dict(cameras=[], pairs=[])):
        with pytest.raises(ValueError):
            tscm.calibrate(tool, tmp_path / 'd', tmp_path / 'o3', **bad, columns=9, rows=6, square_mm=30)


def test_examples_are_complete_layouts_and_rigid_transforms():
    assert RING['reference'] in RING['cameras'] and len(RING['pairs']) == len(RING['cameras']) == 4
    imu = json.loads((EXAMPLES / 'fast/mid360-lidar-imu.json').read_text(encoding='utf-8'))['T_imu_lidar']
    assert [row[:3] for row in imu[:3]] == [[1, 0, 0], [0, 1, 0], [0, 0, 1]] and imu[3] == [0, 0, 0, 1]
    limits = json.loads((EXAMPLES / 'fast/quality-limits.json').read_text(encoding='utf-8'))['thresholds']
    assert set(limits) == {'max_rotation_sigma_deg', 'max_translation_sigma_m', 'max_reprojection_rms_px',
                           'max_center_rms_m', 'max_plane_rms_m', 'max_leave_one_out_rotation_deg',
                           'max_leave_one_out_translation_m', 'min_scenes'}


@pytest.mark.skipif(os.name == 'nt', reason='fake tools are POSIX scripts')
@pytest.mark.parametrize('code, gate, passed', [(0, 'applied', True), (6, 'applied', False), (0, 'not_requested', None)])
def test_fast_solve_reports_whether_rig_calib_limits_passed(tmp_path, code, gate, passed):
    (tmp_path / 'bin').mkdir()
    script(tmp_path / 'bin/rig_calib', f'''
out = Path(args[args.index('--output') + 1]) / args[args.index('--serial') + 1]
out.mkdir(parents=True, exist_ok=True)
(out / 'report.json').write_text(json.dumps(dict(opencv_version='4.6.0', rms=0.4, quality_gate='{gate}')))
sys.exit({code})
''')
    script(tmp_path / 'bin/fast_visualize', 'Path(args[2]).mkdir(parents=True, exist_ok=True)')
    (tmp_path / 'manifest.json').write_text('{}')
    result = fast.solve(tmp_path, manifest='manifest.json', output='out', serial='SN1', bin_dir=tmp_path / 'bin')
    assert result['passed'] is passed
    assert result['report'] == dict(opencv_version='4.6.0', rms=0.4, quality_gate=gate)
    assert (tmp_path / 'out/visualization').is_dir()


@pytest.mark.skipif(os.name == 'nt', reason='fake tools are POSIX scripts')
def test_fast_solve_other_exit_codes_are_errors(tmp_path):
    (tmp_path / 'bin').mkdir()
    script(tmp_path / 'bin/rig_calib', 'sys.exit(3)')
    script(tmp_path / 'bin/fast_visualize', '')
    with pytest.raises(ToolError) as error:
        fast.solve(tmp_path, manifest='m.json', output='out', serial='SN1', bin_dir=tmp_path / 'bin')
    assert error.value.returncode == 3


def test_kalibr_interface_runs_the_bag_mode(tmp_path, monkeypatch):
    calls = []

    def fake(command, **_):
        calls.append(command)
        output = Path(command[command.index('--output') + 1])
        output.mkdir(parents=True, exist_ok=True)
        params = json.loads(Path(command[command.index('--parameters') + 1]).read_text())
        (output / '0-solve.json').write_text(json.dumps(dict(parameters=params)))

    monkeypatch.setattr(kalibr, 'run', fake)
    record = kalibr.solve_bag('py', '/site', tmp_path / '0.bag', {'imu': 1}, tmp_path / 'out')
    assert record == dict(parameters={'imu': 1})
    assert calls[0][:6] == ['py', kalibr.ADAPTER, '--kalibr-prefix', '/site', '--mode', 'bag']
    assert kalibr.run_prefix('py', '/site') == ['py', str(kalibr.ADAPTER), '--kalibr-prefix', '/site', '--run']
