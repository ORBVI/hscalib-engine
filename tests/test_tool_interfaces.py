"""The Python interfaces pass explicit parameters to the algorithm tools and return their outputs."""
import json
import os
import stat
import sys
from pathlib import Path

import pytest

from hscalib_core import fast, kalibr, tscm
from hscalib_core._run import ToolError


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
    result = tscm.calibrate(tool, tmp_path / 'data', tmp_path / 'out', columns=11, rows=8, square_mm=50, max_images=40)
    args = result['report']['args']
    assert (value(args, '--target-cols'), value(args, '--target-rows'), value(args, '--square-size-mm')) == ('11', '8', '50.0')
    assert value(args, '--max-images') == '40' and value(args, '--dataset') == str(tmp_path / 'data')
    assert result['opencv_version'] == '4.13.0' and result['physical'] == tmp_path / 'out/tscm_physical.yaml'


@pytest.mark.skipif(os.name == 'nt', reason='fake tools are POSIX scripts')
def test_tscm_failure_raises_with_the_tool_output(tmp_path):
    tool = script(tmp_path / 'TSCM_Calib', 'print("Calibration failed: too few views"); sys.exit(9)')
    with pytest.raises(ToolError, match='too few views') as error:
        tscm.calibrate(tool, tmp_path, tmp_path / 'out', columns=11, rows=8, square_mm=50)
    assert error.value.returncode == 9


@pytest.mark.skipif(os.name == 'nt', reason='fake tools are POSIX scripts')
@pytest.mark.parametrize('code, passed', [(0, True), (6, False)])
def test_fast_solve_reports_whether_rig_calib_limits_passed(tmp_path, code, passed):
    (tmp_path / 'bin').mkdir()
    script(tmp_path / 'bin/rig_calib', f'''
out = Path(args[args.index('--output') + 1]) / args[args.index('--serial') + 1]
out.mkdir(parents=True, exist_ok=True)
(out / 'report.json').write_text(json.dumps(dict(opencv_version='4.6.0', rms=0.4)))
sys.exit({code})
''')
    script(tmp_path / 'bin/fast_visualize', 'Path(args[2]).mkdir(parents=True, exist_ok=True)')
    (tmp_path / 'manifest.json').write_text('{}')
    result = fast.solve(tmp_path, manifest='manifest.json', output='out', serial='SN1', bin_dir=tmp_path / 'bin')
    assert result['passed'] is passed and result['report'] == dict(opencv_version='4.6.0', rms=0.4)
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
