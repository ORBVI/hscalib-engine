# SPDX-License-Identifier: MPL-2.0
"""FAST-Calib2 camera–LiDAR calibration (``scripts/fast_native.py``) from Python."""
import json
import sys
from pathlib import Path

from ._run import ENGINE, run

ADAPTER = ENGINE / 'scripts' / 'fast_native.py'
# rig_calib: 0 solved (and passed the quality limits, when the manifest gave any), 6 solved but a
# requested quality limit failed.
SOLVED = (0, 6)


def _tools(bin_dir=None, fast_calib=None, rig_calib=None, visualize=None):
    flags = []
    for flag, value in (('--bin-dir', bin_dir), ('--fast-calib', fast_calib),
                        ('--rig-calib', rig_calib), ('--visualize', visualize)):
        if value is not None:
            flags += [flag, value]
    return flags


def extract(workdir, *, export, camera_config, config, output, serial, timeout=None, **tools):
    """Extract one camera's board scene from a station B export (``hscalib-b-export-v1``).

    ``config`` is the FAST configuration (JSON): ``board``, ``lidar``, ``solver``,
    ``max_incidence_deg`` and, optional, ``thresholds`` (quality limits for the joint solve; also
    ``max_center_rms_m``, the single-scene centre fit limit, default 0.02 m) and ``T_imu_lidar``
    (4x4 LiDAR-to-IMU transform, metres). The optional keys are copied into ``scene.json`` for the
    joint solve. All paths must be inside ``workdir``. Tools: ``bin_dir`` or ``fast_calib`` /
    ``visualize`` paths.
    """
    run([sys.executable, ADAPTER, *_tools(**tools), '--mode', 'extract', '--input', export,
         '--output', output, '--serial', serial, '--camera-config', camera_config, '--config', config],
        cwd=workdir, timeout=timeout)
    return Path(output)


def solve(workdir, *, manifest, output, serial, timeout=None, **tools):
    """Joint camera–LiDAR solve over the extracted scenes listed in ``manifest``.

    Returns ``report`` (``report.json``: extrinsics, uncertainties, metrics, ``opencv_version``),
    its path, and ``passed``: whether the solve met the manifest's ``thresholds``, or ``None`` when
    the manifest has no ``thresholds`` (the metrics are then reported without a verdict and the
    caller judges them). With ``T_imu_lidar`` in the manifest the report also has ``T_cam0_imu``.
    Tools: ``bin_dir`` or ``rig_calib`` / ``visualize`` paths.
    """
    result = run([sys.executable, ADAPTER, *_tools(**tools), '--mode', 'solve', '--input', manifest,
                  '--output', output, '--serial', serial], accept=SOLVED, cwd=workdir, timeout=timeout)
    reports = sorted(Path(workdir, output).glob('*/report.json'))
    if len(reports) != 1:
        raise RuntimeError(f'rig_calib wrote {len(reports)} report.json files in {output}')
    report = json.loads(reports[0].read_text(encoding='utf-8'))
    passed = None if report.get('quality_gate') == 'not_requested' else result.returncode == 0
    return dict(passed=passed, report_path=reports[0], report=report)
