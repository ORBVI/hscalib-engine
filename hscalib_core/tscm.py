# SPDX-License-Identifier: MPL-2.0
"""TSCM multi-fisheye calibration (``algorithms/tscm``, tool ``TSCM_Calib``) from Python."""
import json
from pathlib import Path

from ._run import run


def calibrate(executable, dataset, output, *, columns, rows, square_mm, max_images=None, timeout=None):
    """Calibrate the four-camera rig of ``dataset`` (``frames/<role>/``) into ``output``.

    The board is passed explicitly: ``columns`` × ``rows`` inner corners, square size in mm.
    Returns ``physical`` (``tscm_physical.yaml``), ``report`` (``tscm-report-v1``: detections,
    common observations, reprojection errors) and ``opencv_version``. Raises ``ToolError`` on a
    non-zero exit (2 invalid arguments, 9 calibration failed).
    """
    output = Path(output)
    physical, report = output / 'tscm_physical.yaml', output / 'tscm_report.json'
    command = [executable, '--dataset', dataset, '--output', physical, '--report', report,
               '--target-cols', int(columns), '--target-rows', int(rows), '--square-size-mm', float(square_mm)]
    if max_images is not None:
        command += ['--max-images', int(max_images)]
    run(command, timeout=timeout)
    data = json.loads(report.read_text(encoding='utf-8'))
    return dict(physical=physical, report=data, opencv_version=data.get('opencv_version'))
