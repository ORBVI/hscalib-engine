# SPDX-License-Identifier: MPL-2.0
"""TSCM multi-fisheye calibration (``algorithms/tscm``, tool ``TSCM_Calib``) from Python."""
import json
from pathlib import Path

from ._run import run


def _names(cameras, pairs, reference):
    cameras = [str(name) for name in cameras]
    if not cameras or any(not name or set(name) & set('/\\,:') for name in cameras):
        raise ValueError('cameras: one or more directory names without "/", "\\", "," or ":"')
    pairs = [tuple(str(end) for end in pair) for pair in pairs]
    if any(len(pair) != 2 or not set(pair) <= set(cameras) for pair in pairs):
        raise ValueError('pairs: two camera names each, both in cameras')
    if reference is not None and str(reference) not in cameras:
        raise ValueError('reference: one of the camera names')
    return cameras, pairs


def calibrate(executable, dataset, output, *, cameras, pairs, reference=None, columns, rows, square_mm,
              max_images=None, timeout=None):
    """Calibrate the cameras of ``dataset`` (``frames/<camera>/`` images) into ``output``.

    The layout is the caller's: ``cameras`` are the image directory names, in output index
    order; ``pairs`` the pairs of camera names that see the board in common frames (they must
    connect every camera to the reference; required with more than one camera); ``reference``
    the camera whose frame is the rig frame (default: the first camera). The board is passed
    explicitly: ``columns`` × ``rows`` inner corners, square size in mm. ``examples/tscm/`` has a
    four-camera ring layout.

    Returns ``physical`` (``tscm_physical.yaml``), ``report`` (``tscm-report-v1``: cameras,
    reference camera, detections, common observations per pair, reprojection errors) and
    ``opencv_version``. Raises ``ToolError`` on a non-zero exit (2 invalid arguments, 9
    calibration failed).
    """
    cameras, pairs = _names(cameras, pairs, reference)
    output = Path(output)
    physical, report = output / 'tscm_physical.yaml', output / 'tscm_report.json'
    command = [executable, '--dataset', dataset, '--output', physical, '--report', report,
               '--cameras', ','.join(cameras), '--target-cols', int(columns), '--target-rows', int(rows),
               '--square-size-mm', float(square_mm)]
    if pairs:
        command += ['--pairs', ','.join(f'{a}:{b}' for a, b in pairs)]
    if reference is not None:
        command += ['--reference', str(reference)]
    if max_images is not None:
        command += ['--max-images', int(max_images)]
    run(command, timeout=timeout)
    data = json.loads(report.read_text(encoding='utf-8'))
    return dict(physical=physical, report=data, opencv_version=data.get('opencv_version'))
