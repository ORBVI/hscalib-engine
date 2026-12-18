#!/usr/bin/env python3
# SPDX-License-Identifier: MPL-2.0
"""Run Kalibr from the ROS-free build: one Kalibr CLI, or the stereo + IMU solve of one bag.

Run it with the Python interpreter of the Kalibr environment (NumPy < 2, OpenCV, PyYAML,
matplotlib, python-igraph, ``rosbags``) and point ``--kalibr-prefix`` at the ``site-packages``
directory of the Kalibr install (``algorithms/kalibr``, ``cmake --install``)::

    kalibr_native.py --kalibr-prefix <site-packages> --mode bag \
        --bag <bag> --parameters <params.json> --output <new dir>

solves one bag with two cameras and an IMU; the parameter set is described in
``hscalib_core/vins_solve.py`` and ``examples/vins/``. ``--run <kalibr CLI> ...`` executes
one unmodified Kalibr CLI from ``algorithms/kalibr/aslam_offline_calibration/kalibr/python``;
callers that orchestrate their own steps use it as the Kalibr command prefix.
"""

from __future__ import annotations

import argparse
import json
import os
import runpy
import sys
import types
from pathlib import Path

ENGINE = Path(__file__).resolve().parent.parent
KALIBR_SCRIPTS = ENGINE / "algorithms" / "kalibr" / "aslam_offline_calibration" / "kalibr" / "python"
CLIS = ("kalibr_calibrate_cameras", "kalibr_calibrate_imu_camera")


def _prepare_kalibr(prefix: str) -> None:
    sys.path.insert(0, prefix)
    os.environ.setdefault("MPLBACKEND", "Agg")
    # sm.PlotCollection is the wxPython report window; it is only shown without
    # --dont-show-report.  Replace it so wxPython is not a dependency.
    plots = types.ModuleType("sm.PlotCollection")

    class PlotCollection:
        def __init__(self, *args, **kwargs):
            self.figureList = {}

        def add_figure(self, name, fig):
            self.figureList[name] = fig

        def delete_figure(self, name):
            self.figureList.pop(name, None)

        def show(self):
            pass

    plots.PlotCollection = PlotCollection
    sys.modules["sm.PlotCollection"] = plots
    import sm

    sm.PlotCollection = plots
    # Kalibr's corner extraction pool relies on fork() (its detectors cannot be
    # pickled for spawn).  fork() is only safe on Linux: macOS system frameworks
    # may abort in a forked child and Windows has no fork.  Elsewhere extract
    # serially; KALIBR_EXTRACT=fork|serial overrides.
    import multiprocessing
    import platform

    import kalibr_common as kc
    import kalibr_common.TargetExtractor as extractor

    default = "fork" if platform.system() == "Linux" else "serial"
    mode = os.environ.get("KALIBR_EXTRACT", default)
    if mode not in ("fork", "serial") or (mode == "fork" and "fork" not in multiprocessing.get_all_start_methods()):
        raise SystemExit(f"KALIBR_EXTRACT must be fork (where available) or serial, not {mode!r}")
    if mode == "fork":
        multiprocessing.set_start_method("fork", force=True)
    else:
        original = extractor.extractCornersFromDataset

        def serial(dataset, detector, multithreading=False, numProcesses=None, clearImages=True, noTransformation=False):
            return original(dataset, detector, False, numProcesses, clearImages, noTransformation)

        extractor.extractCornersFromDataset = serial
        kc.extractCornersFromDataset = serial


def run_cli(prefix: str, script: str, arguments: list[str], seed: int | None = None) -> None:
    if script not in CLIS:
        raise SystemExit(f"unsupported Kalibr CLI {script}; expected one of {', '.join(CLIS)}")
    _prepare_kalibr(prefix)
    if seed is not None:
        import random

        import numpy

        random.seed(seed)
        numpy.random.seed(seed)
    scripts = Path(os.environ.get("KALIBR_SCRIPTS") or KALIBR_SCRIPTS)
    sys.argv = [script, *arguments]
    runpy.run_path(str(scripts / script), run_name="__main__")


def main(argv: list[str] | None = None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0], allow_abbrev=False)
    parser.add_argument("--kalibr-prefix", default=os.environ.get("KALIBR_PREFIX"),
                        help="site-packages directory of the Kalibr install (or KALIBR_PREFIX)")
    parser.add_argument("--mode", choices=("bag",))
    parser.add_argument("--run", metavar="CLI", help="run one Kalibr CLI with the remaining arguments")
    parser.add_argument("--python-seed", type=int, metavar="N",
                        help="with --run: seed Python's and NumPy's random generators before the CLI starts")
    args, rest = parser.parse_known_args(argv)
    if not args.kalibr_prefix or not Path(args.kalibr_prefix).is_dir():
        parser.error("--kalibr-prefix must name the Kalibr install's site-packages directory")
    if args.run:
        run_cli(args.kalibr_prefix, args.run, rest, args.python_seed)
        return 0
    sys.path.insert(0, str(ENGINE))
    info = Path(args.kalibr_prefix) / "kalibr_build_info.json"
    opencv = json.loads(info.read_text(encoding="utf-8")).get("opencv_version") if info.is_file() else None
    kalibr = [sys.executable, str(Path(__file__).resolve()), "--kalibr-prefix",
              str(Path(args.kalibr_prefix).resolve()), "--run"]
    if args.mode != "bag":
        parser.error("--mode bag or --run CLI is required")
    from hscalib_core.vins_solve import main as solve_one_bag

    return solve_one_bag(rest, kalibr, opencv_version=opencv)


if __name__ == "__main__":
    raise SystemExit(main())
