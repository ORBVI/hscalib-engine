# SPDX-License-Identifier: MPL-2.0
"""Calibration algorithms of hscalib-engine, called from Python.

Each module runs one algorithm's command-line tool on input files with explicit parameters
and returns its result files, quality metrics and the OpenCV version the tool used:

* ``tscm``: TSCM multi-fisheye intrinsics and extrinsics (``TSCM_Calib``).
* ``fast``: FAST-Calib2 camera–LiDAR scene extraction and joint solve (``scripts/fast_native.py``).
* ``kalibr``: Kalibr stereo camera + IMU solve of one bag (``scripts/kalibr_native.py --mode bag``).

``vins_solve`` (the Kalibr parameter set and solve) and ``vins_bag`` (dataset directory to ROS1
bag) run inside the Kalibr Python environment. The engine never opens a device and has no
product, station or job logic; callers decide parameters and pass/fail limits.
Python 3.10+; the modules here need only the standard library.
"""
