# hscalib-engine

Calibration algorithms, built and run without ROS or containers:

- **TSCM**: intrinsics (Triple Sphere fisheye model) and extrinsics of a rig of one to sixteen
  fisheye cameras from synchronized checkerboard images, implemented from the OmniVidar paper
  ([design](algorithms/tscm/docs/DESIGN.md)).
- **FAST-Calib2**: camera–LiDAR scene extraction and joint extrinsic solve.
- **Kalibr**: stereo camera calibration and camera–IMU calibration of one recording.

The engine is a library of algorithms. It works on files with explicit parameters and reports
results and quality metrics; it never opens a device and has no product models, camera layouts,
sensor mounting values, stations, job queue, sample selection or pass/fail policy. Settings that
belong to a product (which cameras and how they overlap, a LiDAR's IMU offset, quality limits) are
parameters; `examples/` has reference values. Callers such as ORBVI Studio
(`native/orbvi-calibration/engine`, git submodule) decide which data to use, which parameters to
pass and whether a result is good enough.

## Contents

| Path | Purpose |
| --- | --- |
| `algorithms/tscm/` | TSCM library and `TSCM_Calib` tool ([README](algorithms/tscm/README.md)) |
| `algorithms/fast_calib/` | FAST-Calib2: `fast_calib`, `rig_calib`, `fast_visualize` |
| `algorithms/kalibr/` | Kalibr, ROS-free build ([rosfree/README.md](algorithms/kalibr/rosfree/README.md)) |
| `scripts/fast_native.py` | FAST-Calib2 adapter: reads the `hscalib-b-export-v1` LiDAR/camera export, runs extraction or the joint solve (standard library only) |
| `scripts/kalibr_native.py` | Runs one Kalibr CLI (`--run`), or the stereo + IMU solve of one bag (`--mode bag`) |
| `scripts/inspect_mcap_crc.py` | Read-only MCAP chunk CRC diagnosis |
| `hscalib_core/` | Python interfaces: `tscm`, `fast`, `kalibr`; `vins_solve` (Kalibr parameter set and solve) and `vins_bag` (dataset directory → ROS1 bag) |
| `examples/vins/` | Reference Kalibr parameter sets (the engine has no built-in set) |
| `examples/tscm/` | A four-camera ring layout for TSCM |
| `examples/fast/` | A LiDAR-to-IMU transform (Livox MID-360 nominal) and a full set of joint-solve quality limits |
| `tools/` | `check_no_ros.py`, `check_public.py` (run in CI) |

Nothing here builds against or runs ROS: no catkin, no ROS package or message dependency, no ROS
image. `tools/check_no_ros.py` enforces this in CI. ROS1 bag *files* are written and read by the
pure-Python `rosbags` package.

The algorithm directories are source snapshots; see [algorithms/UPSTREAM.md](algorithms/UPSTREAM.md)
for their origin, the changes made on import and their licenses.

## Interfaces

Each algorithm has a command-line tool and a thin Python function around it (`hscalib_core`,
standard library only, Python 3.10+). Inputs are files and explicit parameters; outputs are result
files, metrics and the OpenCV version used.

| Python | Tool | Inputs | Outputs |
| --- | --- | --- | --- |
| `tscm.calibrate(executable, dataset, output, cameras=, pairs=, reference=, columns=, rows=, square_mm=, max_images=)` | `TSCM_Calib` | `frames/<camera>/` images of the given cameras; which camera pairs see the board together; the reference camera (rig frame) | `tscm_physical.yaml` (`tscm-physical-v3`), `tscm_report.json` (`tscm-report-v1`: cameras, reference, detections, common observations per pair, reprojection errors, `opencv_version`) |
| `fast.extract(workdir, export=, camera_config=, config=, output=, serial=, …tools)` | `fast_native.py --mode extract` | `hscalib-b-export-v1` export, camera YAML, FAST configuration (board, LiDAR, solver; optional `thresholds` and `T_imu_lidar`) | scene files of one camera |
| `fast.solve(workdir, manifest=, output=, serial=, …tools)` | `fast_native.py --mode solve` | manifest of extracted scenes (optional `thresholds`, `T_imu_lidar`) | `report.json` (extrinsics, uncertainties, metrics, `opencv_version`; `T_cam0_imu` with `T_imu_lidar`); `passed`: the manifest's limits met (exit 0) or not (exit 6), `None` without limits |
| `kalibr.solve_bag(python, kalibr_prefix, bag, parameters, output)` | `kalibr_native.py --mode bag` | ROS1 bag with two image topics and an IMU topic; parameter set | Kalibr outputs and `<bag>-solve.json` (parameters, IMU rate used and measured, sampling, optimization summary, `camchain_imucam`, `opencv_version`) |
| `vins_bag.write_bag(dataset, bag, topics, frame_ids, image_size)` | (Kalibr environment) | `timed-images.jsonl`, images, `imu.jsonl` | ROS1 bag, read back and checked |

A failing tool raises `hscalib_core._run.ToolError` with its exit code and the end of its output.

### Product settings are parameters

- **TSCM camera layout.** `--cameras` names the image directories in output order, `--pairs`
  the camera pairs that see the board in common frames (each pair must share a frame, and the
  pairs must connect every camera to the reference), `--reference` the camera whose frame is the
  rig frame (default: the first). The report lists common observations per given pair.
  `examples/tscm/four-camera-ring.json` is the front/right/rear/left ring.
- **FAST LiDAR-to-IMU transform.** `T_imu_lidar` (4×4, IMU ← LiDAR, metres) in the manifest or
  extraction configuration. With it the joint report adds `T_cam0_imu` and echoes the transform;
  without it the report has no IMU transforms. `examples/fast/mid360-lidar-imu.json` has the
  Livox MID-360 nominal offset.
- **FAST quality limits.** `thresholds` in the manifest asks rig_calib for a verdict: each given
  limit replaces the engine default (`examples/fast/quality-limits.json` lists all of them with
  the default values; `{}` uses the defaults), the report has `"quality_gate": "applied"`,
  `passed`, and per metric `threshold` and `passed`; a solved run that fails a limit exits 6 and
  writes no `cam*_livo2.yaml`. Without `thresholds` the report has
  `"quality_gate": "not_requested"`, every metric with `"gated": 0` and its value only, no
  `passed`; a solved run exits 0 and writes the extrinsic files, and the caller judges the
  metrics. Exit 6 therefore occurs only when the caller asked for limits, the same contract as
  TSCM and Kalibr, which report metrics and leave the judgement to the caller.
  The extraction step still rejects a single scene whose LiDAR/camera centre fit exceeds
  `thresholds.max_center_rms_m` (default 0.02 m): that is an input check of one scene, not the
  verdict on the calibration.

## Building the native tools

```bash
cmake -S . -B build -G Ninja -DHSCALIB_WITH_KALIBR=ON   # TSCM and FAST are on by default; Ninja avoids the macOS make 3.81 jobserver failure
cmake --build build                          # builds, runs each tool's tests, installs to build/stage
```

Dependencies: CMake ≥ 3.16, C++17, OpenCV ≥ 4.5 (with ArUco), Eigen3, Ceres; FAST also needs PCL and
GTest; Kalibr needs Python 3 with NumPy, Boost (incl. Boost.Python), SuiteSparse, TBB and BLAS/LAPACK,
declared in `algorithms/kalibr/rosfree/deps/` (Ubuntu 22.04 apt list, pip requirements, conda-forge
environment for macOS; see `algorithms/kalibr/rosfree/README.md` and `algorithms/kalibr/build_macos.sh`).

### OpenCV version

Source builds use the platform's own OpenCV: Ubuntu 22.04 ships 4.5.4, Ubuntu 24.04 4.6,
macOS Homebrew `opencv@4`, Windows vcpkg. CMake requires 4.5 or newer and warns, without failing,
when it finds 4.14 or newer.

| Version | Status |
| --- | --- |
| 4.13 | Verified; the version packaged applications ship. FAST: 15 of 15 historical field stops, joint solve passes. TSCM: a 399-image-set station A job gives the same detections as 4.14 |
| 4.5.4 (Ubuntu 22.04) | Verified: FAST 15 of 15 stops, CTest for every tool |
| 4.14 | Known issue: ArUco misses two markers near the lower image edge on one FAST stop (14 of 15); TSCM is unaffected |
| 4.2 (Ubuntu 20.04) | Former container builds; below the supported minimum |

Corner positions differ by up to a few pixels between OpenCV versions, which moves results within
their stated uncertainty: the FAST joint solve with 4.13 differs from the historical 4.2 result by
0.11° / 2.0 mm, against a reported sigma of about 0.09° / 1–2 mm. Every report records the version it was produced with (`opencv_version` in FAST
`report.json`, TSCM `tscm_report.json` and Kalibr `<bag>-solve.json`), and the Python interfaces
return it.

## Kalibr solve

The solve (`hscalib_core/vins_solve.py`) runs Kalibr's camera stage and
IMU–camera stage on one bag with two cameras and an IMU. It has no built-in settings and no
product names: the caller passes a complete parameter set for each bag, covering camera topics
and models, board, IMU topic, noise and rate (a number, or `"measured"` from the bag), and per
stage the time window (`--bag-from-to`), image frequency (`--bag-freq`), time-offset padding and
iteration limit. The camera stage adds the views in bag order unless the set asks for Kalibr's
random order (`shuffle`, with an optional `seed`), so the same bag and set give the same result.
`examples/vins/` has two reference sets and the field list. The solve
writes the set it used, the IMU rate it used and the measured IMU rate into `<bag>-solve.json`.
It runs with the Python of the Kalibr environment (NumPy < 2, OpenCV, PyYAML, matplotlib,
python-igraph, `rosbags` ≥ 0.9.20; `algorithms/kalibr/rosfree/deps/`):

```sh
<env>/bin/python <engine>/scripts/kalibr_native.py --kalibr-prefix <install>/lib/python3.X/site-packages \
    --mode bag --bag front-right.bag --parameters params.json --output out/
```

which writes Kalibr's files and `out/<bag>-solve.json` (parameters, IMU rate, sampling,
optimization summary, `camchain-imucam`). The Kalibr readers select frames for `--bag-from-to` and
`--bag-freq` as the original Kalibr does (`kalibr_common.DatasetSource.seconds`).

## Development

```bash
python3 -m pip install pytest                    # optional, for the bag round-trip tests:
python3 -m pip install -r algorithms/kalibr/rosfree/deps/requirements.txt numpy opencv-python-headless
python3 tools/check_public.py   # this repository is public: no internal hosts, addresses or credentials
python3 tools/check_no_ros.py
python3 -m pytest -q
```

Tests check generic behaviour only: synthetic data against ground truth (TSCM
`tscm_synthesize` and CTest, FAST and Kalibr fixtures) and the interfaces. Regressions on real
recordings are run with the same interfaces on data kept outside the repository.

## License

- Engine files: `hscalib_core/`, `scripts/`, `tools/`, `tests/`, `examples/`, `algorithms/tscm/`
  (ORBVI clean-room implementation), the root
  `CMakeLists.txt` and `pyproject.toml`, and `.github/`: [MPL-2.0](LICENSE).
- `algorithms/fast_calib/`: GPL-2.0 ([FAST-Calib2](https://github.com/xuankuzcr/FAST-Calib2)).
- `algorithms/kalibr/`: BSD-3-Clause ([LICENSE](algorithms/kalibr/LICENSE)) plus LGPL-3.0-or-later
  ([COPYING.LESSER](algorithms/kalibr/COPYING.LESSER)) for 174 files in
  `aslam_incremental_calibration/incremental_calibration/`,
  `aslam_incremental_calibration/incremental_calibration_python/`,
  `aslam_optimizer/sparse_block_matrix/`, the linear-solver options and `Optimizer2.tpp` of
  `aslam_optimizer/aslam_backend/`, and `Schweizer-Messer/sm_kinematics/` `EulerAnglesZXY`.
  Distributing Kalibr binaries therefore means shipping the license texts, providing the
  corresponding source of the LGPL parts (or a written offer for it) and keeping them relinkable
  as shared libraries; see [algorithms/UPSTREAM.md](algorithms/UPSTREAM.md#kalibr-lgpl-30-or-later-parts).
