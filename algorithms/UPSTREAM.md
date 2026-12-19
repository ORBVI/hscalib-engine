# Imported algorithm sources

`fast_calib/` and `kalibr/` are source snapshots (no history) of the repositories named below,
with the changes listed; each keeps its own license. `tscm/` is ORBVI's own clean-room
implementation and, like the engine's own files (`hscalib_core/`, `scripts/`, `tools/`, `tests/`,
`config/`, the root `CMakeLists.txt` and `pyproject.toml`, and `.github/`), is covered by the
MPL-2.0 license at the repository root.

| Directory | Source | Snapshot | License |
| --- | --- | --- | --- |
| `tscm/` | ORBVI clean-room implementation of the OmniVidar (CVPR 2023) Triple Sphere calibration, see `tscm/docs/DESIGN.md` | – | MPL-2.0 (repository `LICENSE`) |
| `fast_calib/` | ORBVI ROS-free port of [FAST-Calib2](https://github.com/xuankuzcr/FAST-Calib2) (fork: [ORBVI/FAST-Calib2](https://github.com/ORBVI/FAST-Calib2)) | `29a502a` (2026-12-18) | GPL-2.0 (`fast_calib/LICENSE`) |
| `kalibr/` | ORBVI ROS-free port of [Kalibr](https://github.com/ethz-asl/kalibr) (numerical baseline `94bb843`) | `638c772` + macOS build fixes `fe4b55e`, `2ab2064`, `ed0b978` | BSD-3-Clause (`kalibr/LICENSE`), except the LGPL-3.0-or-later parts listed below (`kalibr/COPYING.LESSER`, `kalibr/COPYING`) |

## Changes made on import (2026-12-18, ORBVI)

- `tscm/` (2026-12-18): the earlier snapshot of the TSCM_Calib repository (which combined
  third-party code without a license with ORBVI code) was replaced by a clean-room
  implementation written from the OmniVidar paper and public library documentation. Only
  ORBVI-written files were kept: `calibration_options.*`, `calibration_transform.*`,
  `calibration_solver.*` (calibration body rewritten), `tests/test_calibration_*.cpp`,
  `tests/test_headless_build.sh`. The public API, result formats and command line are unchanged;
  see `tscm/docs/DESIGN.md`. Later (2026-12-18) the fixed four-camera layout (`front right rear
  left`, ring pairs, front as the rig frame) became the caller's `--cameras`, `--pairs` and
  `--reference`.
- `fast_calib/`: removed internal design/usage notes (`docs/`, `CLAUDE.md`) and README images
  (`pics/`, except the board drawing `pics/FAST-Calib2_board.pdf`); the optional reference-data
  directory is now an explicit parameter (`ORBVI_REFERENCE_DATA`, default empty) and the tests
  default to `test/data/camera_config.yaml`; README and `tools/reference` notes updated accordingly.
  ROS removed: the `FAST_CALIB_WITH_ROS` build branch and every `#ifdef FAST_CALIB_WITH_ROS`
  block (ROS publishers, node-handle parameters, bag-file LiDAR input), the ROS-only programs
  `src/multi_scene.cpp` (multi-scene node) and `test/lidar_center_test.cpp` (bag-based LiDAR test),
  `launch/`, `rviz_cfg/`, `package.xml`, the generated Livox ROS message headers
  (`include/CustomMsg.h`, `include/CustomPoint.h`) and `scripts/distance_filter_tool.py` (bag to
  PCD). The command line tool reads the SDK export directory and writes the former RViz debug
  clouds as `debug/*.pcd`.
  Input and determinism fixes (2026-12-18, from a comparison with the former ROS container on 15
  historical field stops):
  - `export.json` integers (`timestamp_ns`, `point_count`) are accepted as strings or bare JSON
    numbers without precision loss;
  - the image size comes from the input image instead of a fixed 1280×1080 (field images are
    1280×1088), in `fast_calib`, `rig_calib` and `fast_visualize`;
  - voxel down-sampling outputs in voxel-key order, so RANSAC draws the same samples with libc++,
    libstdc++ and MSVC.
  Product settings made parameters (2026-12-18): the Livox MID-360 nominal LiDAR-to-IMU offset
  (`RigCalibration::nominalTImuLidar`) was removed; the caller passes `T_imu_lidar` and IMU
  transforms are reported only then. The joint-solve quality limits apply only when the manifest
  has `thresholds` (exit 6 only then); without them the metrics are reported ungated. A scene may
  have one observation per rig camera instead of at most four, and the visualization's geometry
  frame is named `cam0` instead of `front_optical`.
  The FAST sources inside that container image already handled the resolution differently from
  `29a502a`; the exact commit they were built from can no longer be traced.
- `kalibr/`: removed the two catkin helper packages (a build helper and an OpenCV wrapper), the
  ROS1 container recipes, upstream CI configuration and LaTeX notes, and the macOS build log
  `build-cfg.err`.
  ROS removed: every per-package catkin `CMakeLists.txt`, `package.xml` and catkin `setup.py`
  (the standalone build in `rosfree/cmake` never used them), the `python_module` catkin helper,
  ROS-only tools (`kalibr_bagcreater`, `kalibr_camera_focus`, `kalibr_camera_validator`, the
  `exporters/` that located templates through the ROS package path, the ROS manifest scripts of
  `sm_logging`, `bsplines/interp_rotation` and an `aslam_cv_python` prototype) and the ROS doxygen
  boilerplate (`mainpage.dox`). The bag readers in `kalibr_common` now read a dataset directory
  (`timed-images.jsonl`, `imu.jsonl`) or a ROS1 bag through the pure-Python `rosbags` package
  (`kalibr_common/DatasetSource.py`); the CLIs no longer import ROS modules, and the upstream
  Python unit tests run with plain `unittest`.
  Native build without containers: the Ubuntu build image was replaced by declared dependencies
  (`rosfree/deps/apt-ubuntu-22.04.txt`, `rosfree/deps/requirements.txt` with `rosbags>=0.9.20`,
  and the conda-forge `rosfree/deps/environment.yml` used by `build_macos.sh`).
  Clean-up: removed the leftover catkin `*-extras.cmake.in` templates of `numpy_eigen`, `sm_eigen`
  and `sparse_block_matrix`, the dangling `numpy_eigen/cmake/add_python_export_library.cmake`
  link into the removed `python_module` helper, and the generated test output
  `aslam_cv/aslam_cameras/test.ba`; restored the upstream GridCalibration test images
  `aslam_cv/aslam_cameras/test/testImage{Checkerboard,CircleGrid}.jpg` (ethz-asl/kalibr `94bb843`,
  same blobs) that the snapshot's `.gitignore` had hidden; added the GPL-3.0 and LGPL-3.0 texts
  (`COPYING`, `COPYING.LESSER`) that the LGPL headers refer to.
  Bug fix: `PinholeProjection::initializeIntrinsics` paired the row circles of each board view
  with `k < target.cols()` although it keeps one circle per row. For boards with more columns
  than rows it read past the end of the circle centres and radii, so the initial focal length
  (the median of the pair estimates) depended on whatever memory held. Two runs of the same bag
  could start from fx 158.62 or 158.24 px and end 7 mm apart. The loop now stops at
  `target.rows()`.

## Kalibr: LGPL-3.0-or-later parts

Kalibr is BSD-3-Clause (`kalibr/LICENSE`) except 174 files whose headers grant the GNU Lesser
General Public License, version 3 or (at your option) any later version:

| Path under `kalibr/` | LGPL files | Origin |
| --- | --- | --- |
| `aslam_incremental_calibration/incremental_calibration/` | 141 of 142 (all but `conf/config.xml`) | Jérôme Maye, ETH Zurich |
| `aslam_incremental_calibration/incremental_calibration_python/` | 4 of 7 | Jérôme Maye |
| `aslam_optimizer/sparse_block_matrix/` | 18 of 28 (`include/`, `src/` except `solver_cholmod.cpp`, `sparse_helper.cpp`) | g2o (Kümmerle, Grisetti, Burgard) |
| `aslam_optimizer/aslam_backend/` | 9: `{BlockCholesky,DenseQR,SparseCholesky,SparseQR}LinearSolverOptions.{h,cpp}`, `Optimizer2.tpp` | Jérôme Maye |
| `Schweizer-Messer/sm_kinematics/` | 2: `EulerAnglesZXY.{h,cpp}` | Jérôme Maye |

List them with `git grep -l "gnu.org/licenses" -- algorithms/kalibr`. All of them except the
`sparse_block_matrix` tests are compiled into `libkalibr_native_core` and the Python extensions
(`libincremental_calibration_python`, `libaslam_backend_python`, …) built by `rosfree/cmake`.

Obligations when distributing Kalibr *binaries* (for example inside an ORBVI Studio or station
package); using the sources in this repository needs nothing beyond keeping the notices:

- keep the LGPL notices and ship `COPYING.LESSER` and `COPYING` (GPL-3.0, which LGPL-3.0 builds on)
  with the binaries, and state that the binaries contain LGPL-3.0-or-later code;
- give recipients the corresponding source of the LGPL parts, including ORBVI's modifications, and
  the build scripts needed to rebuild them (LGPL-3.0 §4(d)/(e)): ship it alongside, or include a
  written offer valid for at least three years, or point to an equally accessible public copy of
  this repository at the exact commit the binaries were built from;
- keep the LGPL code relinkable: it lives in shared libraries (`libkalibr_native_core`, the
  Python extension modules) that users can rebuild from that source and replace; do not link it
  statically into closed binaries, and do not forbid reverse engineering for debugging such
  modifications in the terms of the product that contains it.

The BSD-3-Clause parts additionally require their copyright notice, conditions and disclaimer in
the documentation of binary distributions, and the acknowledgement in `kalibr/LICENSE` clause 3 in
advertising materials that mention the software.

Change these directories here; the original repositories are to be archived read-only.

## Third-party dependencies of `tscm/`

Linked, not vendored; none of their code is copied into this directory.

| Dependency | Used for | License |
| --- | --- | --- |
| [OpenCV](https://opencv.org) 4.x (`core`, `imgproc`, `imgcodecs`, `calib3d`) | image I/O, `findChessboardCornersSB` checkerboard detection | Apache-2.0 (4.5+) |
| [Ceres Solver](http://ceres-solver.org) ≥ 2.0 | nonlinear least squares, automatic differentiation, rotations | BSD-3-Clause |
| [Eigen](https://eigen.tuxfamily.org) 3.3+ | linear algebra (SVD) | MPL-2.0 |
