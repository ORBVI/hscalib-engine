# TSCM — Triple Sphere multi-fisheye calibration

Calibrates the intrinsics of one to sixteen fisheye cameras (Triple Sphere Camera Model) and
their extrinsics in one rig from synchronized images of a planar checkerboard. This is a clean-room
implementation of the calibration method in section 3.1 of

> Xie, Wang, Liu. *OmniVidar: Omnidirectional Depth Estimation from Multi-Fisheye Images.*
> CVPR 2023.

with checkerboard detection by OpenCV's `findChessboardCornersSB`. How each part was derived,
the sources used and the validation results are in [docs/DESIGN.md](docs/DESIGN.md).
License: MPL-2.0 (the repository's `LICENSE`); third-party dependencies are listed in
[`../UPSTREAM.md`](../UPSTREAM.md).

## Build

Requirements: CMake ≥ 3.16, a C++17 compiler, OpenCV ≥ 4.5 (`core imgproc imgcodecs calib3d`; `tscm_report.json` records the version used),
Ceres Solver ≥ 2.0 (with Eigen 3.3+). No ROS, no Docker, no GUI toolkit.

```bash
# macOS (Homebrew)
brew install cmake opencv@4 ceres-solver
cmake -S . -B build -DCMAKE_PREFIX_PATH="$(brew --prefix opencv@4)"
cmake --build build --parallel && ctest --test-dir build --output-on-failure

# Ubuntu 22.04 / 24.04
sudo apt-get install build-essential cmake libopencv-dev libceres-dev libeigen3-dev
cmake -S . -B build && cmake --build build --parallel && ctest --test-dir build --output-on-failure
```

Windows (Visual Studio 2022, vcpkg in manifest mode with the `vcpkg.json` next to this file):

```bat
cmake -S . -B build -DCMAKE_TOOLCHAIN_FILE=%VCPKG_ROOT%\scripts\buildsystems\vcpkg.cmake
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

`-DBUILD_TESTING=OFF` skips the tests and the synthetic-data tool.

## Command line

```bash
TSCM_Calib --dataset PATH --cameras NAME[,NAME...] --pairs A:B[,A:B...] [--reference NAME] \
           [--output FILE] [--report FILE] [--target-cols N] [--target-rows N] \
           [--square-size-mm MM] [--max-images N] [--headless]
```

* Cameras: `--cameras` lists the image directories, one per camera; their order is the camera
  index in the outputs (`cam<i>`). `--pairs` lists the cameras that see the board in common
  frames: every pair must share at least one frame, and together the pairs must connect every
  camera to the reference (required with more than one camera). `--reference` is the camera
  whose frame is the rig frame (default: the first camera). Nothing about a product is built in;
  a four-camera ring (`front,right,rear,left`, pairs around the ring, reference `front`) is in
  `../../examples/tscm/four-camera-ring.json`.
* Dataset: `PATH/frames/<camera>/` (or `PATH/<camera>/`) with `.jpg/.jpeg/.png/.pgm` images;
  images with the same file stem in all camera directories form one synchronized set.
  `--max-images N` picks N sets evenly over the sorted stems.
* Board: `--target-cols` × `--target-rows` inner corners (default 11 × 8; one count odd and
  one even so the board orientation is unique), square size in millimetres (default 50).
* Outputs (defaults `PATH/results/tscm_physical.yaml` and `PATH/results/tscm_report.json`):
  `tscm_physical.yaml` (`schema_version: tscm-physical-v3`) holds `camera_role_order` (the
  camera names in index order), `reference_camera`, `camera_pairs`, `cam<i>` as
  `[fx, fy, cx, cy, xi, lambda, alpha, b, c]` and the transforms `T_rig_camera<i>` (= `Twc<i>`)
  and `T_camera_rig<i>`, where `T_A_B` maps B coordinates into A, millimetres, rig = reference
  camera. `tscm_report.json` (`tscm-report-v1`) holds the cameras, the reference camera,
  detections per camera, common observations per given pair (`"A-B"`) and the mean reprojection
  error (mean pixel distance over all corners) overall and per camera.
* Exit codes: `0` success or `--help`; `2` invalid arguments (usage on stderr); `9` calibration
  failed or the result could not be written (message on stderr after `Calibration failed: `).
  Missing output directories are created. The last stdout line on success is
  `Calibration complete: "<output path>"`.
* `--headless` is accepted for compatibility; the tool never opens a window.

## Library

`calibration_solver.hpp`: `tscm::Calibrate(CalibrationOptions)` returns a `CalibrationResult`
(throws `std::invalid_argument` for bad input, `std::runtime_error` when the solve fails);
`CalibrationOptions::cameras`, `pairs` (camera indices) and `reference` are the layout;
`tscm::CalibrationYaml`, `tscm::CalibrationReport` and `tscm::ValidateResult` serialize and check
it. CMake targets: `tscm_calibration_core` (object library with everything) and
`tscm_calibration_options` (argument parsing and dataset discovery).

Lower level pieces: `triple_sphere_camera.hpp` (projection, unprojection, valid region),
`camera_calibration.hpp` (initialisation, monocular and rig calibration) and
`DetectCorner/checkerboard_detector.hpp` (detection in the TSCM corner order).
`DetectCorner/findCorner.h` keeps the previous detector's calling convention
(`findCorner(gray, sigma)`, `corners.p`, `chessboard`) for existing callers; it needs OpenCV's
`calib3d` module at link time.

## Tests

`ctest` runs the camera model checks (round trip over the valid field of view, valid-region
boundary, Jacobians), the detector on rendered fisheye images, calibrations of two-, three-
(reference camera 1), four- and six-camera rigs on synthetic observations with known truth, the
option/result contracts, and end-to-end runs of `TSCM_Calib` on rendered four- and three-camera
datasets. `tscm_synthesize render [--cameras N]|verify` generates synthetic datasets with ground
truth and compares any result YAML with it.
