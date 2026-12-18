English | [中文简体](README.zh-CN.md)

# TSCM-Calib

The multi-camera calibration tool based on Triple Sphere Camera Model.

## Dependence

* OpenCV

  you can install it by `sudo apt install libopencv-dev`.

* Ceres-Solver

  you can install it by `sudo apt install libceres-dev`.

## build

```bash
mkdir build
cd build
cmake ..
make
```

## Usage

### Native library

`calibration_solver.hpp` exposes `tscm::Calibrate(CalibrationOptions)` and typed
four-camera results. The PIC `tscm_calibration_core` object library contains the
complete detector/monocular/joint solver and can be embedded in shared or static
SDK libraries. The headless CLI calls this same entry point, not a second solver.
There is no Python, ROS, GUI or subprocess in the library path.

Input is read-only. `Calibrate` returns intrinsics, image sizes, detection/common
observation counts, reprojection errors and both row-major 4x4 transform
directions (millimeters). `CalibrationYaml` / `CalibrationReport` serialize a
validated result in memory; file persistence is the caller's responsibility.
The SDK adds explicit no-overwrite persistence and physical-camera-ID metadata.

The role directory names are configurable through `role_directories`, while
their logical ordering remains front/right/rear/left. At most 2000 selected
synchronized sets are supported; target dimensions are 3..32 inner corners,
one odd and one even. Square size must be finite and at least 2 mm, with the
refinement canvas bounded to 4096 pixels per axis; input images are limited to
16 megapixels and a minimum of 32 pixels per axis. At least three detections per
camera and one common observation per adjacent pair are required. These are
numeric prerequisites, not a production accuracy threshold.

Invalid input throws `invalid_argument`; unusable solves/results throw
`runtime_error`. Concurrent library jobs fail with `calibration_busy`, avoiding
unbounded worker multiplication. Each job runs four monocular workers. GUI
preview state now belongs to the CLI callback and is absent from library jobs.

The input dataset must contain synchronized images with the same filename stem
for the logical roles `front`, `right`, `rear`, and `left`:

```text
dataset/frames/front/*.pgm
dataset/frames/right/*.pgm
dataset/frames/rear/*.pgm
dataset/frames/left/*.pgm
```

Run the batch calibrator with explicit target geometry:

```bash
./TSCM_Calib --dataset /path/to/dataset \
  --target-cols 11 --target-rows 8 --square-size-mm 50 \
  --max-images 600 --headless
```

The default outputs are `results/tscm_physical.yaml` and
`results/tscm_report.json` under the dataset. The v3 YAML declares
`transform_convention: T_A_B_maps_B_into_A` and millimeter translation units.
For each camera it writes both `T_camera_rigN` (maps rig coordinates into the
camera) and its inverse `T_rig_cameraN`. The legacy board/runtime key `TwcN` is
an explicit alias of `T_rig_cameraN`. Use `--output` and `--report` to override
the paths.

> Note: without `--headless`, press `Esc` to close the live display.

> Note: all four adjacent overlaps, including `left-front`, must contain a
> common checkerboard observation. The tool fails instead of producing a
> partial chain.

> Note: The Triple Sphere Camera Model can be found in [OmniVidar](https://openaccess.thecvf.com/content/CVPR2023/papers/Xie_OmniVidar_Omnidirectional_Depth_Estimation_From_Multi-Fisheye_Images_CVPR_2023_paper.pdf).
