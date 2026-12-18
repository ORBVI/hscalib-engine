# Imported algorithm sources

Each directory is a source snapshot (no history) of the repository named below, with the
changes listed. Each keeps its own license; the MPL-2.0 license at the repository root covers
`hscalib_core/`, `scripts/` and `tools/` only.

| Directory | Source | Snapshot | License |
| --- | --- | --- | --- |
| `tscm/` | ORBVI TSCM_Calib (Triple Sphere camera model multi-camera calibration) | `856fe61` (2026-09-08) | **Not yet determined** – see `tscm/LICENSE-PENDING.md` |
| `fast_calib/` | ORBVI ROS-free port of [FAST-Calib2](https://github.com/hku-mars/FAST-Calib2) (fork: [ORBVI/FAST-Calib2](https://github.com/ORBVI/FAST-Calib2)) | `29a502a` (2026-12-18) | GPL-2.0 (`fast_calib/LICENSE`) |
| `kalibr/` | ORBVI ROS-free port of [Kalibr](https://github.com/ethz-asl/kalibr) (numerical baseline `94bb843`) | `638c772` + macOS build fixes `fe4b55e`, `2ab2064`, `ed0b978` | BSD-3-Clause (`kalibr/LICENSE`) |

## Changes made on import (2026-12-18, ORBVI)

- `tscm/`: removed `EpipolarRectify/` (stand-alone rectification sample with a 2 MB test image)
  and `stitch_pic.cpp` (stand-alone demo); `CMakeLists.txt` no longer builds `stitch_pic`.
- `fast_calib/`: removed internal design/usage notes (`docs/`, `CLAUDE.md`) and README images
  (`pics/`, except the board drawing `pics/FAST-Calib2_board.pdf`); the optional reference-data
  directory is now an explicit parameter (`ORBVI_REFERENCE_DATA`, default empty) and the tests
  default to `test/data/camera_config.yaml`; README and `tools/reference` notes updated accordingly.
  The optional ROS1 build (`FAST_CALIB_WITH_ROS`, default OFF) is kept unchanged.
- `kalibr/`: removed catkin helper packages (`catkin_simple/`, `opencv2_catkin/`), ROS1 Dockerfiles,
  upstream CI configuration and LaTeX notes, and the macOS build log `build-cfg.err`; the native
  build image takes `--build-arg BASE_IMAGE` (default `ubuntu:20.04`).

Change these directories here; the original repositories are to be archived read-only.
