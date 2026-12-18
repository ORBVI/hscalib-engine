# hscalib-engine

Offline calibration job engine for ORBVI 4VL / 4V Lite devices. It is the single shared source
of the Python package `hscalib_core`, used by:

- **ORBVI Studio** (`native/orbvi-calibration/engine`, git submodule), wrapped by Studio's own
  `studio_calibration` service for macOS, Windows and Linux desktop builds;
- **factory calibration stations**, wrapped by an internal station service (web UI, archiving,
  operator login) that also pins this repository as a git submodule.

Neither consumer may carry a modified copy: change the engine here, then bump the submodule in
each consumer.

## Contents

| Path | Purpose |
| --- | --- |
| `hscalib_core/jobs.py`, `store.py`, `worker.py`, `adapters.py`, `progress.py` | Job creation with frozen input/tool snapshots (SHA-256), SQLite queue, isolated worker processes, result collection and quality gates |
| `native_sdk.py`, `native_task.py`, `device.py`, `preview.py`, `guidance.py`, `samples.py` | Station A: SDK bridge (ctypes) capture, live preview, checkerboard coverage guidance, sample selection, TSCM solve |
| `station_b.py`, `b_positions.py` | Station B: per-stop FAST feature extraction and joint camera–LiDAR solve |
| `vins*.py` | Four-direction stereo–IMU (VINS) capture, bag export (pure-Python `rosbags`) and Kalibr solve |
| `installation.py`, `camera_export.py`, `products.py` | Device packages, SDK installation with read-back, 4VL / 4V Lite product profiles |
| `scripts/fast_native.py` | Station B FAST-Calib2 adapter (standard library only) |
| `scripts/kalibr_native.py` | VINS `export_vins` / `solve_vins` runner on the native Kalibr build |
| `scripts/inspect_mcap_crc.py` | Read-only MCAP CRC diagnosis used after a recording read error |
| `config/vins/icm42688.yaml` | Default frozen IMU noise model for the VINS solve |
| `algorithms/tscm/` | TSCM multi-camera (Triple Sphere fisheye) calibration used by station A, implemented from the OmniVidar paper ([design](algorithms/tscm/docs/DESIGN.md)) |
| `algorithms/fast_calib/` | FAST-Calib2: `fast_calib`, `rig_calib`, `fast_visualize` for station B |
| `algorithms/kalibr/` | Kalibr camera and camera–IMU calibration used by VINS |

Nothing here builds against or runs ROS, and no step runs in a container: there is no catkin,
no ROS package or message dependency and no ROS image. `tools/check_no_ros.py` enforces this in CI.
ROS1 bag *files* (the VINS export format) are written and read by the pure-Python `rosbags` package.

The algorithm directories are source snapshots; see [algorithms/UPSTREAM.md](algorithms/UPSTREAM.md)
for their origin, the changes made on import and their licenses. Tool paths come from the consumer's tools configuration.

**Files only.** The engine reads and writes files. It does not open devices, link the ORBVI
Host SDK or need its headers. Capture, recording decoding, device identity and writing calibration
to a device belong to whoever owns the device connection; in ORBVI Studio that is the live-view
adapter. [docs/device-interface.md](docs/device-interface.md) lists each of these operations,
the files it exchanges with the engine and where it belongs. Until the adapter implements them,
`hscalib_core/native_sdk.py`, `vins_native.py` and `installation.py` call libraries and a helper
that the consumer supplies (`hscalib_core/device_interface.py`). None of them is built here.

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
`report.json`, TSCM `tscm_report.json` and Kalibr `kalibr-results.json`), and the worker
collects them in the job's `execution.json` (`opencv_versions`).

## VINS runtime

`scripts/kalibr_native.py` runs with the Python of the Kalibr build environment (NumPy < 2, OpenCV,
PyYAML, matplotlib, python-igraph and `rosbags` ≥ 0.9.20, as declared in
`algorithms/kalibr/rosfree/deps/`) and the Kalibr install's `site-packages`:

```json
"export_vins": {"command": ["<env>/bin/python", "<engine>/scripts/kalibr_native.py",
                            "--kalibr-prefix", "<install>/lib/python3.X/site-packages", "--mode", "export"]},
"solve_vins":  {"command": ["<env>/bin/python", "<engine>/scripts/kalibr_native.py",
                            "--kalibr-prefix", "<install>/lib/python3.X/site-packages", "--mode", "solve"]}
```

Arguments and products are those of the former container runner (`--job-input` appended by the
worker; `output/{pair}.bag`, `bag-report.json`, `{pair}-{stage}.log`, `kalibr-results.json`).

**Solve parameters.** `hscalib_core/vins_solve.py` implements the 4VL four-direction solve with
the flags of the former 4VL container runner, for each of the four camera pairs:

| Stage | Flags |
| --- | --- |
| camera | whole bag, `--models pinhole-radtan pinhole-radtan` |
| IMU–camera | whole bag, `--max-iter` from the job (`max_iterations`), `--timeoffset-padding 0.08`, IMU noise and rate from the frozen `inputs/imu.yaml`: `config.vins.imu_yaml`, by default `config/vins/icm42688.yaml` (200 Hz) |

The padding is 0.08 s rather than Kalibr's 0.03 s because at 20 Hz the initial IMU–camera
correlation can be off by one frame (about 50 ms).

The 4V Lite front-right solve (`solve_profile: lite_front_right`) is a different profile and is
rejected. Historical production jobs of that profile used a time window (`--bag-from-to`, 96 s),
`--bag-freq 15`, `--timeoffset-padding 0.03` and an IMU file with the measured rate. Their runner
belongs to a Lite release whose source is not in this repository, and how it chose the time window
is not recorded. The Kalibr readers select frames for `--bag-from-to` and `--bag-freq` exactly as the
original Kalibr does (`kalibr_common.DatasetSource.seconds`), so those flags reproduce historical
frame selections once the profile is added.

## Usage

Python 3.10+, no runtime dependencies. Put the repository root on `PYTHONPATH`:

```bash
PYTHONPATH=/path/to/hscalib-engine python3 -m hscalib_core worker --data /path/to/data
```

Relative `scripts/...` paths in tool configurations resolve against the consumer's tools file,
so consumers reference them as `<submodule>/scripts/...`.

## Development

```bash
python3 -m pip install pytest                    # optional, for the VINS bag round-trip tests:
python3 -m pip install -r algorithms/kalibr/rosfree/deps/requirements.txt numpy opencv-python-headless
python3 tools/check_public.py   # this repository is public: no internal hosts, addresses or credentials
python3 -m pytest -q
```

Factory-station defaults stay strict (`FailOnLoss`, 5 Hz unlimited station A sampling); desktop
callers pass their own limits per job.

## License

- Engine files: `hscalib_core/`, `scripts/`, `tools/`, `tests/`, `config/`, `algorithms/tscm/`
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
