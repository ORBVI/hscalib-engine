# VINS solve parameter sets (examples)

The engine solves one bag with two cameras and an IMU using a parameter set that the caller
passes in (`hscalib_core/vins_solve.py`, `parameters`). It has no built-in sets and no product
names. The two files here are reference sets taken from earlier production runs; a caller copies
and adapts them.

| File | Where it comes from |
| --- | --- |
| `4vl-four-directions.json` | Flags of the former 4VL four-direction container runner, used for each of the four bags: whole bag in both stages, `--timeoffset-padding 0.08`, IMU noise of the ICM-42688 board IMU at its nominal 200 Hz. |
| `lite-front-right-historical.json` | Flags recovered from the logs of a historical 4V Lite front-right job: whole bag in the camera stage; in the IMU stage a 96 s window, 15 Hz image selection, `--timeoffset-padding 0.03`, and the IMU rate measured from the bag. The window `[32.664, 128.664]` belongs to that one recording; how it was chosen is not recorded. |

Fields, all required (`null` turns a window or frequency off):

| Field | Kalibr flag or file |
| --- | --- |
| `cameras.topics`, `cameras.models` | `--topics`, `--models` of the camera stage; `cam0`, `cam1` in that order |
| `board` | `target.yaml` (checkerboard, inner corners, square size in mm) |
| `imu.topic`, `imu.update_rate_hz`, noise | IMU YAML. `"measured"` uses (n − 1) / (last − first) of the IMU header stamps over the whole bag |
| `camera_stage.bag_from_to`, `.bag_freq` | `--bag-from-to` (seconds from the bag start), `--bag-freq` of the camera stage |
| `imu_stage.bag_from_to`, `.bag_freq` | the same for the IMU–camera stage |
| `imu_stage.timeoffset_padding_s`, `.max_iterations` | `--timeoffset-padding`, `--max-iter` |

The padding of 0.08 s in the 4VL set is larger than Kalibr's 0.03 s because at 20 Hz the initial
IMU–camera correlation can be off by one frame (about 50 ms).

Every solve writes the set it used back into its results (`kalibr-results.json` → `solves`,
`vins-report.json` → `solve_parameters`, or `<bag>-solve.json` for `--mode bag`), together with the
IMU rate that was used and the measured one.
