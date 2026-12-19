# FAST-Calib2 settings

The joint solver (`rig_calib`, `hscalib_core.fast.solve`) reads these optional keys from its
manifest; the extraction step (`fast_native.py --mode extract`) copies them from its
configuration into `scene.json`.

| File | Key | Meaning |
| --- | --- | --- |
| `mid360-lidar-imu.json` | `T_imu_lidar` | Livox MID-360 nominal LiDAR-to-IMU transform (IMU ← LiDAR, metres). With it the report adds `T_cam0_imu`; without it there are no IMU transforms |
| `quality-limits.json` | `thresholds` | Every joint-solve quality limit, at the engine's default value. With `thresholds` the report has a verdict (`passed`) and a failed limit exits 6; without it the metrics are reported ungated and a solved run exits 0 |

Merge the keys into the FAST configuration or manifest, for example
`{**config, **json.load(open('examples/fast/mid360-lidar-imu.json'))}`.
