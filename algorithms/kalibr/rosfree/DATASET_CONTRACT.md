# `orbvi-kalibr-rosfree-dataset-v1`

数据集目录：

```text
dataset/
├── manifest.json
├── imu.csv
└── frames/
    ├── front_right_left/<timestamp_ns>.pgm
    ├── front_right_right/<timestamp_ns>.pgm
    └── ... 共 8 路虚拟相机
```

`manifest.json` 的必需字段：

- `schema_version`: `orbvi-kalibr-rosfree-dataset-v1`
- `dataset_id`: 非空数据集标识
- `state`: 必须为 `completed`
- `timestamp_unit`: 必须为 `nanosecond`
- `timestamp_domain`: SDK 记录的时间域
- `frame_groups`: 完整同步帧组数量
- `camera_streams`: 恰好 8 个虚拟相机描述
- `imu_stream.stream_id`: 必须为 `imu_stream`
- `imu_stream.payload_layout`: IMU wire schema 版本
- `imu_stream.path`: 数据集内的相对 CSV 路径

相机描述包含 `name`、`physical_role`、`hardware_id`、`pair`、`side`、
`resolution` 和 `frame_dir`。每个物理角色必须贡献两个虚拟视图；8 路相机的
时间戳集合必须完全相同。

`imu.csv` 列：

```text
timestamp_ns,sequence,
angular_velocity_x,angular_velocity_y,angular_velocity_z,
linear_acceleration_x,linear_acceleration_y,linear_acceleration_z
```

时间戳严格递增，所有惯性数值必须为有限浮点数。清单中禁止任何包含
`topic` 的字段，避免把中间件命名重新变成产品合同。
