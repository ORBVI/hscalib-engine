# tools/reference — Python 参考实现

用于给 C++ 改造对数。参考数据目录（`camera_config.yaml`、`calib_data/`、`output/`）不随仓库提供，下文记为 `<reference-data>`。

依赖：numpy、scipy、opencv-python ≥ 4.7（自带 `cv2.aruco.ArucoDetector`；旧版本会自动回退到 `detectMarkers`）。运行时加 `-I`，脚本会自己把所在目录加入导入路径。

## 预期输出（数据：`<reference-data>`，2026-10-14 跑出）

### `ts_model.py camera_config.yaml`

4 颗相机在 0–115° 入射角内，投影—反投影往返误差 ≤ 1.3e-6°。

### `board_pose_check.py`

见计划文档第 7 节的表。要点：4 码联合 RMS 0.54–1.18 px，单码 RMS 0.12–0.33 px（cam3_scene1 为 0.66），码间距相对码边长的最佳比例 1.007–1.023。

### `check_center_records.py`

- cam0：6 条记录，3 个唯一场景（3 条重复）；cam2：4 条记录，3 个唯一场景。
- 去重后重算的结果与存档结果一致（0.000°，0.0 mm）。
- 相机间一致性：旋转差 0.66 / 0.70 / 0.82 / 0.77°；雷达链路推出的基线 111.2 / 103.6 / 113.9 / 105.1 mm，鱼眼外参为 95.1 / 95.7 / 95.2 / 95.4 mm。

### `joint_solve_reference.py`

- 12 个场景全部配对成功（记录与图像预测圆心的最大偏差 0.8–3.0 mm）。
- `T_cam0_lidar` 1σ：旋转约 0.07°，平移约 0.9–1.3 mm。
- 推导出的各相机 `Rcl / Pcl` 与独立标定结果相差：cam0 0.90° / 18.9 mm，cam1 0.46° / 11.4 mm，cam2 0.88° / 15.9 mm，cam3 0.15° / 9.5 mm。
- 每场景角点 RMS 0.64–1.24 px；雷达孔心残差平均 5.4–12.8 mm，最大 17.0 mm。
- 留一场景：旋转最多变 0.102°，平移最多变 1.7 mm。

## 参数

- `--marker-size`、`--half-width`、`--half-height`：板子尺寸（米），默认 0.20 / 0.55 / 0.35。拿到实测值后用实测值重跑，并更新上面的基准。
- `joint_solve_reference.py` 的 `--sigma-px`（默认 1.0）和 `--sigma-lidar`（默认 0.005 m）是残差权重。
