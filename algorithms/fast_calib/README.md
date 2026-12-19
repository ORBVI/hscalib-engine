# FAST-Calib2

本分支用于 **Orbvi 4VL 工位 B：四颗三球模型鱼眼 + MID360**。工位 A 的相机内外参固定，所有相机和场景联合求一个 `T_cam0_lidar`，再推导四颗相机的 FAST-LIVO2 `Rcl / Pcl`。内部和输出平移使用米；原始 `camera_config.yaml` 的 `TwcN` 表示 `T_cam0_camN`，平移从毫米自动换算为米。

当前流程是 **单场景提取 `scene.json` → 合并场景 JSON → 联合求解并检查质量 → 导出四相机结果**。单场景报告只表示提取和初值检查，不是最终标定验收。在 hscalib-engine 中由 `scripts/fast_native.py` 以 JSON 参数调用（见仓库根目录 README）。

## LiDAR-Camera Extrinsic Calibration with Reflective Annular Targets

FAST-Calib2 extends [FAST-Calib](https://github.com/hku-mars/FAST-Calib) to LiDAR-camera modules that were previously hard to calibrate due to **low-quality point clouds**. With a custom-designed reflective annular calibration target, it enables robust center extraction on **large-spot solid-state and mechanical LiDARs**, including Mid360, Avia, Ouster, XT32, JT128, Airy, E1R, and Adaps Photonics Spad LiDAR.

**Key highlights include:**

1. A self-designed 3D reflective annular calibration target that avoids center extraction errors caused by hole-edge inflation and bleeding artifacts in previous circular-hole calibration boards.
2. A robust concentric-circle fitting method that uses the fixed inner and outer annulus radii as geometric constraints.
3. Automatic calibration board ROI extraction without manual pass-through tuning.
4. Geometry and radius quality checks for extracted annulus centers.
5. Extrinsic initialization without initial parameters; this Orbvi branch then jointly solves all scenes with a fixed camera rig.

📬 For further assistance or inquiries, please feel free to contact Chunran Zheng at zhengcr@connect.hku.hk.


## 1. Prerequisites

需要 C++17、CMake ≥3.16、OpenCV ≥ 4.5（含 ArUco）、Eigen3、Ceres 和 PCL 1.10+；测试需要 GTest。构建和运行都不依赖 ROS。

**OpenCV version.** ArUco detection has been verified with OpenCV 4.2 (Ubuntu 20.04), 4.5.4 (Ubuntu 22.04, all 15 historical field stops) and 4.13. With OpenCV 4.14 (Homebrew `opencv@4`, December 2026), one field image lost the two markers closest to the lower image edge (2 of 4 found), while 4.2 and 4.13 found all 4. CMake requires 4.5 or newer and warns when it finds 4.14 or newer. `report.json` records the version used (`opencv_version`). Packaged builds must ship a pinned OpenCV from the verified range. Field images cannot go into this public repository, so there is no regression fixture for this.

**Determinism.** Voxel down-sampling emits voxels in key order rather than hash-map order. RANSAC (PCL, fixed seed) samples by point index, and libc++, libstdc++ and MSVC iterate hash maps differently, so before this change the same input gave different board planes and centres on different platforms (up to about 10 mm per stop). This is a determinism fix, not an algorithm change: results differ from earlier builds within the same noise, and repeated runs on one platform are identical. On the 15 historical field stops, the LiDAR board centres from macOS (libc++) and Ubuntu 22.04 (libstdc++) agree to 0.1 µm. Camera corners still depend on the OpenCV version: 4.5.4 and 4.14 differ by up to 4.6 px. That is why packaged builds pin OpenCV.

**Image size.** `camera_width` / `camera_height` default to 0, meaning "the input image's size". The station A camera config does not record its calibration resolution. Field images are 1280×1088, earlier ones 1280×1080. An explicit value is still checked against the image, and the principal point must lie inside the image.

```bash
cmake -S . -B build/orbvi -DBUILD_TESTING=ON
cmake --build build/orbvi -j4
ctest --test-dir build/orbvi --output-on-failure
```

可选的真实数据回归通过 `ORBVI_REFERENCE_DATA`、`ORBVI_CORNERS_JSON`、`ORBVI_JOINT_JSON` 指定数据目录与夹具。

## 2. Calibration Target

FAST-Calib2 uses four reflective annuli and four visual markers on one board. The annuli are used by LiDAR center extraction, while the visual markers are used by the camera pipeline.

Materials:

- Board: PVC
- Reflective annulus stickers: 3M engineering-grade reflective film


DIY Calibration Target Tips:

1. Fabricate the board based on the schematic (`pics/FAST-Calib2_board.pdf`). Ensure a minimum thickness of 1 cm to avoid bending.
2. Apply reflective annulus stickers to the designated ring positions on the fabricated board.

## 3. Method Overview

Both LiDAR pipelines first **locate the calibration board automatically**, fit the board plane, and align the plane to `Z=0`. Center extraction is then performed in the aligned board frame.

Solid-state LiDAR pipeline:

1. Extract high-reflectivity annulus points on the fitted board plane.
2. Cluster the extracted annulus points.
3. Fit robust single circles as the default center estimate.
4. Optionally extract annulus boundary points and fit fixed inner/outer radius concentric circles.
5. Select the best result by checking four-center geometry consistency against the known target geometry.

Mechanical LiDAR pipeline (upstream algorithm, kept in `src/lidar_detect.hpp`; this fork only reads the SDK station B export of a Livox Mid360, so the input is always solid-state and this pipeline is not reachable from `fast_calib`):

1. Use LiDAR ring order within each scan to find intensity transition points on the annulus boundary.
2. Try both interpolated boundary points and high-reflectivity-side boundary points.
3. Cluster the extracted boundary points.
4. Fit fixed inner/outer radius concentric circles.
5. Select the best result by checking four-center geometry consistency against the known target geometry.

The final quality checks include center-to-center geometry error and annulus radius consistency.

## 4. Orbvi 运行入口

准备对应同一静止板位姿的点云导出目录（SDK 工位 B 导出，`hscalib-b-export-v1`，含 `export.json` 和原始 Livox 帧）和 1280×1080 原始鱼眼图，并读取该设备工位 A 的原始相机配置。旧版圆孔板数据不能用于 FAST-Calib2 的反光圆环前端。

单场景提取：参数文件是一个 JSON/YAML 对象，键名与 `config/qr_params.yaml` 相同，另加 `camera_config_path`、`camera_name`、`image_path`、`lidar_export_dir` 和 `output_path`：

```bash
build/orbvi/fast_calib --params /data/board-calib/cam0_scene1.json
```

每次运行写独立目录，成功时生成 `scene.json`；原先发布到 RViz 的调试点云写为同目录 `debug/*.pcd`。采集至少三个独立场景后，将日志打印的实际运行目录填入合并命令，再运行联合后端：

```bash
python3 -I tools/merge_scene_inputs.py \
  /data/board-calib/output/run_scene1/scene.json \
  /data/board-calib/output/run_scene2/scene.json \
  /data/board-calib/output/run_scene3/scene.json \
  --output /data/board-calib/combined.json

build/orbvi/rig_calib \
  --input /data/board-calib/combined.json \
  --output /data/board-calib/joint-output \
  --serial orbvi-4vl-001
```

旧的追加圆心文本和“取最后三条”流程已删除。相机圆心按码槽对应，雷达中心通过 24 种排列建立对应，不依赖板子正装或雷达安装朝向。联合求解只在 manifest 给出 `thresholds` 时判定合格：此时报告带 `quality_gate: applied`、`passed`，有门限不过则退出 6、不导出外参文件；未给出时报告为 `quality_gate: not_requested`，各指标只给数值（`gated: 0`），求解成功即退出 0 并导出各相机的 `cam<i>_livo2.yaml`，是否合格由调用方判断。门限字段及引擎默认值见 `../../examples/fast/quality-limits.json`（`{}` 表示全部用默认值）。雷达到 IMU 的外参 `T_imu_lidar`（4×4，米）也由调用方在 manifest 或提取配置里给出，报告随之给出 `T_cam0_imu`；不给则不输出 IMU 外参。MID-360 的名义值见 `../../examples/fast/mid360-lidar-imu.json`。

板尺寸当前沿用默认值，实测尺寸和新圆环板真实数据验收仍待完成。12 场景旧数据的留一最大旋转变化约 `0.101674°`，超过默认 `0.1°` 门限，会如实判失败；数值回归通过不等于生产标定通过。

调试点云可用任意 PCD 查看器（如 `pcl_viewer`、CloudCompare）打开，或用 `fast_visualize` 生成投影证据图。
