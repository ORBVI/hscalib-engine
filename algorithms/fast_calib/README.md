# FAST-Calib2

本分支用于 **Orbvi 4VL 工位 B：四颗三球模型鱼眼 + MID360**。工位 A 的相机内外参固定，所有相机和场景联合求一个 `T_cam0_lidar`，再推导四颗相机的 FAST-LIVO2 `Rcl / Pcl`。内部和输出平移使用米；原始 `camera_config.yaml` 的 `TwcN` 表示 `T_cam0_camN`，平移从毫米自动换算为米。

当前流程是 **ROS 单场景提取 `scene.json` → 合并场景 JSON → 联合求解并检查质量 → 导出四相机结果**。单场景报告只表示提取和初值检查，不是最终标定验收。在 hscalib-engine 中由 `scripts/fast_native.py` 以 JSON 参数调用（见仓库根目录 README）。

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

当前纯 C++ 核心需要 C++17、CMake ≥3.16、OpenCV 4（含 ArUco）、Eigen3 和 Ceres；测试需要 GTest。ROS 入口还需要现有 ROS1 catkin、rosbag、PCL 和 Livox 消息依赖。

不依赖 ROS 的后端构建：

```bash
cmake -S . -B build/orbvi -DFAST_CALIB_WITH_ROS=OFF -DBUILD_TESTING=ON
cmake --build build/orbvi -j4
ctest --test-dir build/orbvi --output-on-failure
```

可选的真实数据回归通过 `ORBVI_REFERENCE_DATA`、`ORBVI_CORNERS_JSON`、`ORBVI_JOINT_JSON` 指定数据目录与夹具。目标 ROS 环境使用 `catkin_make --pkg fast_calib -DFAST_CALIB_WITH_ROS=ON`。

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

Mechanical LiDAR pipeline:

1. Use LiDAR ring order within each scan to find intensity transition points on the annulus boundary.
2. Try both interpolated boundary points and high-reflectivity-side boundary points.
3. Cluster the extracted boundary points.
4. Fit fixed inner/outer radius concentric circles.
5. Select the best result by checking four-center geometry consistency against the known target geometry.

The final quality checks include center-to-center geometry error and annulus radius consistency.

## 4. Orbvi 运行入口

准备对应同一静止板位姿的反光圆环板 rosbag 和 1280×1080 原始鱼眼图，并读取该设备工位 A 的原始相机配置。上游示例数据仍可从 [Google Drive](https://drive.google.com/drive/folders/1VnMCsGj3Gat7dxe6IION0SfS7jYNMw1g?usp=sharing) 获取；相机侧验证需使用与图像对应的三球参数。旧版圆孔板 bag 不能用于 FAST-Calib2 的反光圆环前端。

显式传入单场景文件和相机名称：

```bash
roslaunch fast_calib calib.launch \
  camera_config_path:=/var/lib/board-calib/camera_config.yaml \
  camera_name:=cam0 \
  image_path:=/data/board-calib/cam0_scene1.jpg \
  bag_path:=/data/board-calib/cam0_scene1.bag \
  lidar_topic:=/livox/lidar \
  output_path:=/data/board-calib/output \
  rviz:=false publish_debug:=false
```

每次运行写独立目录，成功时生成 `scene.json`。采集至少三个独立场景后，将日志打印的实际运行目录填入合并命令，再运行联合后端：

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

ROS 包装入口使用同一个后端，必须显式传入场景清单：

```bash
roslaunch fast_calib multi_calib.launch \
  input_manifest_path:=/data/board-calib/combined.json \
  output_path:=/data/board-calib/joint-output \
  device_serial:=orbvi-4vl-001 rviz:=false
```

旧的追加圆心文本和“取最后三条”流程已删除。相机圆心按码槽对应，雷达中心通过 24 种排列建立对应，不依赖板子正装或雷达安装朝向。最终只有联合报告 `stage=joint_calibration` 且 `passed=1` 时才导出 `cam0_livo2.yaml` 至 `cam3_livo2.yaml`。

板尺寸当前沿用默认值，实测尺寸和新圆环板真实数据验收仍待完成。12 场景旧数据的留一最大旋转变化约 `0.101674°`，超过默认 `0.1°` 门限，会如实判失败；数值回归通过不等于生产标定通过。

Typical multi-scene target placement:


## 5. Standalone LiDAR Center Extraction Test

<details>
<summary>Show Unit Test Usage</summary>

The repository also provides a LiDAR-only test tool for checking annulus center extraction before running full camera-LiDAR calibration.

Load parameters:

```bash
rosparam load config/qr_params.yaml /
rosparam set /output_path "$(rospack find fast_calib)/output"
```

Run solid-state LiDAR data:

```bash
rosrun fast_calib lidar_center_test calib_data/avia/left.bag /livox/lidar solid
rosrun fast_calib lidar_center_test calib_data/avia/mid.bag /livox/lidar solid
rosrun fast_calib lidar_center_test calib_data/avia/right.bag /livox/lidar solid
```

Run mechanical LiDAR data:

```bash
rosrun fast_calib lidar_center_test calib_data/hesai-jt128/left.bag /lidar_points mech
rosrun fast_calib lidar_center_test calib_data/hesai-jt128/mid.bag /lidar_points mech
rosrun fast_calib lidar_center_test calib_data/hesai-jt128/right.bag /lidar_points mech
```

The test tool writes:

- `*_centers.txt`: extracted annulus center coordinates
- `*_debug_cloud.pcd`: board point cloud, annulus points, boundary points, and center markers for visualization

Debug PCD colors:

- Board points: intensity color map
- Annulus points: green
- Solid-LiDAR boundary points: red
- Centers: white spheres

</details>
