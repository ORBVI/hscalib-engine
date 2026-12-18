# Kalibr ROS-free companion

这个目录承载 ORBVI SDK 使用的 Kalibr ROS-free 迁移版本。上游 Kalibr 提交
`94bb843` 仅作为数值行为基线；生产 companion 不读取 ROS bag，不接收 ROS
topic，构建和运行都不依赖 ROS。

当前已经冻结 `orbvi-kalibr-rosfree-dataset-v1` 数据合同，并完成目录图像、
CSV IMU reader 到原 Kalibr 相机-IMU 数值核心的注入入口。数值核心用
`stream_id` 路由，不再要求 ROS topic；上游 CLI 使用的读取器（数据集目录或经
纯 Python `rosbags` 读取的 bag）只在 CLI 被调用时延迟加载。standalone CMake 在 Ubuntu 22.04 / Python 3.10 与 macOS（conda-forge）上原生编译核心库和
10 个 Python 扩展，并通过构建树、安装树的相机-IMU入口导入验证。真实数据
数值回归仍在迁移，本阶段不会向板端写入结果。

运行合同测试：

```bash
python3 -W error::ResourceWarning -m unittest discover -s rosfree/tests -v
```

原生构建（无 ROS、无容器）。依赖声明在 `rosfree/deps/`：

- `apt-ubuntu-22.04.txt`：Ubuntu 22.04 的系统包（工具链、Boost、Eigen、OpenCV、SuiteSparse、
  TBB、BLAS/LAPACK，以及 CLI 运行所需的 NumPy、SciPy、matplotlib、PyYAML、OpenCV、python-igraph）；
- `requirements.txt`：系统源不提供的 Python 包（`rosbags>=0.9.20`，纯 Python 读写 ROS1 bag 文件）；
- `environment.yml`：macOS（也可用于 Linux）的 conda-forge 前缀，同时包含上面两类依赖。

Ubuntu 22.04（在 `algorithms/kalibr` 下执行）：

```bash
sudo apt-get update
sed 's/#.*//' rosfree/deps/apt-ubuntu-22.04.txt | xargs sudo apt-get install -y --no-install-recommends
python3 -m pip install --user -r rosfree/deps/requirements.txt
rosfree/scripts/build_native.sh build/rosfree-native build/rosfree-native/install
```

macOS（arm64 / x86_64）：

```bash
conda env create -p ./.env -f rosfree/deps/environment.yml   # 更新：conda env update -p ./.env -f rosfree/deps/environment.yml --prune
./build_macos.sh                                             # 构建到 build/macos，安装到 build/macos/install
```

`build_native.sh` 与 `build_macos.sh` 都会依次执行 Release 配置、10 个扩展的导入 smoke、安装和
安装树导入。安装树验证不设置 `LD_LIBRARY_PATH` / `DYLD_LIBRARY_PATH`，扩展通过相对 RPATH
（Linux `$ORIGIN`，macOS `@loader_path`）找到 `libkalibr_native_core`。

安装 wheel 后的候选标定命令为：

```bash
kalibr_calibrate_imu_camera_rosfree \
  --dataset <prepared-dataset> \
  --cams <camchain.yaml> \
  --imu <imu.yaml> \
  --target <target.yaml> \
  --output <candidate-result-dir>
```

命令只接受 SDK 落盘数据集，不包含 `--bag` 或 topic 参数。结果目录必须位于
数据集目录之外；输出 run report 的 `installed` 固定为 `false`。

边界约束：

- 采集由 ORBVI Host SDK 完成；companion 只消费落盘后的不可变数据集。
- 输入必须包含 8 路虚拟相机和一条 `imu_stream`，不使用 topic 名作为路由。
- 时间戳单位固定为纳秒，同一数据集必须使用同一时间域。
- 四个物理角色固定为 `front/right/rear/left`，硬件 ID 可由 SDK 布局配置。
- 计算结果只写候选目录，不执行板端安装或覆盖。

许可证：Kalibr 主体为 BSD-3-Clause（`../LICENSE`），`aslam_incremental_calibration/`、
`aslam_optimizer/sparse_block_matrix/`、`aslam_backend` 的线性求解器选项与 `Optimizer2.tpp`、
`sm_kinematics` 的 `EulerAnglesZXY` 为 LGPL-3.0-or-later（`../COPYING.LESSER`）。分发
`libkalibr_native_core` / Python 扩展的二进制时须随附许可证文本、提供 LGPL 部分的对应源码
（或书面提供承诺）并保持其为可替换的共享库，详见 `../README.md#license` 与 `../../UPSTREAM.md`。
