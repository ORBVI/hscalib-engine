# Kalibr ROS-free companion

这个目录承载 ORBVI SDK 使用的 Kalibr ROS-free 迁移版本。上游 Kalibr 提交
`94bb843` 仅作为数值行为基线；生产 companion 不读取 ROS bag，不接收 ROS
topic，不依赖 `roscore`、`rosbag`、`rospy`、`roslib` 或 catkin。

当前已经冻结 `orbvi-kalibr-rosfree-dataset-v1` 数据合同，并完成目录图像、
CSV IMU reader 到原 Kalibr 相机-IMU 数值核心的注入入口。数值核心用
`stream_id` 路由，不再要求 ROS topic；旧 rosbag reader 只在旧 CLI 被调用时
延迟加载。standalone CMake 已能在 Ubuntu 20.04 / Python 3.8 下编译核心库和
10 个 Python 扩展，并通过构建树、安装树的相机-IMU入口导入验证。真实数据
数值回归仍在迁移，本阶段不会向板端写入结果。

运行合同测试：

```bash
python3 -W error::ResourceWarning -m unittest discover -s rosfree/tests -v
```

本地无 ROS 原生构建（基础镜像默认 `ubuntu:20.04`，可用 `--build-arg BASE_IMAGE=<镜像源>/ubuntu:20.04` 改用内部镜像源）：

```bash
docker build \
  -f rosfree/docker/native-build.Dockerfile \
  -t kalibr-rosfree-native-build:ubuntu20.04 \
  .
docker run --rm \
  -v "$PWD:/source:ro" \
  -v kalibr-rosfree-native-build-cache:/build \
  kalibr-rosfree-native-build:ubuntu20.04 \
  /source/rosfree/scripts/build_native.sh /build /build/install
```

`build_native.sh` 会依次执行 Release 配置、10 个扩展的导入 smoke、安装和
安装树导入。安装树验证不设置 `LD_LIBRARY_PATH`，扩展通过相对 RPATH 找到
`libkalibr_native_core.so`。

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
