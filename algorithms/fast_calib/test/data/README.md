`camera_config.yaml` 是 2026-10-14 从参考数据目录固定的数值测试样本，供三球投影 golden 和 mm→m/外参方向回归使用，让基础测试不依赖相邻仓库。它不能作为其他设备的运行参数；实际标定仍直接读取该设备的 `/var/lib/board-calib/camera_config.yaml`。

12 张原始图和圆心记录没有复制进仓库。真实数据的 BoardPose/联合标定对照由 `ORBVI_CORNERS_JSON`、`ORBVI_JOINT_JSON` 或测试环境变量显式启用。
