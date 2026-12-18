[English](README.md) | 中文简体

# TSCM-Calib

基于`Triple Sphere Camera Model`的多相机标定工具。

## Dependence

* OpenCV

  在ubuntu下安装： `sudo apt install libopencv-dev`.

* Ceres-Solver

  在ubuntu下安装： `sudo apt install libceres-dev`.

## build

```bash
mkdir build
cd build
cmake ..
make
```

## Usage

### 原生 C++ 库入口

`calibration_solver.hpp` 提供 `tscm::Calibrate(CalibrationOptions)`，返回四路
内参、图像尺寸、双向 4×4 外参（平移毫米）、检测/共视数和重投影误差。
PIC `tscm_calibration_core` 包含完整检测、单目与联合求解源码，SDK 可直接
编入动态/静态算法库；headless CLI 也调用同一入口，不启动 Python/ROS/子进程。
`CalibrationYaml` / `CalibrationReport` 在内存中序列化结果；库不负责写文件。
SDK 层另外提供不覆盖已有路径的显式保存和物理编号映射。

输入原图只读，保持现有角点精化算法。逻辑角色 front/right/rear/left 不变，
`role_directories` 可配置目录名，不假定物理编号。最多选择 2000 组同步图；
棋盘内角点各轴 3..32、一奇一偶；格长至少 2 mm，内部精化画布每轴最多 4096
像素；输入图各轴至少 32 像素、最多 16×1024×1024 像素，同一角色尺寸一致。
每路至少三次检测，四相邻对均需共视；这是数值前置条件，不是生产精度门槛。

非法输入抛出 `invalid_argument`，求解不可用/结果非法抛出 `runtime_error`。
并发任务明确报 `calibration_busy`，单任务使用四个单目 worker。
预览状态归 GUI 调用方持有，库任务没有全局预览图或 Qt 依赖。

输入数据集按逻辑角色组织，四路同步图片必须具有相同文件名 stem：

```text
dataset/frames/front/*.pgm
dataset/frames/right/*.pgm
dataset/frames/rear/*.pgm
dataset/frames/left/*.pgm
```

无界面批处理示例：

```bash
./TSCM_Calib --dataset /path/to/dataset \
  --target-cols 11 --target-rows 8 --square-size-mm 50 \
  --max-images 600 --headless
```

默认输出为数据集下的 `results/tscm_physical.yaml` 和
`results/tscm_report.json`。v3 YAML 显式声明
`transform_convention: T_A_B_maps_B_into_A` 和毫米单位。每台相机同时输出
`T_camera_rigN`（把 rig 坐标变换到相机坐标）及其逆变换
`T_rig_cameraN`；板端历史兼容键 `TwcN` 明确定义为
`T_rig_cameraN` 的别名。也可以用 `--output`、`--report` 覆盖输出路径。

`EpipolarRecity`文件夹下是用于四目鱼眼相机极线校正的小工具，对应于了论文[OmniVidar](https://openaccess.thecvf.com/content/CVPR2023/papers/Xie_OmniVidar_Omnidirectional_Depth_Estimation_From_Multi-Fisheye_Images_CVPR_2023_paper.pdf)的3.2小节。

> Note: 未使用 `--headless` 时会显示实时角点窗口，按 `Esc` 或直接关闭窗口退出显示。

> Note: 前右、右后、后左、左前四个相邻重叠区都必须存在共视棋盘帧；缺少任一边时工具明确失败，不输出部分链。

> Note: 相机模型的投影方程和逆投影方程可以参考这篇论文： [OmniVidar](https://openaccess.thecvf.com/content/CVPR2023/papers/Xie_OmniVidar_Omnidirectional_Depth_Estimation_From_Multi-Fisheye_Images_CVPR_2023_paper.pdf).
