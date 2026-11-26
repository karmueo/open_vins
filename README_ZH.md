# OpenVINS 中文使用说明（RK3576 / ROS 2 Humble）

本仓库支持 MCAP 离线计算并导出 TUM 轨迹、RAW 原始采集目录离线计算、MCAP 按采集速度回放，以及 ROS 2 在线订阅。当前文档针对 **RK3576 开发板（ARM64 / `aarch64`，Ubuntu 22.04.5 LTS）+ ROS 2 Humble** 环境编写；`ov_core`、`ov_init`、`ov_msckf`、`ego_msgs` 与 `openvins_slam` 均已适配 ROS 2 Humble（同时保留 Jazzy 编译兼容）并在板端实测构建及回归测试通过。以下均从仓库根目录操作，`/path/to/...` 须替换为实际路径。系统不包含回环与全局优化，轨迹会累积漂移，稀疏点不是持久地图；绝对精度需另行评测。

## 1. 环境与构建

### 1.1 当前板端环境与依赖安装

当前 RK3576 开发板实测环境信息：

- **硬件与系统**：`aarch64`（8 核 ARM64，约 3.8 GiB 内存，无 Swap），Ubuntu 22.04.5 LTS（Jammy）
- **ROS 2 发行版**：ROS 2 Humble（`/opt/ros/humble`）
- **系统已安装基础库**：OpenCV 4.5.4（`/usr/lib/aarch64-linux-gnu/cmake/opencv4`）、Boost 1.74.0（`/usr/lib/aarch64-linux-gnu/cmake/Boost-1.74.0`）、Eigen 3.4.0（`/usr/include/eigen3`）、yaml-cpp 0.7.0、`ros-humble-cv-bridge`、`ros-humble-rviz2`、`ros-humble-rosbag2`、`python3-colcon-common-extensions`

在当前环境下构建前，需先补齐尚未安装的依赖包（若板端 `/etc/apt/sources.list.d/ros2.list` 默认指向 `mirrors.tuna.tsinghua.edu.cn` 且直连 TLS 握手失败，先切换为阿里云 ROS 2 镜像源）：

```bash
sudo sed -i 's|mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu|mirrors.aliyun.com/ros2/ubuntu|g' /etc/apt/sources.list.d/ros2.list
sudo apt update
sudo apt install -y \
  libceres-dev \
  ros-humble-rosbag2-storage-mcap \
  ros-humble-compressed-image-transport \
  python3-pip
```

若需使用第 3.1 节的 `verify_mcap.py` 校验输出包，还需在系统 Python 中安装 MCAP 解析库：

```bash
python3 -m pip install --user mcap mcap-ros2-support
```

| 依赖项 | 用途 | 当前状态 / 说明 |
| --- | --- | --- |
| `libceres-dev` | Ceres Solver（`ov_init`、`ov_msckf`、`openvins_slam` 必需） | 板端默认未安装，需通过 `apt` 安装（2.0.0） |
| `ros-humble-rosbag2-storage-mcap` | `rosbag2` 的 MCAP 插件及 `mcap_vendor` | 板端默认未安装，安装时会拉取 `ros-humble-mcap-vendor` |
| `ros-humble-compressed-image-transport` | 解码 RViz2 回放的双目压缩图像 | 使用第 5 节的双目视频显示时需要 |
| `python3-pip`、`mcap`、`mcap-ros2-support` | `verify_mcap.py` 校验 MCAP 产物 | 板端默认未安装，仅校验脚本需要 |

### 1.2 配置 Swap、加载 ROS 2 Humble 与构建工作区

`ov_core`、`ov_init`、`ov_msckf` 的默认 `CMakeLists.txt` 启用了 `-O3 -g3` 编译选项，处理 Eigen/OpenCV/Ceres 模板时内存占用较高；在 RK3576 板端（约 3.8 GiB 内存、默认无 Swap）直接多核并发编译容易耗尽内存死机，且默认 `colcon` 状态栏刷新插件在特定情况下会抛出 `status.py` `NoneType` 异常。

构建前建议先挂载 4 GiB Swap，并使用单线程 + 顺序执行器 + 直出日志构建：

```bash
# 1. 创建并启用 4 GiB Swap（若已配置可跳过）
sudo fallocate -l 4G /swapfile
sudo chmod 600 /swapfile
sudo mkswap /swapfile
sudo swapon /swapfile
free -h

# 2. 加载 ROS 2 Humble 环境
source \
  /opt/ros/humble/setup.bash
```

> 如需重启后自动挂载该 Swap，可执行 `echo '/swapfile none swap sw 0 0' | sudo tee -a /etc/fstab`。若此前编译中途死机或中断，重编前建议先清理残留目录：`rm -rf build install log`。

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| 脚本路径（位置参数） | 指定环境脚本 | 输入文件 | 必填，无默认值；此处为 Humble 或下文工作区的 `setup.bash` |

```bash
# 构建处理节点及自定义消息接口（包含离线 MCAP/RAW 与在线订阅全部包）
MAKEFLAGS=-j1 colcon build \
  --packages-up-to openvins_slam ego_msgs \
  --executor sequential \
  --event-handlers console_direct+ status- \
  --cmake-args \
  -DOpenCV_DIR=/usr/lib/aarch64-linux-gnu/cmake/opencv4 \
  -DBoost_DIR=/usr/lib/aarch64-linux-gnu/cmake/Boost-1.74.0 \
  -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DPYTHON_EXECUTABLE=/usr/bin/python3
```

如果仅使用在线订阅节点（第 4.2 节），也可将 `--packages-up-to` 改为 `ov_msckf ego_msgs`。OpenCV 路径用于与系统 `ros-humble-cv-bridge` 保持一致（`aarch64` 架构路径）；构建说明背景参考[包说明](openvins_slam/README.md#构建)。

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `MAKEFLAGS`（环境变量） | 限制 Make 并行编译任务数 | 行为控制项 | 未设置时按构建环境决定；RK3576（3.8 GiB 内存）建议 `-j1` |
| `--packages-up-to` | 选择目标包及依赖 | 输入值 | 全量构建用 `openvins_slam ego_msgs`；仅在线节点用 `ov_msckf ego_msgs` |
| `--executor` | 选择 colcon 包调度器 | 行为控制项 | 板端建议 `sequential`（逐包顺序编译，避免多包并发占用内存） |
| `--event-handlers` | 控制 colcon 日志输出处理器 | 行为控制项 | `console_direct+ status-` 实时输出编译日志并禁用状态栏处理器 |
| `--cmake-args` | 向 CMake 传递后续参数 | 输入值 | 未指定时不额外传参 |
| `-DOpenCV_DIR`（CMake 配置项） | 指定 OpenCV CMake 配置目录 | 输入目录 | 板端 ARM64 系统路径为 `/usr/lib/aarch64-linux-gnu/cmake/opencv4` |
| `-DBoost_DIR`（CMake 配置项） | 指定 Boost CMake 配置目录 | 输入目录 | 板端 ARM64 系统路径为 `/usr/lib/aarch64-linux-gnu/cmake/Boost-1.74.0` |
| `-DPython3_EXECUTABLE`、`-DPYTHON_EXECUTABLE`（CMake 配置项） | 指定 Python 解释器 | 输入文件 | 未设置时由构建配置查找；板端为 `/usr/bin/python3` |

```bash
# 加载已构建的工作区
source \
  install/setup.bash
```

每个新终端都要在仓库根目录先加载 `/opt/ros/humble/setup.bash`，再加载 `install/setup.bash`；`source` 参数见上表。

## 2. 输入约定

MCAP 流程使用 `/stereo/image_raw`（`sensor_msgs/msg/CompressedImage`，横向拼接，左半 cam0、右半 cam1）和 `/imu`（`sensor_msgs/msg/Imu`，角速度 rad/s、加速度 m/s²）。准备含双目 fisheye 内参、`T_cam_imu`、`resolution`、IMU 偏置及噪声的 `calib.yaml`；程序将平移 mm 转 m、陀螺偏置 deg/s 转 rad/s，字段要求见[标定加载实现](openvins_slam/src/calibration.cpp)。在线订阅使用原始图像和另一套配置，见第 4.2 节。

**换数据包必须重新核对 IMU 时间偏移。** 下文 `imu_time_offset_sec:=0.025` 仅为 EGO `job_004.mcap` 示例：原标定约 −5.089 ms 曾导致发散，独立诊断范围约 +25～30 ms，依据见[包说明](openvins_slam/README.md#参数)。未显式传入时使用 `ROS.ImuTimeOffsetSec`，标定未设置时为 `0.0`。发散时先检查时间偏移，再检查外参与偏置约定。

## 3. 离线计算

### 3.1 MCAP 离线计算

先编辑 [slam_from_bag.yaml](openvins_slam/config/slam_from_bag.yaml) 中 `slam_from_bag.ros__parameters` 下的配置（如需降分辨率和更轻量特征预算以适配 RK3576 算力，也可直接使用 [fast_config.yaml](openvins_slam/config/fast_config.yaml)），再从仓库根目录启动。设置 `rviz2: true` 可同时打开 RViz2，不改变 `realtime` 指定的处理速度。

**显式指定输出目录时，同名旧 MCAP 和轨迹会在成功结束时被原子替换，需保留时先另存。** 输出包保留全部原始消息并追加结果，请预留大于输入包的磁盘空间。省略 `outdir` 时自动创建带时间的结果目录。TUM 始终保存；仅在 `save_mcap=true` 时保存 MCAP。节点默认 `save_mcap=true`、`rviz2=false`。

```bash
# 使用源码目录中的 YAML，离线处理 MCAP 并导出 TUM 轨迹
ros2 launch openvins_slam slam_from_bag.launch.py \
  config:="$(pwd)/openvins_slam/config/slam_from_bag.yaml" \
  in_bag:=/path/to/job_002.mcap
```

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `config` | 选择 ROS 2 参数 YAML | 输入文件 | 默认包安装目录的 `config/slam_from_bag.yaml` |
| `in_bag` | 指定输入 MCAP | 输入文件 | 必填，必须是存在的普通文件 |
| `cameras` | 指定相机与 IMU 标定 | 输入文件 | 选传；省略或为空时查找输入包同目录的 `calib.yaml`，找不到时报错 |
| `outdir` | 指定结果目录 | 输出目录 | 选传；省略或为空时创建 `<启动工作目录>/output/<输入包名>_<YYYYMMDDHHMMSS>`；显式指定时直接使用该目录 |

以上路径均支持绝对路径、相对启动工作目录的路径和 `~` 展开。可将 YAML 复制到其他位置后传给 `config`。省略该参数会读取安装副本；修改源码 YAML 后需重新构建安装，才能更新安装副本。上面的显式路径会直接读取编辑后的源码文件。

默认输出目录例如 `output/job_002_20261116143025`，输入包名去掉最后一个扩展名，时间使用启动时的系统本地时间。自动生成的目录已存在时会报错，避免同秒启动覆盖结果。自动生成目录仅适用于本节 launch；直接运行节点和 `bag_slam.launch.py` 仍要求显式传入 `outdir`。

旧 launch 参数 `params_file` 已改为 `config`。`in_bag`、`cameras`、`outdir` 不再放入 YAML；旧参数或 YAML 中仍包含这些路径项时会报错并提示迁移。

#### YAML 配置项

文件采用 ROS 2 标准结构，不是相机标定文件，也不是 OpenVINS 的 `estimator_config.yaml`：

```yaml
slam_from_bag:
  ros__parameters:
    save_mcap: true
    rviz2: false
    realtime: false
```

结果名为 `openvins_<输入包名>_<配置文件名>_trajectory.txt`，可选 MCAP 为 `openvins_<输入包名>_<配置文件名>.mcap`，两者去掉最后一个扩展名。没有配置文件时配置名为空并保留下划线。旧输出参数已移除，详情见[包说明](openvins_slam/README.md)。

此处仅展示结构，完整配置见链接文件。YAML 仅存放处理参数。字符串空值写成 `""`，不要写成 YAML 的 `null`；布尔值使用 `true` / `false`，数值不加引号，秒数使用小数形式。

随包 [slam_from_bag.yaml](openvins_slam/config/slam_from_bag.yaml) 基于 EGO 800Hz `job_002.mcap` 调优（全分辨率跟踪、开启 ZUPT、`imu_time_offset_sec: -0.007`）。[fast_config.yaml](openvins_slam/config/fast_config.yaml) 采用 EuRoC 基线的视觉参数，开启半分辨率跟踪与 ZUPT（`half_resolution: true`、`try_zupt: true`），默认只保存轨迹（`save_mcap: false`），并沿用标定中的 IMU 时间偏移。换包必须重新核对标定与时间修正。下表“示例值”来自 `slam_from_bag.yaml`，“省略时”指删除对应键后节点采用的行为。

<a id="6-参数速查"></a>

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 示例值 / 省略时的行为 |
| --- | --- | --- | --- |
| `save_mcap` | 保存原始消息与结果 MCAP | 行为控制项 | 示例及省略时均为 `true`；设为 `false` 可仅保存轨迹 |
| `rviz2` | 启动 RViz2 | 行为控制项 | 示例及省略时均为 `false`；保持 `realtime` 速度，EOF 后保留画面 |
| `stereo_topic` | 压缩拼接双目话题 | 输入值 | 示例及省略时均为 `/stereo/image_raw`；必须非空且与 IMU 话题不同 |
| `imu_topic` | IMU 话题 | 输入值 | 示例及省略时均为 `/imu`；必须非空且与双目话题不同 |
| `realtime` | 按采集时间回放或尽快计算 | 行为控制项 | 示例及省略时均为 `false`；设为 `true` 时按时间回放，EOF 后保持展示并等待 Ctrl+C |
| `use_sim_time` | 使用 ROS 仿真时钟 | 行为控制项 | 示例 `false`；`realtime=true` 或 `rviz2=true` 时节点自动启用，并发布 `/clock` |
| `half_resolution` | 每目宽高减半后跟踪 | 行为控制项 | 示例 `false`（全分辨率）；省略时为 `true`（如 1920×1080 → 960×540）；RK3576 若追求更高帧率可设为 `true` |
| `apply_imu_bias` | 预减标定偏置 | 行为控制项 | 示例及省略时均为 `true`；输入已扣偏置时改为 `false` |
| `record_debug` | 将跟踪图与稀疏点写包 | 行为控制项 | 示例及省略时均为 `false`；开启会明显增大文件体积 |
| `record_points` | 将稀疏点写包 | 行为控制项 | 示例 YAML 中省略；省略时为 `true`；关闭点云录制须同时将 `record_debug` 设为 `false` |
| `imu_time_offset_sec` | 固定 IMU 时间修正，单位秒 | 输入值 | 调优示例 `-0.007`；省略时取标定的 `ROS.ImuTimeOffsetSec`，标定缺失时为 `0.0`；必须有限且在 `[-10, 10]` 内 |
| `try_zupt` | 零速度更新开关 | 行为控制项 | 示例 `true`；省略时继承估计器配置，当前为 `false` |
| `num_pts` | 运行阶段两目合计目标特征数 | 输入值 | 示例 `400`；省略时继承估计器配置，当前 `200`，每目分配 `floor(num_pts/2)` |
| `init_max_features` | 初始化阶段两目合计目标特征数 | 输入值 | 整数且至少 `15`；示例 `100`；省略时继承估计器配置，当前 `50`，每目分配向下取整的一半 |
| `max_clones` | 滑窗克隆数 | 输入值 | 示例 `15`；省略时继承估计器配置，当前 `11` |
| `max_slam` | 状态内 SLAM 特征上限 | 输入值 | 示例 `100`；省略时继承估计器配置，当前 `50`；允许 `0` |
| `max_slam_in_update` | 单批 SLAM 更新特征上限 | 输入值 | 示例 `50`；省略时继承估计器配置，当前 `25` |
| `max_msckf_in_update` | 单次 MSCKF 更新特征上限 | 输入值 | 示例 `80`；省略时继承估计器配置，当前 `40` |
| `fast_threshold` | FAST 检测阈值 | 输入值 | 示例 `20`；省略时继承估计器配置，当前 `20` |
| `grid_x` | 水平特征提取网格数 | 输入值 | 示例 `5`；省略时继承估计器配置，当前 `5` |
| `grid_y` | 垂直特征提取网格数 | 输入值 | 示例 `5`；省略时继承估计器配置，当前 `5` |
| `min_px_dist` | 跟踪分辨率下的最小特征间距 | 输入值 | 示例 `20.0`；省略时继承估计器配置，当前 `10`；有限正数向上取整为整数像素 |
| `calib_cam_intrinsics` | 在线相机内参标定 | 行为控制项 | 示例 `false`；省略时继承估计器配置，当前 `true` |
| `calib_cam_extrinsics` | 在线相机与 IMU 外参标定 | 行为控制项 | 示例 `false`；省略时继承估计器配置，当前 `true` |
| `calib_cam_timeoffset` | 在线相机与 IMU 时间偏移标定 | 行为控制项 | 示例 `false`；省略时继承估计器配置，当前 `true` |

数量参数须为整数：`init_max_features` 至少 15，`num_pts` 及克隆数至少 2，`max_slam` 至少 0，其余至少 1。网格数不能超过对应跟踪图像尺寸，像素间距不能超过跟踪图像短边。非法数值在输出创建前报错。IMU 内参、重力敏感项及动态初始化中的标定优化保持关闭。

随包调优配置已使用增强视觉约束。其他配置需要对照时，可将同一 `ros__parameters` 下的以下项改为实验值，其余项保留：

```yaml
num_pts: 400
init_max_features: 100
max_clones: 15
max_slam: 100
max_msckf_in_update: 80
```

需要复现历史固定标定行为时，将以下三项改为 `false`：

```yaml
calib_cam_intrinsics: false
calib_cam_extrinsics: false
calib_cam_timeoffset: false
```

外参在线标定开启时，相机位姿与协方差跟随估计状态，相机边使用动态 `/tf`；关闭时使用 `/tf_static`。固定时间修正作用于 IMU 计算副本，在线残差从零开始，原图像、结果及 TUM 时间戳不变。结束日志输出固定修正 `s`、残差 `d`、等效修正 `s-d` 和最终内外参，内参标明跟踪分辨率。

TUM 无表头，每行 `timestamp tx ty tz qx qy qz qw`，坐标系为 `odom → imu`，平移单位米；时间为图像原始 header 的绝对秒数，固定九位小数。每次有效视觉更新一行，初始化和跳过的图像无轨迹行。输出父目录自动创建；末尾缺少 IMU 覆盖的图像会报告并跳过。同时输出 MCAP 与 TUM 时先提交 MCAP，再提交轨迹，若最后一步失败，已完成的 MCAP 会保留，详见[包说明](openvins_slam/README.md#tum-格式与校验)。

成功的离线处理打印 `PERFORMANCE`：`average_fps` 包含读写解码，`slam_average_fps` 仅统计估计器调用耗时。更多依据见[节点实现](openvins_slam/src/main.cpp)、[参数处理](openvins_slam/src/runtime_options.cpp)及[轨迹写入实现](openvins_slam/src/trajectory_writer.cpp)。

#### 校验结果包

需已通过 `pip` 安装 Python `mcap` 与 `mcap-ros2-support`（见第 1.1 节）。

```bash
# 比较原始消息并检查结果包中的位姿、轨迹、里程计及 TF
ros2 run openvins_slam verify_mcap.py \
  /path/to/job_004.mcap \
  /path/to/openvins_job_004_slam_from_bag.mcap
```

通过时打印 `PASS: schemas, original messages, poses, trajectories, odometry, and TF`；依据见[校验脚本](openvins_slam/test/verify_mcap.py)。

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `source`（第一个位置参数） | 指定原始包 | 输入文件 | 必填，无默认值；MCAP 文件 |
| `output`（第二个位置参数） | 指定待校验结果包 | 输入文件 | 必填，无默认值；MCAP 文件 |
| `-h`、`--help` | 显示帮助 | 行为控制项 | 默认不启用 |

### 3.2 RAW 数据离线计算

无需预先打包 MCAP，可使用 `slam_from_raw.launch.py` 直接读取 `ego_data_collector` 保存的原始数据目录并导出 TUM 轨迹与可选 MCAP（实现见[原始数据读取](openvins_slam/src/raw_io.cpp)与[节点实现](openvins_slam/src/slam_from_raw.cpp)）：

- **目录约定**：`in_raw` 下需包含 `images/` 目录以及 `aligned/image_timestamps.txt`、`aligned/imu.csv`（也兼容直接放在 `in_raw/` 根目录）。
- **时间与文件绑定**：使用 `image_timestamps.txt` 的 `image_file` 定位 `images/` 下的图片，以 `cam_time_ns` 作为图片时间戳。首帧的 `ts_ns`、`stc_ns` 可为 `-1` 或 `NA`。程序按 `cam_time_ns` 与 `imu.csv` 的 `time_ns` 归并后送入 VIO。

```bash
# 使用源码目录中的 YAML，离线处理 RAW 目录并导出 TUM 轨迹与可选 MCAP
ros2 launch openvins_slam slam_from_raw.launch.py \
  config:="$(pwd)/openvins_slam/config/slam_from_bag.yaml" \
  in_raw:=/path/to/raw_dir \
  cameras:=/path/to/calib.yaml
```

> **RK3576 内存提示**：`cache` 默认为 `true`，会在启动时把全部压缩图片读入内存。RK3576 板载内存约 3.8 GiB 且无 Swap，处理较大的 RAW 数据集时建议显式追加 `cache:=false` 逐帧读图，以免内存不足。

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `config` | 选择 ROS 2 参数 YAML | 输入文件 | 默认包安装目录的 `config/slam_from_bag.yaml`；同时兼容 `slam_from_raw:` 与 `slam_from_bag:` 命名空间 |
| `in_raw` | 指定输入 RAW 数据目录 | 输入目录 | 必填，需包含 `images/` 与对齐后的时间/IMU 文件 |
| `cameras` | 指定相机与 IMU 标定 | 输入文件 | 选传；省略或为空时依次查找 `<in_raw>/calib.yaml` 与 `<in_raw>/../calib.yaml`，找不到时报错 |
| `outdir` | 指定结果目录 | 输出目录 | 选传；省略或为空时创建 `<启动工作目录>/output/<输入目录名>_<YYYYMMDDHHMMSS>`；显式指定时直接使用该目录 |
| `cache` | 预加载压缩图片 | 行为控制项 | 默认 `true`，启动时预读全部 JPEG/PNG；设为 `false` 时在计算中逐帧读图。两种模式均在启动时加载图片索引和 IMU |
| `save_mcap` | 保存原始消息与结果 MCAP | YAML 配置项 | 默认 `true`，在 `config` 选择的 YAML 中设为 `false` 时只保存 TUM 轨迹 |

`cache` 和 `save_mcap` 可写入所选 YAML 的 `ros__parameters`。启动时可追加 `cache:=false` 覆盖缓存设置。开启缓存需要容纳全部压缩图片的内存，图片在计算时按帧解码。

处理成功后查看 `PERFORMANCE` 中的 `slam_average_fps`。它用送入 OpenVINS 的双目帧数除以估计器处理相机和 IMU 的累计耗时，排除磁盘读取、预加载、图片解码、文件写入、ROS 发布和回放等待。一对双目图像计为一帧。

输出文件命名规则与 3.1 节一致：生成 `openvins_<输入目录名>_<配置文件名>_trajectory.txt`，当 `save_mcap: true` 时额外生成 `openvins_<输入目录名>_<配置文件名>.mcap`（包含原始 `/imu`、`/stereo/image_raw` 与 `/openvins/*` 结果话题；`record_points` 默认为 `true`，可记录 `/openvins/points` 稀疏点云以便第 5 节回放查看）。YAML 中其余算法与时间偏移参数规则同 3.1 节。

## 4. 接入 ROS 2 实时数据

### 4.1 回放式（MCAP 按采集速度播放）

此流程读取 MCAP，不订阅传感器。`realtime=true` 时发布 `/clock` 并使用仿真时间；计算落后时允许减速，不保证硬实时。

```bash
# 按采集速度处理 MCAP，同时启动 RViz2 并导出轨迹
ros2 launch openvins_slam bag_slam.launch.py \
  cameras:=/path/to/calib.yaml \
  in_bag:=/path/to/job_004.mcap \
  realtime:=true \
  imu_time_offset_sec:=0.025 \
  outdir:=/tmp/openvins_results \
  rviz2:=true
```

到达包末尾后提交轨迹、保留最后结果，按 Ctrl+C 退出。默认同时写包，仅保存轨迹时加 `save_mcap:=false`；只跑节点时设 `rviz2:=false`。RViz2 默认关闭图像显示，需要时在 Displays 面板勾选 `Stereo feature tracks`。

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| 第 3 节全部节点参数（以 `名称:=值` 传入） | 设置 MCAP 处理选项 | 按第 3 节各项定义 | 默认值及约束同第 3 节，唯 `realtime` 的 launch 默认值为 `true` |
| `rviz2` | 控制 RViz2 启动 | 行为控制项 | 默认 `false`；支持 `true`、`false` |

参数与默认值依据见[launch 文件](openvins_slam/launch/bag_slam.launch.py)。

### 4.2 在线订阅（接真实传感器，Humble 可直接构建运行）

准备 EuRoC 风格的 `estimator_config.yaml` 及其引用的 `kalibr_*_chain.yaml`，参照[仓库示例](config/euroc_mav/estimator_config.yaml)。此配置与 MCAP 流程的 `calib.yaml` 格式不同。传感器需按真实采集速度发布原始图像（`sensor_msgs/msg/Image`）和 IMU。

```bash
# 启动双目在线订阅节点与 RViz2（板端无显示器或仅评估里程计时可设 rviz_enable:=false）
ros2 launch ov_msckf subscribe.launch.py \
  config_path:=/path/to/estimator_config.yaml \
  use_stereo:=true \
  max_cameras:=2 \
  rviz_enable:=true \
  verbosity:=INFO
```

参数依据见[在线 launch 文件](ov_msckf/launch/subscribe.launch.py)。

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `config_path` | 指定估计器配置 | 输入文件 | 默认空：由 `config` 选择；显式路径须为存在的文件 |
| `config` | 选择安装包内配置目录 | 输入值 | 默认 `euroc_mav`；支持安装包 `config` 下存在的目录；`config_path` 非空时忽略 |
| `namespace` | 设置节点命名空间 | 输入值 | 默认 `ov_msckf` |
| `ov_enable` | 控制估计器启动 | 行为控制项 | 默认 `true`；支持 `true`、`false` |
| `rviz_enable` | 控制 RViz2 启动 | 行为控制项 | 默认 `false`；支持 `true`、`false` |
| `verbosity` | 设置日志等级 | 行为控制项 | 默认 `INFO`；支持 `ALL`、`DEBUG`、`INFO`、`WARNING`、`ERROR`、`SILENT` |
| `use_stereo` | 开启双目约束 | 行为控制项 | 默认 `true`；支持 `true`、`false` |
| `max_cameras` | 设置相机数量 | 输入值 | 默认 `2`；`1` 为单目、`2` 为双目、`>2` 为多相机单目跟踪 |
| `save_total_state` | 保存完整状态与标准差，非 TUM | 行为控制项 | 默认 `false`；支持 `true`、`false`；默认写入进程工作目录的 `state_estimate.txt`、`state_deviation.txt` |

需要直接覆盖话题时，可改用以下节点调用。默认话题优先取配置的 `rostopic`；回退值为 `/imu0`、`/cam0/image_raw`、`/cam1/image_raw`。如需 TUM，可录制 `/ov_msckf/poseimu` 后自行转换；若录下原始数据再走第 3 节，必须满足第 2 节的压缩拼接图像与标定格式要求。

```bash
# 使用显式话题名启动在线订阅节点
ros2 run ov_msckf run_subscribe_msckf \
  --ros-args \
  -p config_path:=/path/to/estimator_config.yaml \
  -p topic_imu:=/imu \
  -p topic_camera0:=/cam0/image_raw \
  -p topic_camera1:=/cam1/image_raw
```

直接调用需显式提供可用配置。参数与优先级依据见[节点入口](ov_msckf/src/run_subscribe_msckf.cpp)、[订阅及状态输出实现](ov_msckf/src/ros/ROS2Visualizer.cpp)；其余估计器配置见[示例配置](config/euroc_mav/estimator_config.yaml)。

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `--ros-args`、`-p 名称:=值` | 传递节点参数 | 行为控制项 | 语法同第 3 节 |
| `config_path` | 指定估计器配置 | 输入文件 | 此调用须显式设置，无可用默认路径 |
| `topic_imu`、`topic_camera0`、`topic_camera1` | 覆盖配置中的话题 | 输入值 | 默认取配置 `rostopic`，回退值见上文；支持 ROS 2 话题名 |
| `imu0_rostopic`、`cam0_rostopic`、`cam1_rostopic` | 按传感器名覆盖话题 | 输入值 | 默认未设置；设置时优先于对应 `topic_*` 参数 |
| `save_total_state` | 保存完整状态与标准差 | 行为控制项 | 默认 `false`；支持 `true`、`false`；非 TUM |
| `filepath_est`、`filepath_std` | 指定完整状态、标准差文件 | 输出文件 | 默认 `state_estimate.txt`、`state_deviation.txt`；仅保存状态时生效，已有文件会删除重写 |

## 5. 可视化

### 回放已生成的结果包

[replay_mcap.launch.py](openvins_slam/launch/replay_mcap.launch.py) 已根据 `ROS_DISTRO` 自动适配 ROS 2 Humble（使用位置参数 `in_bag` 与 `-s mcap`）及 Jazzy 语法。

#### 方式一：一键启动（推荐）

使用 `replay_mcap.launch.py` 可同时启动 `rviz2`、实时轨迹累加节点（由 `/openvins/pose_imu` 实时生成 `/openvins/path_imu_live`）以及 `ros2 bag play --clock`：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch openvins_slam replay_mcap.launch.py \
  in_bag:=/path/to/result.mcap
```

默认加载 [replay_mcap.rviz](openvins_slam/launch/replay_mcap.rviz)，仅显示 IMU 实时轨迹（`/openvins/path_imu_live`）、IMU 位姿（`/openvins/pose_imu` / `/openvins/odom`）、稀疏特征点（`/openvins/points`）及双目压缩视频（将 `stereo_topic` 统一重映射为 `/stereo/image_raw/compressed`，支持输入话题已带 `/compressed` 后缀）。回放结束后 RViz2 保持当前画面，关闭 RViz2 窗口即自动退出。

Humble 的 rosbag2 0.15.17 读取包含 Jazzy 字符串格式 QoS 的结果包时可能报 `bad conversion`。离线计算会保留输入通道的 QoS 元数据。回放这类结果包时，请为每个受影响的话题提供 QoS 覆盖，并追加 `qos_profile_overrides_path:=/path/to/playback_qos.yaml`。YAML 键使用包内原始话题名，例如 `/stereo/image_raw`。以下配置适用于原话题使用可靠传输和易失持久性、队列深度为 10 的情况，其他话题请按实际设置添加。

```yaml
/stereo/image_raw:
  history: keep_last
  depth: 10
  reliability: reliable
  durability: volatile
```

需要回放点云时，在录制用 YAML 的 `ros__parameters` 下设置 `record_points: true`（默认值）。`record_debug: true` 也会写入点云。

回放通过 ROS 服务恢复和暂停。使用 `start_paused:=true` 时，等待播放器启动后，在另一个已加载 ROS 环境的终端执行以下命令；启动日志也会显示服务命令。

```bash
# 恢复播放
ros2 service call /openvins_replay_player/resume rosbag2_interfaces/srv/Resume '{}'
# 暂停播放
ros2 service call /openvins_replay_player/pause rosbag2_interfaces/srv/Pause '{}'
```

| Launch 参数 | 默认值 | 作用 |
| --- | --- | --- |
| `in_bag` | 必填 | 已生成的结果 MCAP 文件路径（支持相对路径与 `~` 展开）。 |
| `rate` | `1.0` | 回放倍速（需大于 `0`）。 |
| `loop` | `false` | 是否循环回放（`true` / `false`）。 |
| `start_paused` | `false` | 是否以暂停状态启动（`true` / `false`）；使用上述 ROS 服务恢复/暂停。 |
| `delay_sec` | `1.5` | 启动 `ros2 bag play` 前等待 RViz2 完成订阅的延时秒数（`>= 0`）。 |
| `stereo_topic` | `/stereo/image_raw` | MCAP 中的双目压缩图话题；统一重映射为 `/stereo/image_raw/compressed` 供 RViz2 显示。 |
| `rviz_config` | `openvins_slam/launch/replay_mcap.rviz` | 自定义 `.rviz` 配置文件路径。 |
| `qos_profile_overrides_path` | 空 | 可选回放 QoS YAML 文件。省略时使用包内 QoS。 |

#### 方式二：ROS 2 Humble 手动回放

在 Humble 下也可分终端启动 RViz2、轨迹累加节点与 `ros2 bag play`。播放 MCAP 需要 `ros-humble-rosbag2-storage-mcap`，双目压缩视频显示需要 `ros-humble-compressed-image-transport`。

```bash
# 终端 1：启动 RViz2（需图形界面或 X11/Wayland 转发）
source /opt/ros/humble/setup.bash
rviz2 -d "$(pwd)/openvins_slam/launch/replay_mcap.rviz" --ros-args -p use_sim_time:=true

# 终端 2（可选，若已构建 openvins_slam）：启动实时轨迹累加节点
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run openvins_slam replay_path_node.py --ros-args -p use_sim_time:=true

# 终端 3：按 Humble 语法回放 MCAP 并发布 /clock
source /opt/ros/humble/setup.bash
ros2 bag play /path/to/result.mcap -s mcap --clock \
  --remap /stereo/image_raw:=/stereo/image_raw/compressed
```

手动回放需要 QoS 覆盖时，在 `ros2 bag play` 命令末尾追加 `--qos-profile-overrides-path /path/to/playback_qos.yaml`。
