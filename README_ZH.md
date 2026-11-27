# OpenVINS 中文使用说明（RK3576）

本指南适用于 RK3576（ARM64，Ubuntu 22.04.5 LTS）。[独立 C++ 程序](#33-raw-离线计算独立-c-程序)可直接将 RAW 数据转换为 TUM 轨迹。使用 ROS 2 Humble 可离线处理 MCAP 或 RAW、回放结果及订阅实时传感器。以下命令从仓库根目录执行，`/path/to/...` 均为待替换的路径。Ubuntu 24.04 用户可参考 [Jazzy 构建说明](openvins_slam/README.md#构建)。

## 1 环境与构建

### 1.1 安装依赖

安装依赖需要 `sudo` 权限，已装的依赖可跳过。仅在 `ros2.list` 使用清华 ROS 2 镜像且出现 TLS 握手失败时，才执行以下替换。

```bash
# 将 ROS 2 软件源切换到阿里云镜像
sudo sed \
  -i \
  's|mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu|mirrors.aliyun.com/ros2/ubuntu|g' \
  /etc/apt/sources.list.d/ros2.list
```

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `-i` | 就地写回 | 行为控制项 | 省略时输出到终端，本例直接写回且无备份 |
| 替换表达式（位置参数） | 替换镜像地址 | 输入值 | 本例匹配清华源并替换为阿里云源 |
| 软件源文件（位置参数） | 指定修改目标 | 输入兼输出文件 | 本例为 `/etc/apt/sources.list.d/ros2.list` |

```bash
# 刷新 APT 软件包索引
sudo apt update
```

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| 无 | 不适用 | 输入软件源配置，输出软件包索引 | 不适用 |

```bash
# 安装 C++ 编译工具和 OpenVINS 开发库
sudo apt install \
  -y \
  build-essential \
  cmake \
  libopencv-dev \
  libeigen3-dev \
  libboost-system-dev \
  libboost-filesystem-dev \
  libboost-thread-dev \
  libboost-date-time-dev \
  libceres-dev \
  libyaml-cpp-dev
```

独立版需要 CMake 3.16 或更新版本、支持 C++17 的编译器及上述开发库。Ubuntu 的 `libopencv-dev` 包含对 contrib 开发包的依赖。[独立版 CMake](openvins_slam/standalone/CMakeLists.txt)，[估计器 CMake](ov_msckf/CMakeLists.txt)。

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `-y`、`--assume-yes` | 自动确认安装提示 | 行为控制项 | 默认由终端交互确认 |
| 软件包名（位置参数，可重复） | 选择要安装的软件包 | 输入值 | 至少指定一个包名，版本按本机 Ubuntu 软件源解析 |

ROS 2 流程还需要已安装的 Humble 及其软件源。只用独立版可直接前往 [3.3 独立 C++ 程序](#33-raw-离线计算独立-c-程序)。[ROS 2 包依赖](openvins_slam/package.xml)。

```bash
# 补齐 Humble 工作区构建、MCAP 和 RViz2 依赖
sudo apt install \
  -y \
  python3-colcon-common-extensions \
  ros-humble-cv-bridge \
  ros-humble-rosbag2 \
  ros-humble-rosbag2-storage-mcap \
  ros-humble-rviz2 \
  ros-humble-compressed-image-transport
```

参数见上方 `apt install` 表。MCAP 插件会拉取 `mcap_vendor`，显示双目压缩视频需要 `compressed-image-transport`。

仅在使用 [MCAP 校验](#312-校验结果包)时安装以下 Python 依赖。

```bash
# 安装系统 Python 的 pip
sudo apt install \
  -y \
  python3-pip
```

```bash
# 为当前用户安装 MCAP 校验库
python3 -m pip install \
  --user \
  mcap \
  mcap-ros2-support
```

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `--user` | 安装到当前用户的 Python 包目录 | 行为控制项 | 省略时使用 pip 的默认安装位置 |
| Python 包名（位置参数，可重复） | 选择校验库 | 输入值 | 本例需 `mcap` 和 `mcap-ros2-support` |

### 1.2 配置 Swap（可选）

RK3576 约有 3.8 GiB 内存，构建时使用单任务编译。如需新增 Swap，在 `/swapfile` 尚不存在且磁盘至少有 4 GiB 可用空间时执行。

```bash
# 分配 4 GiB 的 Swap 文件
sudo fallocate \
  -l 4G \
  /swapfile
```

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `-l`、`--length` | 设置分配长度 | 输入值 | 本例为 `4G` |
| 文件路径（位置参数） | 指定分配空间的文件 | 输出文件 | 必填，本例新建 `/swapfile` |

```bash
# 将 Swap 文件限制为所有者读写
sudo chmod \
  600 \
  /swapfile
```

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| 权限模式（位置参数） | 指定文件权限 | 输入值 | 本例用八进制模式 `600` |
| 文件路径（位置参数） | 选择修改权限的文件 | 输入兼输出文件 | 必填，本例为 `/swapfile` |

```bash
# 初始化 Swap 文件
sudo mkswap \
  /swapfile
```

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| 文件路径（位置参数） | 指定要初始化的 Swap 文件 | 输入兼输出文件 | 必填，本例为 `/swapfile` |

```bash
# 启用 Swap 文件
sudo swapon \
  /swapfile
```

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| 文件路径（位置参数） | 选择要启用的 Swap 文件 | 输入文件 | 本例为 `/swapfile` |

```bash
# 检查内存和 Swap 容量
free \
  -h
```

确认 Swap 总量已增加。若需开机启用，在 `/etc/fstab` 中添加一条 `/swapfile none swap sw 0 0`，已有对应条目时跳过。

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `-h`、`--human` | 以易读单位显示容量 | 行为控制项 | 省略时以 KiB 显示 |

### 1.3 构建 ROS 2 工作区

```bash
# 加载 ROS 2 Humble 环境
source \
  /opt/ros/humble/setup.bash
```

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| 脚本路径（位置参数） | 指定在当前终端加载的脚本 | 输入文件 | 必填，本指南使用 Humble 或工作区的 `setup.bash` |

```bash
# 逐包单任务构建 OpenVINS ROS 2 节点和消息接口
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

仅运行在线订阅时，可选 `--packages-up-to ov_msckf ego_msgs`。若编译异常中断，确认可丢弃残留构建产物和日志后，再清理 `build/`、`install/`、`log/` 并重编。[ROS 2 构建说明](openvins_slam/README.md#构建)。

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `MAKEFLAGS`（环境变量） | 限制 Make 并行任务数 | 行为控制项 | 省略时按构建环境决定，板端使用 `-j1` |
| `--packages-up-to` | 选择目标包及其依赖 | 输入值 | 省略时构建工作区全部发现的包 |
| `--executor` | 选择包调度器 | 行为控制项 | 默认由 colcon 环境决定，板端使用 `sequential` |
| `--event-handlers` | 控制日志处理器 | 行为控制项 | 省略时沿用 colcon 默认设置，板端用 `console_direct+ status-` 直出日志并关闭状态栏 |
| `--cmake-args` | 将后续参数传给 CMake | 输入值 | 默认无额外参数 |
| `-DOpenCV_DIR`（CMake 配置项） | 指定与系统 `cv_bridge` 匹配的 OpenCV 配置目录 | 输入目录 | 省略时由 CMake 查找，示例为 ARM64 系统目录 |
| `-DBoost_DIR`（CMake 配置项） | 指定 Boost 配置目录 | 输入目录 | 省略时由 CMake 查找，示例为系统 Boost 1.74 目录 |
| `-DPython3_EXECUTABLE`（CMake 配置项） | 指定 Python 3 解释器 | 输入文件 | 省略时由 CMake 查找，板端用 `/usr/bin/python3` |
| `-DPYTHON_EXECUTABLE`（CMake 配置项） | 指定旧版查找逻辑的 Python 解释器 | 输入文件 | 省略时由 CMake 查找，板端用 `/usr/bin/python3` |

```bash
# 加载已构建的 ROS 2 工作区
source \
  install/setup.bash
```

每个 ROS 2 新终端先加载 Humble。运行本仓库的 ROS 2 节点或脚本时，再加载工作区。参数见上方 `source` 表。

## 2 输入约定

离线输入使用横向拼接的双目压缩图像，左半为 cam0，右半为 cam1。

- **MCAP** 使用 `/stereo/image_raw`（`sensor_msgs/msg/CompressedImage`）和 `/imu`（`sensor_msgs/msg/Imu`，角速度 rad/s、加速度 m/s²）。[MCAP 参数](openvins_slam/README.md#参数)。
- **RAW** 使用 `ego_data_collector` 保存的 `images/`、`aligned/image_timestamps.txt` 和 `aligned/imu.csv`。时间戳文件和 IMU 文件也可一起放在 RAW 根目录。`image_file` 相对于 `images/`，图像 `cam_time_ns` 和 IMU `time_ns` 各自严格递增。首帧的 `ts_ns`、`stc_ns` 可为 `-1` 或 `NA`。[RAW 读取实现](openvins_slam/src/raw_io.cpp)。
- **标定** 以上两种输入均需准备 `calib.yaml`，包含双目 fisheye 内参、`T_cam_imu`、`resolution`、IMU 偏置及噪声。平移填 mm，陀螺偏置填 deg/s。在线订阅的配置见 [4.2 节](#42-订阅真实传感器)。[标定加载实现](openvins_slam/src/calibration.cpp)。

更换数据集时核对 IMU 时间偏移和标定。省略 `imu_time_offset_sec` 时取标定文件的 `ROS.ImuTimeOffsetSec`，缺失时为 `0.0` 秒。下文 `0.025` 秒只用于 EGO `job_004.mcap` 示例。[数据包调试参考](openvins_slam/README.md#参数)。

## 3 离线计算

三个入口都输出无表头的 TUM 轨迹。每次有效视觉更新写一行 `timestamp tx ty tz qx qy qz qw`，位姿为 `odom → imu`，平移单位米，时间取原始图像时间并保留九位小数。查看 `PERFORMANCE` 中的 `slam_compute_seconds` 和 `slam_average_fps` 可获得估计器处理 IMU 和图像的用时与帧率，一对双目图像计一帧。`average_fps` 还计入处理期间的解码与文件读写。[轨迹写入](openvins_slam/src/trajectory_writer.cpp)，[计时代码](openvins_slam/src/vio_estimator.cpp)。

<a id="31-mcap-离线计算"></a>

### 3.1 MCAP 离线计算（ROS 2）

编辑 [slam_from_bag.yaml](openvins_slam/config/slam_from_bag.yaml) 的 `slam_from_bag.ros__parameters`。板端降低跟踪分辨率时可选 [fast_config.yaml](openvins_slam/config/fast_config.yaml)。保存 MCAP 时需为输入消息副本及新增结果预留空间。若显式复用输出目录，先另存需要保留的同名结果。

```bash
# 使用源码 YAML 处理 MCAP，导出轨迹和配置启用的 MCAP
ros2 launch openvins_slam slam_from_bag.launch.py \
  config:="$(pwd)/openvins_slam/config/slam_from_bag.yaml" \
  in_bag:=/path/to/job_002.mcap
```

结果名为 `openvins_<包名>_<配置名>_trajectory.txt`，`save_mcap: true` 时还生成 `openvins_<包名>_<配置名>.mcap`，两处名称均去掉最后一个扩展名。成功后原子替换同名文件。两种输出同时启用时先提交 MCAP，轨迹提交失败时已完成的 MCAP 会保留。[输出与校验说明](openvins_slam/README.md#tum-格式与校验)。

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `config` | 选择 ROS 2 参数 YAML | 输入文件 | 默认取包安装目录的 `config/slam_from_bag.yaml`，显式传源码路径可直接使用修改后的配置 |
| `in_bag` | 指定输入 MCAP | 输入文件 | 必填，普通文件 |
| `cameras` | 指定相机与 IMU 标定 | 输入文件 | 省略或为空时取输入包同目录的 `calib.yaml` |
| `outdir` | 指定结果目录 | 输出目录 | 省略或为空时创建 `./output/<包名>_<YYYYMMDDHHMMSS>`，使用系统本地时间，同秒目录已存在时报错 |

launch 路径支持绝对路径、相对当前工作目录的路径和 `~`。从旧配置迁移时将 `params_file` 改为 `config`，并将 YAML 中的 `in_bag`、`cameras`、`outdir` 移到 launch 命令行。[MCAP launch](openvins_slam/launch/slam_from_bag.launch.py)。

#### 3.1.1 编辑 YAML 配置

字符串空值写 `""`，布尔值和数值直接填写。仓库的 `slam_from_bag.yaml` 为 EGO 800 Hz `job_002.mcap` 调优。`fast_config.yaml` 使用半分辨率、开启 ZUPT，只保存轨迹，并从标定取 IMU 时间偏移。[调优预设](openvins_slam/config/slam_from_bag.yaml)，[轻量预设](openvins_slam/config/fast_config.yaml)。

```yaml
slam_from_bag:
  ros__parameters:
    save_mcap: true
    rviz2: false
    realtime: false
```

<a id="6-参数速查"></a>

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `save_mcap` | 保存原始消息与结果 MCAP | 行为控制项 | 默认 `true`，设 `false` 时只保存 TUM |
| `rviz2` | 同时开启 RViz2 | 行为控制项 | 默认 `false`，设 `true` 时处理速度仍由 `realtime` 决定，包末尾保留画面 |
| `stereo_topic` | 指定压缩双目话题 | 输入值 | 默认 `/stereo/image_raw`，须非空且与 IMU 话题不同 |
| `imu_topic` | 指定 IMU 话题 | 输入值 | 默认 `/imu`，须非空且与双目话题不同 |
| `realtime` | 按采集时间回放 | 行为控制项 | 默认 `false`，设 `true` 时按时间回放，包末尾等待 Ctrl+C |
| `use_sim_time` | 使用 ROS 仿真时钟 | 行为控制项 | 示例 `false`，开启回放或 RViz2 时节点自动启用并发布 `/clock` |
| `half_resolution` | 各目宽高减半后跟踪 | 行为控制项 | 默认 `true`，调优示例 `false` |
| `apply_imu_bias` | 预减标定偏置 | 行为控制项 | 默认 `true`，输入已扣偏置时设 `false` |
| `record_debug` | 将跟踪图和稀疏点写入 MCAP | 行为控制项 | 默认 `false`，开启后会增大输出文件 |
| `record_points` | 将稀疏点写入 MCAP | 行为控制项 | 默认 `true`，关闭点云录制时同时设 `record_debug: false` |
| `imu_time_offset_sec` | 固定 IMU 时间修正 | 输入值 | 有限秒数 `[-10, 10]`，默认取标定或 `0.0`，调优示例 `-0.007` |
| `try_zupt` | 启用零速度更新 | 行为控制项 | 默认继承基线 `false`，调优示例 `true` |
| `num_pts` | 指定运行阶段两目总特征数 | 输入值 | 整数且至少 `2`，基线 `200`，调优示例 `400` |
| `init_max_features` | 指定初始化阶段两目总特征数 | 输入值 | 整数且至少 `15`，基线 `50`，调优示例 `100` |
| `max_clones` | 指定滑窗克隆数 | 输入值 | 整数且至少 `2`，基线 `11`，调优示例 `15` |
| `max_slam` | 指定状态内 SLAM 特征上限 | 输入值 | 非负整数，基线 `50`，调优示例 `100` |
| `max_slam_in_update` | 指定单批 SLAM 更新特征上限 | 输入值 | 正整数，基线 `25`，调优示例 `50` |
| `max_msckf_in_update` | 指定单次 MSCKF 更新特征上限 | 输入值 | 正整数，基线 `40`，调优示例 `80` |
| `fast_threshold` | 指定 FAST 检测阈值 | 输入值 | 正整数，基线和调优示例均为 `20` |
| `grid_x` | 指定水平特征网格数 | 输入值 | 正整数，至多为跟踪图像宽度，基线和调优示例均为 `5` |
| `grid_y` | 指定垂直特征网格数 | 输入值 | 正整数，至多为跟踪图像高度，基线和调优示例均为 `5` |
| `min_px_dist` | 指定跟踪图像的最小特征间距 | 输入值 | 有限正数，向上取整为像素且至多为图像短边，基线 `10`，调优示例 `20.0` |
| `calib_cam_intrinsics` | 在线标定相机内参 | 行为控制项 | 默认继承基线 `true`，固定标定时设 `false`，调优示例 `false` |
| `calib_cam_extrinsics` | 在线标定相机与 IMU 外参 | 行为控制项 | 默认继承基线 `true`，固定标定时设 `false`，调优示例 `false` |
| `calib_cam_timeoffset` | 在线标定相机与 IMU 时间偏移 | 行为控制项 | 默认继承基线 `true`，固定标定时设 `false`，调优示例 `false` |

省略跟踪或估计器参数时使用 EuRoC 基线。两目总特征数按各目取一半后向下取整。调时间偏移时可在结束日志核对固定修正 `s`、在线残差 `d` 和等效修正 `s-d`。如出现发散，优先检查时间偏移、外参与偏置。[EuRoC 基线](config/euroc_mav/estimator_config.yaml)，[参数校验](openvins_slam/src/estimator_options.cpp)，[视觉参数说明](openvins_slam/README.md#视觉参数与在线标定)。

#### 3.1.2 校验结果包

在已安装 [Python 校验依赖](#11-安装依赖)的 ROS 2 终端执行。

```bash
# 校验原始消息及结果中的位姿、轨迹、里程计和 TF
ros2 run openvins_slam verify_mcap.py \
  /path/to/job_002.mcap \
  /path/to/openvins_job_002_slam_from_bag.mcap
```

通过时打印 `PASS: schemas, original messages, poses, trajectories, odometry, and TF`。[校验脚本](openvins_slam/test/verify_mcap.py)。

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `source`（第一位置参数） | 指定原始包 | 输入文件 | 必填，MCAP 文件 |
| `output`（第二位置参数） | 指定待校验结果包 | 输入文件 | 必填，由该原始包生成的 MCAP 文件 |
| `-h`、`--help` | 显示帮助 | 行为控制项 | 默认关闭 |

<a id="32-raw-数据离线计算"></a>

### 3.2 RAW 离线计算（ROS 2）

按 [2 节](#2-输入约定)准备 RAW。内存有限或数据量较大时使用 `cache:=false`。

```bash
# 使用 ROS 2 处理 RAW，逐帧读图，并按 YAML 选项导出结果
ros2 launch openvins_slam slam_from_raw.launch.py \
  config:="$(pwd)/openvins_slam/config/slam_from_bag.yaml" \
  in_raw:=/path/to/raw_dir \
  cameras:=/path/to/calib.yaml \
  cache:=false
```

输出为 `openvins_<RAW目录名>_<配置名>_trajectory.txt`，可选 MCAP 为 `openvins_<RAW目录名>_<配置名>.mcap`，含原始传感器消息和定位结果。估计器和录制选项见 [YAML 配置表](#311-编辑-yaml-配置)。输入、标定和输出路径通过 launch 参数传入。[RAW launch](openvins_slam/launch/slam_from_raw.launch.py)。

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `config` | 选择 ROS 2 参数 YAML | 输入文件 | 默认取包安装目录的 `config/slam_from_bag.yaml`，优先使用 `slam_from_raw` 下的有效配置，否则用 `slam_from_bag` |
| `in_raw` | 指定 RAW 目录 | 输入目录 | 必填，遵循 [RAW 输入约定](#2-输入约定) |
| `cameras` | 指定相机与 IMU 标定 | 输入文件 | 省略或为空时在 RAW 目录及其父目录依次查找 `calib.yaml` |
| `outdir` | 指定结果目录 | 输出目录 | 省略或为空时创建 `./output/<RAW目录名>_<YYYYMMDDHHMMSS>`，同秒目录已存在时报错 |
| `cache` | 覆盖压缩图片预加载设置 | 行为控制项 | 支持 `true`、`false`，省略时使用 YAML 的 `cache`，缺省为 `true`。图片索引和 IMU 始终先加载 |
| `save_mcap`（YAML 配置项） | 保存原始消息与结果 MCAP | 行为控制项 | 默认 `true`，在 YAML 中设 `false` 时只保存 TUM |
| `batch_mode` | 切换为批处理模式 | 行为控制项 | 默认 `false`，设 `true` 时关闭 MCAP、RViz2 和定速回放，并向调用方报告节点失败 |

<a id="纯-c-独立程序"></a>

### 3.3 RAW 离线计算（独立 C++ 程序）

安装 [C++ 构建依赖](#11-安装依赖)并按 [2 节](#2-输入约定)准备 RAW 和标定。从仓库根目录打开普通终端即可构建和运行，无需安装或加载 ROS 2。独立版只输出 TUM 轨迹。[构建目标](openvins_slam/standalone/CMakeLists.txt)。

#### 3.3.1 构建

```bash
# 配置独立版 Release 构建
cmake \
  -S openvins_slam/standalone \
  -B build/raw-standalone \
  -DCMAKE_BUILD_TYPE=Release
```

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `-S` | 指定包含独立版 `CMakeLists.txt` 的源码目录 | 输入目录 | 从仓库根目录配置时指定 `openvins_slam/standalone` |
| `-B` | 指定构建目录 | 输出目录 | 本例为 `build/raw-standalone`，CMake 会创建该目录 |
| `-DCMAKE_BUILD_TYPE`（CMake 配置项） | 选择单配置生成器的构建类型 | 行为控制项 | 默认由环境或工具链决定。本例为 `Release`，也支持 `Debug`、`RelWithDebInfo` 等 |

```bash
# 在板端用单任务编译独立程序
cmake --build \
  build/raw-standalone \
  --parallel 1
```

构建成功后，可执行文件位于 `build/raw-standalone/slam_from_raw_standalone`。

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `--build <构建目录>` | 使用已配置的构建目录 | 输入兼输出目录 | 必填，本例为 `build/raw-standalone` |
| `--parallel <任务数>`、`-j <任务数>` | 限制并行编译数 | 行为控制项 | 支持正整数，省略时按构建环境决定，板端用 `1` |

#### 3.3.2 执行

显式复用输出目录时，先另存需保留的同名轨迹。示例沿用 ROS 2 预设中的算法参数，并关闭压缩图片缓存以便处理板端的大数据集。输入、标定和输出路径通过命令行参数传入。

```bash
# 使用与 ROS 2 相同的预设处理 RAW，并写出 TUM 轨迹
build/raw-standalone/slam_from_raw_standalone \
  --in-raw /path/to/EGO/002 \
  --config "$PWD/openvins_slam/config/slam_from_bag.yaml" \
  --cameras /path/to/EGO/calib.yaml \
  --cache false
```

成功时终端打印 `TUM trajectory:` 和文件路径。轨迹为 `openvins_<RAW目录名>_<配置名>_trajectory.txt`，本例为 `openvins_002_slam_from_bag_trajectory.txt`。时间戳取 RAW 的 `cam_time_ns`。同名文件在成功时原子替换，失败或中断时清理未提交的轨迹。从其他目录运行时可用程序的绝对路径，输入的相对路径与默认输出目录均基于当前工作目录。保留构建时的源码目录，程序从中读取 [EuRoC 基线配置](config/euroc_mav/estimator_config.yaml)。[命令行与输出实现](openvins_slam/src/slam_from_raw_standalone.cpp)。

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `--in-raw` | 指定 RAW 目录 | 输入目录 | 必填，遵循 [RAW 输入约定](#2-输入约定) |
| `--config` | 指定算法参数和缓存设置 | 输入文件 | 默认取源码目录的 `openvins_slam/config/slam_from_bag.yaml`。读取 `ros__parameters`，优先用 `slam_from_raw` 及 `/**`、`/*` 通配参数，均无参数时用 `slam_from_bag` |
| `--cameras` | 指定相机与 IMU 标定 | 输入文件 | 省略时在 RAW 目录及其父目录依次查找 `calib.yaml` |
| `--outdir` | 指定结果目录 | 输出目录 | 省略时创建 `./output/<RAW目录名>_<YYYYMMDDHHMMSS>`，时间为本地启动时间。同秒目录已存在时报错。显式传入时直接使用该目录 |
| `--cache` | 覆盖预设的压缩图片预加载设置 | 行为控制项 | `true` 预加载压缩图片，`false` 逐帧读图。省略时使用 YAML 中的 `cache`，缺省为 `true`。图片索引和 IMU 始终先加载 |
| `-h`、`--help` | 显示帮助并退出 | 行为控制项 | 默认关闭，帮助选项单独使用 |

### 3.4 批量运行多份 RAW 配置（ROS 2）

```bash
# 按文件名顺序处理目录当前层的每份 YAML
ros2 run openvins_slam batch_slam_from_raw.py \
  --in-raw /path/to/raw_dir \
  --config-dir "$(pwd)/openvins_slam/config" \
  --outdir /path/to/results \
  --cache false
```

批量处理只保存轨迹和日志。每份配置生成 `outdir/<RAW目录名>_<配置名>_<YYYYMMDDHHMMSS>.txt` 和 `outdir/log/<RAW目录名>_<配置名>_<YYYYMMDDHHMMSS>.log`。配置名去掉扩展名，时间取该次计算开始的本地时间，日志包含标准输出及标准错误。单份失败时保留日志并继续。退出码 `0` 为全部成功，`1` 为有失败，`2` 为参数或目录无效，`130` 为 Ctrl+C 中断。[批处理脚本](openvins_slam/scripts/batch_slam_from_raw.py)。

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `--in-raw` | 指定 RAW 目录 | 输入目录 | 必填，遵循 [RAW 输入约定](#2-输入约定) |
| `--config-dir` | 指定预设所在目录 | 输入目录 | 必填，读取当前层的 `.yaml` 和 `.yml` 文件 |
| `--outdir` | 指定轨迹与日志的根目录 | 输出目录 | 必填，不存在时创建 |
| `--cameras` | 指定相机与 IMU 标定 | 输入文件 | 省略时按 [RAW launch](#32-raw-离线计算ros-2) 的顺序查找 `calib.yaml` |
| `--cache` | 覆盖压缩图片缓存设置 | 行为控制项 | 支持 `true`、`false`，省略时沿用 YAML 或节点默认值 `true` |
| `-h`、`--help` | 显示帮助 | 行为控制项 | 默认关闭 |

## 4 接入 ROS 2 实时数据

### 4.1 按采集速度处理 MCAP

```bash
# 按采集速度处理 MCAP，同时开启 RViz2 并导出结果
ros2 launch openvins_slam bag_slam.launch.py \
  cameras:=/path/to/calib.yaml \
  in_bag:=/path/to/job_004.mcap \
  realtime:=true \
  imu_time_offset_sec:=0.025 \
  outdir:=/tmp/openvins_results \
  rviz2:=true
```

计算落后时回放会减速。处理到包末尾后提交结果并保留最后画面，按 Ctrl+C 退出。跟踪图可在 RViz2 的 Displays 面板勾选 `Stereo feature tracks`。逐项传参的结果名中配置名为空。估计器参数的取值约束见 [YAML 配置表](#311-编辑-yaml-配置)。[回放式 launch](openvins_slam/launch/bag_slam.launch.py)。

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `in_bag` | 指定输入 MCAP | 输入文件 | 必填 |
| `cameras` | 指定标定文件 | 输入文件 | 省略时查找输入包同目录的 `calib.yaml` |
| `outdir` | 指定结果目录 | 输出目录 | 必填 |
| `realtime` | 按采集速度处理并使用仿真时间 | 行为控制项 | 默认 `true`，设 `false` 时尽快计算 |
| `rviz2` | 启动 RViz2 | 行为控制项 | 默认 `false`，支持 `true`、`false` |
| `save_mcap` | 保存结果 MCAP | 行为控制项 | 默认 `true`，设 `false` 时只保存 TUM |
| `stereo_topic` | 指定压缩双目图像话题 | 输入值 | 默认 `/stereo/image_raw` |
| `imu_topic` | 指定 IMU 话题 | 输入值 | 默认 `/imu` |
| `half_resolution` | 半分辨率跟踪 | 行为控制项 | 默认 `true`，支持 `true`、`false` |
| `apply_imu_bias` | 预减标定偏置 | 行为控制项 | 默认 `true`，支持 `true`、`false` |
| `record_debug` | 将跟踪图和稀疏点写入 MCAP | 行为控制项 | 默认 `false`，支持 `true`、`false` |
| `imu_time_offset_sec` | 设置固定 IMU 时间修正 | 输入值 | 省略时取标定或 `0.0` 秒 |
| `try_zupt` | 启用零速度更新 | 行为控制项 | 省略时继承基线 `false` |
| `num_pts` | 指定运行阶段两目总特征数 | 输入值 | 省略时继承基线 `200` |
| `init_max_features` | 指定初始化阶段两目总特征数 | 输入值 | 省略时继承基线 `50` |
| `max_clones` | 指定滑窗克隆数 | 输入值 | 省略时继承基线 `11` |
| `max_slam` | 指定状态内 SLAM 特征上限 | 输入值 | 省略时继承基线 `50` |
| `max_slam_in_update` | 指定单批 SLAM 更新特征上限 | 输入值 | 省略时继承基线 `25` |
| `max_msckf_in_update` | 指定单次 MSCKF 更新特征上限 | 输入值 | 省略时继承基线 `40` |
| `fast_threshold` | 指定 FAST 检测阈值 | 输入值 | 省略时继承基线 `20` |
| `grid_x` | 指定水平特征网格数 | 输入值 | 省略时继承基线 `5` |
| `grid_y` | 指定垂直特征网格数 | 输入值 | 省略时继承基线 `5` |
| `min_px_dist` | 指定最小特征间距 | 输入值 | 省略时继承基线 `10` |
| `calib_cam_intrinsics` | 在线标定相机内参 | 行为控制项 | 省略时继承基线 `true` |
| `calib_cam_extrinsics` | 在线标定相机与 IMU 外参 | 行为控制项 | 省略时继承基线 `true` |
| `calib_cam_timeoffset` | 在线标定相机与 IMU 时间偏移 | 行为控制项 | 省略时继承基线 `true` |

### 4.2 订阅真实传感器

准备 EuRoC 风格的 `estimator_config.yaml` 和它引用的 `kalibr_*_chain.yaml`。传感器需按采集速度发布原始图像（`sensor_msgs/msg/Image`）和 IMU。[配置示例](config/euroc_mav/estimator_config.yaml)。

```bash
# 启动双目在线订阅节点和 RViz2
ros2 launch ov_msckf subscribe.launch.py \
  config_path:=/path/to/estimator_config.yaml \
  use_stereo:=true \
  max_cameras:=2 \
  rviz_enable:=true \
  verbosity:=INFO
```

板端无图形界面时设 `rviz_enable:=false`。若需 TUM，可录制默认命名空间中的 `/ov_msckf/poseimu` 后转换。将采集消息用于 [MCAP 离线计算](#31-mcap-离线计算ros-2)时，需满足[输入约定](#2-输入约定)。[在线 launch](ov_msckf/launch/subscribe.launch.py)。

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `config_path` | 指定估计器配置 | 输入文件 | 默认留空，由 `config` 选择。显式路径须为普通文件 |
| `config` | 选择安装包中的配置目录 | 输入值 | 默认 `euroc_mav`，`config_path` 留空时生效 |
| `namespace` | 指定节点命名空间 | 输入值 | 默认 `ov_msckf` |
| `ov_enable` | 启动估计器 | 行为控制项 | 默认 `true`，支持 `true`、`false` |
| `rviz_enable` | 启动 RViz2 | 行为控制项 | 默认 `false`，支持 `true`、`false` |
| `verbosity` | 指定日志等级 | 行为控制项 | 默认 `INFO`，支持 `ALL`、`DEBUG`、`INFO`、`WARNING`、`ERROR`、`SILENT` |
| `use_stereo` | 启用双目约束 | 行为控制项 | 默认 `true`，支持 `true`、`false` |
| `max_cameras` | 指定相机数量 | 输入值 | 默认 `2`，`1` 为单目，`2` 为双目，大于 `2` 时逐目跟踪 |
| `save_total_state` | 保存完整状态及标准差 | 行为控制项 | 默认 `false`，开启后写入工作目录的 `state_estimate.txt` 和 `state_deviation.txt` |

需覆盖订阅话题时可直接运行节点。若启用状态保存，先另存需保留的同名状态文件。

```bash
# 使用显式话题名启动在线订阅节点
ros2 run ov_msckf run_subscribe_msckf \
  --ros-args \
  -p config_path:=/path/to/estimator_config.yaml \
  -p topic_imu:=/imu \
  -p topic_camera0:=/cam0/image_raw \
  -p topic_camera1:=/cam1/image_raw
```

话题按传感器名对应的 `*_rostopic`、`topic_*`、标定配置的 `rostopic`、内置回退值依次选择。[节点入口](ov_msckf/src/run_subscribe_msckf.cpp)，[订阅和状态保存](ov_msckf/src/ros/ROS2Visualizer.cpp)。

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `--ros-args` | 开始传递 ROS 2 参数 | 行为控制项 | 使用 `-p` 时须先指定 |
| `-p 名称:=值` | 覆盖节点参数 | 输入值 | 可重复 |
| `config_path`（也可作为首个位置参数） | 指定估计器配置 | 输入文件 | 须提供可用文件 |
| `topic_imu` | 指定 IMU 话题 | 输入值 | 回退为 `/imu0` |
| `topic_camera0` | 指定左目话题 | 输入值 | 回退为 `/cam0/image_raw` |
| `topic_camera1` | 指定右目话题 | 输入值 | 回退为 `/cam1/image_raw` |
| `imu0_rostopic` | 按传感器名覆盖 IMU 话题 | 输入值 | 默认未设置 |
| `cam0_rostopic` | 按传感器名覆盖左目话题 | 输入值 | 默认未设置 |
| `cam1_rostopic` | 按传感器名覆盖右目话题 | 输入值 | 默认未设置 |
| `save_total_state` | 保存完整状态及标准差 | 行为控制项 | 默认 `false`，支持 `true`、`false` |
| `filepath_est` | 指定状态文件 | 输出文件 | 默认 `state_estimate.txt`，开启状态保存后生效 |
| `filepath_std` | 指定标准差文件 | 输出文件 | 默认 `state_deviation.txt`，开启状态保存后生效 |

## 5 可视化

### 5.1 一键回放结果包

准备已导出的 MCAP，在图形终端执行。launch 根据 `ROS_DISTRO` 选择 Humble 或 Jazzy 的播放语法。回放点云需在计算用 YAML 启用 `record_points`（默认开启），`record_debug` 也会写入点云。[回放 launch](openvins_slam/launch/replay_mcap.launch.py)。

```bash
# 加载 ROS 2 Humble 环境
source \
  /opt/ros/humble/setup.bash

# 加载工作区
source \
  install/setup.bash

# 回放结果包并在 RViz2 显示轨迹、位姿、稀疏点云和双目视频
ros2 launch openvins_slam replay_mcap.launch.py \
  in_bag:=/path/to/result.mcap
```

默认 RViz2 订阅实时累加的 `/openvins/path_imu_live`，并从 `/stereo/image_raw/compressed` 接收双目压缩图像。回放结束后保留画面，关闭 RViz2 即退出。[RViz2 配置](openvins_slam/launch/replay_mcap.rviz)。

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `in_bag` | 指定结果 MCAP | 输入文件 | 必填，支持相对路径与 `~` |
| `rate` | 设置回放倍速 | 输入值 | 默认 `1.0`，有限正数 |
| `loop` | 循环回放 | 行为控制项 | 默认 `false`，支持 `true`、`false` |
| `start_paused` | 以暂停状态开始 | 行为控制项 | 默认 `false`，支持 `true`、`false` |
| `delay_sec` | 等待 RViz2 订阅的时间 | 输入值 | 默认 `1.5` 秒，非负有限数 |
| `stereo_topic` | 指定包内双目压缩图话题 | 输入值 | 默认 `/stereo/image_raw`，须为绝对话题名，可带 `/compressed` |
| `rviz_config` | 指定 RViz2 配置 | 输入文件 | 默认包安装目录的 `launch/replay_mcap.rviz` |
| `qos_profile_overrides_path` | 为包内话题覆盖 QoS | 输入文件 | 默认留空，未覆盖的话题使用包内 QoS |
| `ROS_DISTRO`（环境变量） | 选择播放器命令语法 | 行为控制项 | 由 ROS 2 环境脚本设置，Humble 为 `humble`，Jazzy 为 `jazzy` |

Humble 的 rosbag2 0.15.17 若读取带有 Jazzy 字符串格式 QoS 的结果包，可能报 `bad conversion`。将受影响话题的配置保存为 `playback_qos.yaml`，并传入 `qos_profile_overrides_path:=/path/to/playback_qos.yaml`。每个顶层键使用包内原始话题名，按实际 QoS 填值。

```yaml
/stereo/image_raw:
  history: keep_last
  depth: 10
  reliability: reliable
  durability: volatile
```

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| 话题名（YAML 顶层键） | 指定覆盖对象 | 输入值 | 无默认值，本例为 `/stereo/image_raw` |
| `history` | 选择消息保留策略 | 输入值 | 本例为 `keep_last`，也可按输入使用 `keep_all` |
| `depth` | 设置消息队列深度 | 输入值 | 本例为整数 `10`，与 `keep_last` 配合使用 |
| `reliability` | 设置传输可靠性 | 输入值 | 本例为 `reliable`，也可按输入使用 `best_effort` |
| `durability` | 设置持久性 | 输入值 | 本例为 `volatile`，也可按输入使用 `transient_local` |

使用 `start_paused:=true` 时，等播放器启动后在另一个已加载 ROS 2 的终端调用恢复服务。暂停和恢复均可在回放期间调用。

```bash
# 恢复播放
ros2 service call \
  /openvins_replay_player/resume \
  rosbag2_interfaces/srv/Resume \
  '{}'

# 暂停播放
ros2 service call \
  /openvins_replay_player/pause \
  rosbag2_interfaces/srv/Pause \
  '{}'
```

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| 服务名（第一位置参数） | 选择要调用的服务 | 输入值 | 必填，本例为播放器的 `resume` 或 `pause` 服务 |
| 服务类型（第二位置参数） | 指定服务接口 | 输入值 | 必填，本例为 `rosbag2_interfaces/srv/Resume` 或 `rosbag2_interfaces/srv/Pause` |
| 请求内容（第三位置参数） | 传递 YAML 请求值 | 输入值 | 默认 `{}`，本例使用空请求 |
| `-r`、`--rate` | 指定重复调用频率 | 行为控制项 | 省略时调用一次，频率以 Hz 表示且大于 `0` |

### 5.2 Humble 分终端回放

终端 1 需图形界面或 X11/Wayland 转发。各终端均先加载 Humble。

```bash
# 终端 1 加载 Humble
source \
  /opt/ros/humble/setup.bash

# 启动 RViz2
rviz2 \
  -d "$(pwd)/openvins_slam/launch/replay_mcap.rviz" \
  --ros-args \
  -p use_sim_time:=true
```

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `-d`、`--display-config` | 选择 RViz2 显示配置 | 输入文件 | 省略时使用 RViz2 默认配置 |
| `--ros-args` | 开始传递 ROS 2 参数 | 行为控制项 | 使用 `-p` 时须先指定 |
| `-p use_sim_time:=true` | 指定 RViz2 使用 `/clock` | 行为控制项 | 默认 `false`，本例使用 `true` |

需要实时累加 IMU 轨迹且已构建 `openvins_slam` 时，使用终端 2。

```bash
# 终端 2 加载 Humble
source \
  /opt/ros/humble/setup.bash

# 加载工作区
source \
  install/setup.bash

# 启动轨迹累加节点
ros2 run openvins_slam replay_path_node.py \
  --ros-args \
  -p use_sim_time:=true
```

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| `--ros-args` | 开始传递 ROS 2 参数 | 行为控制项 | 使用 `-p` 时须先指定 |
| `-p use_sim_time:=true` | 使用 `/clock` | 行为控制项 | 默认 `false`，本例使用 `true` |
| `-p pose_topic:=...` | 指定 IMU 位姿来源 | 输入值 | 默认 `/openvins/pose_imu` |
| `-p path_topic:=...` | 指定累加后的轨迹话题 | 输出值 | 默认 `/openvins/path_imu_live` |

```bash
# 终端 3 加载 Humble
source \
  /opt/ros/humble/setup.bash

# 按 Humble 语法回放 MCAP 并发布 /clock
ros2 bag play \
  /path/to/result.mcap \
  -s mcap \
  --clock \
  --remap /stereo/image_raw:=/stereo/image_raw/compressed
```

`--remap` 的左侧使用包内实际话题。需要 QoS 覆盖时加 `--qos-profile-overrides-path /path/to/playback_qos.yaml`。[QoS 示例](#51-一键回放结果包)，[累加节点参数](openvins_slam/scripts/replay_path_node.py)。

| 支持的参数／配置项 | 参数作用 | 输入/输出 | 默认值/支持的值 |
| --- | --- | --- | --- |
| 结果包路径（位置参数） | 指定回放输入 | 输入文件或目录 | 必填，本例为单个 MCAP 文件 |
| `-s`、`--storage` | 选择存储插件 | 行为控制项 | 默认尝试自动识别，本例指定 `mcap` |
| `--clock [Hz]` | 发布仿真时钟 | 行为控制项 | 默认关闭，仅指定 `--clock` 时为 `40` Hz |
| `--remap`、`-m` | 重映射话题 | 行为控制项 | 默认无，使用 `原话题:=目标话题` |
| `--qos-profile-overrides-path` | 覆盖包内话题的 QoS | 输入文件 | 默认未设置，使用包内 QoS |
