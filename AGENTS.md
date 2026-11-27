# Repository Guidelines

## 项目结构与模块划分

- `ov_core/` 提供相机、IMU 和特征跟踪的通用工具。`ov_init/` 负责初始化，`ov_msckf/` 包含估计器和仿真器，`ov_eval/` 用于轨迹评估。这些包的 C++ 源文件和头文件均位于各自的 `src/` 下。
- `openvins_slam/` 负责 ROS 2 下的 MCAP 和 RAW 数据离线处理，包含 `src/`、`include/openvins_slam/`、`launch/`、`scripts/` 和 `config/`。`ego_msgs/msg/` 定义自定义 ROS 2 消息。
- 根目录的 `config/` 存放数据集预设和标定配置，`ov_data/` 存放参考轨迹，`docs/` 存放 Doxygen 文档源文件和图片。

## 构建、测试与开发命令

当前开发环境为 RK3576（ARM64），运行定制版 Ubuntu 22.04，已安装 ROS 2 Humble。在仓库根目录执行命令，按目标的依赖选择构建方式。

### 独立 C++ 目标

目标可脱离 ROS 2 构建和运行时，直接在普通终端使用 CMake。以独立估计器为例，依次运行 `cmake -S ov_msckf -B build/ros-free -DENABLE_ROS=OFF` 和 `cmake --build build/ros-free`。

### ROS 2 目标

构建或验证 ROS 2 节点、消息接口和相关集成功能时，按板端指南加载 Humble 环境并使用 `colcon` 构建。[RK3576 / Humble 构建说明](README_ZH.md#1-环境与构建)

- 需要运行 `openvins_slam` 测试时，在构建命令的 `--cmake-args` 参数列表中加入 `-DBUILD_TESTING=ON`。
- `source install/setup.bash` 加载构建后的工作区环境，以便启动节点和运行测试。
- `ros2 launch openvins_slam slam_from_bag.launch.py in_bag:=/path/to/input.mcap` 处理录制文件，默认读取同目录下的 `calib.yaml`。传入 `cameras:=/path/to/calib.yaml` 可指定其他标定文件。
- 在 Ubuntu 24.04 / Jazzy 上构建时，使用对应平台的依赖和参数。[Jazzy 构建说明](openvins_slam/README.md#构建)

## 代码风格与命名规范

`ov_*` 库使用 C++14，`openvins_slam` 使用 C++17。用 `clang-format -i <file>` 按 `.clang-format` 格式化改动的 C++ 文件。需要批量格式化上游 C++ 包时，运行 `bash run_format.sh`。C++ 类型使用 `PascalCase`，函数和变量使用 `snake_case`。在 `R_ItoC`、`p_IinC` 等几何量的命名中保留坐标系名称。Python 使用四个空格缩进。

## 测试指南

将 GoogleTest（`test_*.cpp`）和 pytest（`test_*.py`）测试文件放在 `openvins_slam/test/`，并在该包的 `CMakeLists.txt` 中用 `ament_add_gtest` 或 `ament_add_pytest_test` 注册。用针对性的回归用例覆盖变更行为。

- 运行 `colcon test --packages-select openvins_slam --return-code-on-test-failure`。从本次运行日志确认用例实际执行，并检查退出码为零。
- 运行 `colcon test-result --test-result-base build/openvins_slam --verbose`，确认该包的失败数和错误数均为零。
- 修改独立估计器后，运行 `build/ros-free/run_simulation config/rpng_sim/estimator_config.yaml` 做仿真冒烟测试。验证 ROS 2 集成时，运行 `ros2 run ov_msckf run_simulation config/rpng_sim/estimator_config.yaml`。

## 提交与拉取请求指南

沿用近期提交的 Conventional Commits 格式，用简短的中文概述改动，例如 `fix(openvins_slam): 修复离线路径解析`。在拉取请求中说明行为变化，链接相关 Issue，并列出验证命令和结果。涉及可视化变更时，可附上 RViz 截图或轨迹图，方便审阅。
