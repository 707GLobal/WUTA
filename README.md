> 控制器已接入 LTV-MPC，正常驾驶固定使用 MPC。
> 参数：`WUTA-FSD/ros2_ws/src/control/controller/config/controller.yaml` 的 `mpc`。
> 构建和验证说明：[MPC 使用说明](WUTA-FSD/ros2_ws/src/control/controller/README.md)。

# WUTA 仿真系统

![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04%20LTS-orange)
![ROS 2](https://img.shields.io/badge/ROS%202-Humble-blue)
![Python](https://img.shields.io/badge/Python-3.10-green)
![C++](https://img.shields.io/badge/C%2B%2B-17-blue)

WUTA 是一套面向 FSAC 方程式赛车的 ROS 2 自动驾驶仿真系统：主仓库负责统一启动与编排，FSD 算法栈（C++）与各模拟器（Python）以 Git submodule 组合，提供感知—定位—建图—规划—控制的完整闭环仿真，支持命令行与图形界面两种启动方式。

## 系统架构

### 仓库结构

```text
WUTA/
├── WUTA-FSD/                        # FSD 算法栈（C++，分支 mpc_test，共 17 个 ROS 2 包）
│   └── ros2_ws/src/
│       ├── common/                  # wuta_msgs、autoware_msgs、wuta_tools
│       ├── perception/              # lidar_detection、camera_detection、detection_fusion
│       ├── localization/            # localization_manager、ndt_localization、kiss_icp_wrapper
│       │   ├── kiss-icp/            #   递归子模块：LiDAR 里程计
│       │   └── robot_localization/  #   递归子模块：EKF/UKF 状态估计
│       ├── mapping/                 # cone_map_builder
│       ├── planning/                # path_generator、boundary_detector
│       ├── control/                 # controller
│       └── system/                  # mission_manager、can_interface
├── WUTA-SIM/                        # 仿真器（Python，分支 main）
│   ├── perception_simulation/       # LiDAR 感知模拟器（赛道 YAML 在 tracks/）
│   ├── vehicle_model/               # 车辆动力学模型（低速运动学 + 高速动力学）
│   ├── can_simulator/               # CAN/VCU 模拟器（SocketCAN，vcan0）
│   ├── ins_simulator/               # INS/CG-410 里程计模拟器
│   └── simulator_bringup/           # 统一启动包（主仓库目录）
├── wuta_gui/                        # PyQt5 控制面板（主仓库目录）
├── config/simulator_defaults.yaml   # 启动默认参数唯一入口
├── start_simulator.sh               # 一键构建/启动脚本
└── docs/                            # 技术文档
```

启动顺序与数据流：

1. `vehicle_model` 先启动，订阅 `/sim/can_control_command`（CAN 解码后的控制指令），发布 `/sim/ground_truth`。
2. `lidar_sim` 在 ground truth 源就绪后启动，从赛道 YAML 生成 `/hesai/pandar` 点云。
3. `can_simulator`、`lidar_sim` 与 `ins_simulator` 默认启动；INS 发布 `/chcnav/odometry`、`/chcnav/velocity` 和 `/chcnav/gnss_status`。
4. 默认定位链：INS → KISS-ICP（`/kiss/odometry`）→ EKF → localization\_manager，最终发布 `/localization/pose` 与动态 `odom -> base_link` TF。
5. 启用 `launch_fsd` 时，WUTA-FSD 按数据流顺序启动：`lidar_detection` → `cone_map_builder` → `boundary_detector` → `mission_manager` → `path_generator` → `controller`。

`simulation_bridge` 负责就绪状态、计时与延迟；出发/模式/急停由 `can_interface` 从 `0x1E4`/`0x501` 报文解析。`mission_manager` 是 `/system/mission_state` 的唯一发布者。真值 pose/TF 仅在 `use_ground_truth_localization:=true` 时由 bridge 发布。完整话题、消息与 QoS 定义见 [docs/explanation/ARCHITECTURE.md](docs/explanation/ARCHITECTURE.md)。

## 依赖与环境

### 硬性要求

| 项目     | 版本                                     |
| ------ | -------------------------------------- |
| 操作系统   | Ubuntu 22.04 LTS                       |
| ROS 2  | Humble（建议 `ros-humble-ros-base` 及开发工具） |
| Python | 3.10（系统 Python，随 Ubuntu 提供）            |
| 编译器    | GCC/G++ 11（按 C++17 构建）                 |

FSD C++ 包通过 `package.xml` 依赖 `rclcpp`、`tf2_ros`、`robot_localization`、`pcl_conversions`、Eigen3、yaml-cpp、Boost、PCL 等及消息包。建议安装 ROS 2 Humble 后用 `rosdep` 补齐缺失依赖：

```bash
sudo rosdep init        # 仅首次需要
rosdep update
cd /path/to/WUTA
rosdep install --from-paths WUTA-FSD/ros2_ws/src WUTA-SIM \
  --ignore-src -r -y --rosdistro humble
```

编译前可快速核对环境：

```bash
source /opt/ros/humble/setup.bash
echo "$ROS_DISTRO"      # 应输出 humble
python3 --version && cmake --version && g++ --version
```

### 虚拟 CAN 接口（注意）

`can_simulator` 与 `can_interface` 通过 SocketCAN 虚拟网卡 `vcan0` 收发报文，该接口**不会随系统自动创建**，必须先手动建好再启动仿真，否则 `start_simulator.sh` 会在启动前直接退出并提示 `CAN interface vcan0 is missing`：

```bash
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan
sudo ip link set up vcan0
ip link show vcan0   # 确认接口存在且为 UP 状态
```

`vcan0` 是纯内存设备，**电脑重启后会消失**，需重新执行以上命令。

### Conda 环境（可选）

根目录的 [environment.yml](environment.yml) 锁定了轨迹/赛道分析与 `pytest` 所需的数值依赖（numpy、scipy、matplotlib 等），不影响 ROS 构建：

```bash
conda env create -f environment.yml
conda activate wuta-sim
```

不要通过 Conda 安装 `rclpy`、`tf2_ros`、PCL 等 ROS 2 相关包，它们必须来自系统的 ROS Humble APT 安装。需要运行 `ros2 launch`、构建 C++ 包或启动完整仿真时，先退出 Conda 并 source ROS 环境。

## 参数配置

- **FSD**：直接改 `WUTA-FSD/ros2_ws/src/<模块>/config/*.yaml`，例如 `planning/path_generator/config/path_generator.yaml`、`control/controller/config/controller.yaml`；根目录 `config/simulator_defaults.yaml` 不会覆盖这些参数。
- **SIM**：改根目录 [config/simulator_defaults.yaml](config/simulator_defaults.yaml) 的 `modules` 段，`start_simulator.sh` 启动时合并覆盖各包默认值；也可用命令行 `name:=value` 临时覆盖。
- **注意事项**：`modules` 中出现模块 YAML 不存在的键会直接报错；修改后重启节点或整套仿真生效；车辆起点由赛道 YAML 的 `track.start_pose` 决定；圈数由 FSD `system/mission_manager/config/mission_manager.yaml` 唯一决定。

## 快速开始

首次克隆需带上子模块，确保完整：

```bash
git clone --recurse-submodules https://github.com/starry1N/WUTA.git
cd WUTA
```

### GUI 启动（推荐）

基于 PyQt5 的图形控制面板，提供构建、启动、状态/计时显示与急停：

```bash
# 依赖（首次）
sudo apt update
sudo apt install -y python3-pyqt5 python3-yaml fonts-noto-cjk  # 字体可选，避免中文乱码

# 启动（需先完成一次构建，如 ./start_simulator.sh --build-only）
python3 -m wuta_gui
```

### CLI 启动

```bash
./start_simulator.sh              # 增量构建并启动完整闭环
./start_simulator.sh --rviz       # 同时打开 RViz2
./start_simulator.sh --clean      # 清理后完整重建
./start_simulator.sh --build-only # 只构建不启动
./start_simulator.sh --skip-build # 使用已有构建结果直接启动
```

完整参数：

| 参数                     | 作用                                         |
| ---------------------- | ------------------------------------------ |
| `--clean`              | 清理两个工作区后重新完整构建并启动                          |
| `--build-only`         | 完成构建后退出，不启动 ROS 节点                         |
| `--skip-build`         | 使用已有安装空间直接启动                               |
| `--rviz` / `--no-rviz` | 是否打开 RViz2 默认可视化配置                         |
| `--lightweight`        | 限制并行构建任务数（≤8 GB 内存机器）                      |
| `--can-device N`       | 指定 SocketCAN 接口（默认 `vcan0`）                |
| `--smoke`              | 无头启动并做 10 秒自检后退出                           |
| `--config PATH`        | 读取 YAML 构建/启动默认参数，命令行标志与 `name:=value` 可覆盖 |
| `--`                   | 后续参数全部原样传给 ROS launch                      |

常用示例：

```bash
# 选择赛项与赛道（track_file 与 mission_mode 应匹配）
./start_simulator.sh --rviz track_file:=skidpad mission_mode:=skidpad

# 只启动模拟器，不启动 FSD 算法链
./start_simulator.sh --skip-build launch_fsd:=false

# 真值定位调试：自动关闭 INS、KISS-ICP、EKF，由 bridge 发布真值定位
./start_simulator.sh --skip-build use_ground_truth_localization:=true

# 双目模拟 / LiDAR 后融合（可选）
./start_simulator.sh --rviz use_detection_fusion:=true

# 10 秒无头冒烟自检
./start_simulator.sh --skip-build --smoke
```

脚本每次实际启动前会先停止上一套 WUTA launch 进程；`--build-only` 不会停止正在运行的系统。

也可以直接用 `ros2 launch`（模块参数取各包 YAML 默认值）：

```bash
ros2 launch simulator_bringup simulator.launch.py launch_fsd:=false
ros2 launch simulator_bringup simulator.launch.py launch_rviz:=true
```

### RViz 可视化

`--rviz` 等价于 `launch_rviz:=true`，加载 `WUTA-SIM/simulator_bringup/rviz/wuta_simulator.rviz`，Fixed Frame 为 `map`。配置分两组：

**WUTA-SIM（仿真真值）**

| Display | Topic |
| --- | --- |
| Simulated LiDAR | `/hesai/pandar`（Best Effort QoS） |
| Ground Truth | `/sim/ground_truth` |
| Visible Cones | `/sim/lidar/visible_cones` |
| Loaded Track Cones (YAML) | `/sim/lidar/track_cones` |

**WUTA-FSD（算法输出，须启用 `launch_fsd`）**

| Display | Topic |
| --- | --- |
| Perception Cones | `/perception/lidar/cones_viz` |
| Cone Map | `/mapping/cone_map_viz` |
| Centerline | `/planning/centerline_viz` |
| MPC Target | `/control/target_viz` |
| Driven Trajectory | `/planning/driven_trajectory_viz` |

点云不显示时检查该 Display 的 Reliability Policy 是否为 `Best Effort`；出现 `No transform from [lidar] to [map]` 时先确认仿真仍在运行并检查 TF 链。

## 日志系统

每次启动按赛项创建运行目录，根目录 `wuta_logs/` 结构如下（`latest` 软链指向最近一次运行）：

```text
wuta_logs/
└── simulation/<赛项>/<YYYYmmdd_HHMMSS>/    # 赛项：acceleration / skidpad / trackdrive
    ├── run.json                # 运行元信息：git_commit、can_device、退出码、启动/结束时间
    ├── log/launch.log          # ros2 launch 汇总输出
    ├── configs/                # 本次实际加载的参数快照
    │   ├── sim/                #   SIM 侧：simulator_defaults.yaml、track.yaml、模块 YAML
    │   └── fsd/                #   FSD 侧：按 perception/localization/… 分类存放
    ├── fsd_modules/            # FSD 节点日志软链（按 perception/localization/mapping/… 分类）
    │                           #   软链指向 ros/ 原始文件，只做链接不复制
    ├── sim_modules/            # manager.log（启动脚本）、gui.log（仅 GUI 启动）、rviz2.log
    ├── ros/                    # ROS 原始进程日志（ROS_LOG_DIR）
    │                           #   Python SIM 节点：python3_<pid>_<时间戳>.log
    │                           #   C++ 节点：<可执行名>_<pid>_<时间戳>.log
    ├── can/                    # CAN 报文日志（vcu2fsd / fsd2vcu）
    ├── trajectory/             # planned.csv（规划轨迹）、driven.csv（实际行驶）
    └── map/cone_map.yaml       # 建图输出（仅在闭环完成时保存）
```

## 文档索引

完整文档地图与维护约定见 [docs/README.md](docs/README.md)。

| 文档 | 内容 |
| --- | --- |
| [docs/explanation/ARCHITECTURE.md](docs/explanation/ARCHITECTURE.md) | 系统架构、数据流、节点职责与 ROS 接口 |
| [docs/how-to/DEVELOPMENT.md](docs/how-to/DEVELOPMENT.md) | 开发与运行指南：构建、启动、参数、调试 |
| [docs/proposals/FSAC2027\_CONE\_COLORS\_MIGRATION.md](docs/proposals/FSAC2027_CONE_COLORS_MIGRATION.md) | FSAC 2027 锥桶颜色方案迁移 |
| [docs/proposals/VEHICLE\_URDF\_RVIZ.md](docs/proposals/VEHICLE_URDF_RVIZ.md) | 车辆 URDF 与 RViz 可视化设计稿 |

