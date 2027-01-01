# WUTA 开发与运行指南

当前颜色接口为 RED=0、YELLOW=1、BLUE=2、ORANGE=3、UNKNOWN=4，FSAC 2027 语义为
蓝左、黄右、红起终区、橙起终线。**当前 SIM 不做锥桶感知测试。** 顶层只允许
`use_track_truth_map: true`，从赛道 YAML 注入锥桶地图，绕过检测、上色、融合与在线建图。
未启用的旧感知实现只要不影响当前蓝黄规则就保持不变；闭环成绩不能用作感知或建图验证。
点云仍供雷达自检、KISS-ICP 和可视化使用。颜色语义见 [系统架构](../explanation/ARCHITECTURE.md#10-锥桶颜色在各层的约定)；
修改颜色接口后必须重新构建消息消费者。

本文覆盖环境、构建、启动、参数、调试与开发规范。当前仓库为软件仿真闭环，
实车传感器与 VCU 驱动不在本仓库内。

## 1. 环境与依赖

面向 Ubuntu 22.04 + ROS 2 Humble；Python 节点运行于 Python 3.10，C++ 节点由
ament/CMake 按 C++17 编译。仓库有两个 overlay：

```text
WUTA/
├── WUTA-FSD/ros2_ws/       # C++ FSD、消息包、KISS-ICP/robot_localization 定位链
├── WUTA-SIM/               # Python 仿真包、bringup、赛道、RViz
├── start_simulator.sh      # 推荐入口
└── docs/
```

每个 colcon 工作区的标准目录为 `src/`、`build/`、`install/`、`log/`；本仓库的
`WUTA-SIM` 使用 `--base-paths .`，所以 Python 包目录直接在该工作区中。

主要依赖由 `package.xml` 指定：ROS 消息包、PCL/PCL conversions、Eigen、yaml-cpp、tf2、
`numpy`、`PyYAML`。安装前在目标系统执行 rosdep：

```bash
source /opt/ros/humble/setup.bash
cd /path/to/WUTA
rosdep install --from-paths WUTA-FSD/ros2_ws/src WUTA-SIM --ignore-src -r -y
```

编译前可快速核对环境：

```bash
echo "$ROS_DISTRO"      # 应输出 humble
python3 --version && cmake --version && g++ --version
```

### 1.1 虚拟 CAN 接口

`can_simulator` 与 `can_interface` 通过 SocketCAN 虚拟网卡 `vcan0` 收发报文。该接口
不会随系统自动创建，必须在首次启动前手动建好；否则 `start_simulator.sh` 会在启动前
直接退出，并提示 `CAN interface vcan0 is missing`：

```bash
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan
sudo ip link set up vcan0
ip link show vcan0   # 确认接口存在且为 UP 状态
```

`vcan0` 是纯内存设备，**电脑重启后会消失**，需重新执行以上命令；若想开机自动创建，
可将这三条命令配置为 systemd oneshot 服务。若自定义了接口名，启动时用 `--can-device N`
指定；直接 `ros2 launch` 时传 `can_device:=<接口名>`。

## 2. 构建

### 2.1 一键脚本

推荐从仓库根目录使用脚本，它会先完整构建 WUTA-FSD（17 个包），再构建 WUTA-SIM overlay：

```bash
cd /path/to/WUTA
./start_simulator.sh --build-only    # 只构建
./start_simulator.sh                 # 增量构建并启动
./start_simulator.sh --clean         # 清理两个工作区后完整重建
./start_simulator.sh --lightweight   # ≤8 GB 内存机器限制并行任务数
```

### 2.2 手动构建

必须保持相同顺序：先完整构建并 source WUTA-FSD，再构建模拟器 overlay，
`vehicle_model` 才能找到 `autoware_msgs`：

```bash
source /opt/ros/humble/setup.bash
cd /path/to/WUTA/WUTA-FSD/ros2_ws
colcon build --symlink-install
source install/setup.bash

cd ../../WUTA-SIM
colcon build --base-paths . --symlink-install --packages-up-to simulator_bringup
source install/setup.bash
```

`--skip-build` 只读取既有 install；修改 Python、launch、YAML 或 RViz 文件后先重建，
再使用 `--skip-build`。首次排障可使用 `--clean`。

## 3. 启动

完整仿真并打开项目 RViz：

```bash
cd /path/to/WUTA
./start_simulator.sh --rviz
```

仅使用已有构建：

```bash
./start_simulator.sh --skip-build --rviz
```

常用覆盖：

```bash
# 选择赛项与赛道（track_file 与 mission_mode 应匹配）
./start_simulator.sh --rviz track_file:=skidpad mission_mode:=skidpad

# 只启动模拟器，不启动 FSD 算法链
./start_simulator.sh --skip-build launch_fsd:=false

# 可选：将经过净化的 KISS 增量速度送入 EKF
./start_simulator.sh --skip-build fuse_kiss_odometry:=true
```

也可以直接用 `ros2 launch`（模块参数取各包 YAML 默认值）：

```bash
ros2 launch simulator_bringup simulator.launch.py launch_fsd:=false
ros2 launch simulator_bringup simulator.launch.py launch_rviz:=true
```

完整命令行参数见根目录 [README.md](../../README.md)。脚本每次实际启动前会先停止上一套
WUTA launch 进程；`--build-only` 不会停止正在运行的系统。

## 4. 参数配置

FSD 与 SIM 的参数来源相互独立。

### 4.1 FSD 参数

- 直接修改各包 `config/*.yaml`，例如 `planning/path_generator/config/path_generator.yaml`、
  `control/controller/config/controller.yaml`。
- `simulator_bringup` 启动 FSD 节点时直接加载各包 share 下的 YAML；根目录
  `config/simulator_defaults.yaml` **不会覆盖 FSD 参数**。
- 任务机运行名为 `/mission_manager`，与 YAML 根键一致。仿真覆盖 `lidar_topic=/hesai/pandar`
  与 `check_camera=false`；赛项由模拟 VCU 的 `0x501` 提供。完成圈数只改 `mission_manager.yaml`。
- `--symlink-install` 下修改 YAML 后重启节点或整套仿真即可生效，无需重新编译。

### 4.2 SIM 参数

- 各模拟器包的 `config/*.yaml` 是独立启动默认值。
- 统一入口为根目录 `config/simulator_defaults.yaml` 的 `modules` 段，`start_simulator.sh`
  启动时按模块合并覆盖；`launch_arguments` 只保留启动编排项（启动哪些链路、RViz、启动间隔）。
- 合并结果写入 `<运行目录>/configs/sim/params_*.yaml`，通过 `vehicle_config`、`can_config`、
  `ins_config`、`lidar_config`、`bringup_config` 传给 `simulator.launch.py`。
- `channel`、`mission_mode`、`auto_start`、`track_file` 也在对应模块段维护；
  `modules` 中出现模块 YAML 不存在的键会直接报错。

命令行 `name:=value` 优先，且会合并回 `modules`：

```bash
./start_simulator.sh auto_start:=false
./start_simulator.sh --config /path/to/simulator_defaults.yaml --rviz
```

### 4.3 配置文件对照

| 用途 | 实际文件 |
| --- | --- |
| 仿真 LiDAR | `WUTA-SIM/perception_simulation/config/lidar_simulator.yaml` |
| 仿真 INS（submodule） | `WUTA-SIM/ins_simulator/config/ins_simulator.yaml` |
| 车辆动力学 | `WUTA-SIM/vehicle_model/src/vehicle_model/config/vehicle_model.yaml` |
| CAN/VCU | `WUTA-SIM/can_simulator/src/can_simulator/config/can_simulator.yaml` |
| 状态桥/辅助节点 | `WUTA-SIM/simulator_bringup/config/simulator_nodes.yaml` |
| 赛道 | 全部位于 `WUTA-SIM/perception_simulation/tracks/` |
| 感知/地图/规划/控制 | 各 FSD package 的 `config/*.yaml` |
| KISS-ICP | `WUTA-FSD/.../localization/kiss_icp_wrapper/config/kiss_icp_hesai128.yaml` |
| EKF | `WUTA-FSD/.../localization/localization_manager/config/ekf.yaml` |
| NDT/保存地图 | `WUTA-FSD/.../localization/ndt_localization/config/ndt_localization.yaml` |
| RViz | `WUTA-SIM/simulator_bringup/rviz/wuta_simulator.rviz` |
| 后融合 | `WUTA-FSD/.../perception/detection_fusion/config/fusion.yaml` |

### 4.4 赛道文件

标准赛道为 `trackdrive.yaml`、`skidpad.yaml` 与 `acceleration.yaml`；`trackdrive1.yaml`
已删除，新的默认/测试配置不得再引用它。不要把生成的 `/tmp/wuta_*.yaml`/PCD 当作源码。

赛道名优先命中已安装的 `lidar_sim/tracks/`（构建时由 `perception_simulation/tracks/` 复制），
未安装时回退到源码目录。调试源码或新版本 YAML 时请传绝对 `track_file:=...`，确保 LiDAR、
真值地图和车辆模型加载同一文件。车辆起点由所选赛道 YAML 的 `track.start_pose` 决定，
不通过启动参数传入。

## 5. 调试模式

### 5.1 规划/控制隔离（真值地图）

`track_truth_map_publisher` 是 `/mapping/cone_map` 的唯一来源。默认首个正式圈后才闭环。
规划必须从锥桶位置和颜色生成中心线，不能直接读取赛道参考轨迹。真值地图不替代定位：
车辆真值用于传感器模拟与结果对照，位姿始终经 INS、EKF 和定位管理器输出。

### 5.2 手动发车

用 `./start_simulator.sh auto_start:=false --rviz` 启动。待自检通过、心跳上线、模拟 VCU
状态 8 满 5 s 且任务机 READY 后，在同一 ROS 环境发一次 RES GO：

```bash
ros2 topic pub --once /sim/can_res_command std_msgs/msg/UInt8 '{data: 19}'
```

不要人为发布定位就绪或任务状态。`launch_fsd:=false` 只运行基础仿真、CAN 和定位，不自动驾驶。

### 5.3 急停和控制权限

- `0x301` 为 DLC=1、50 ms，首次 1 前的 0 禁止发车。上线后的 0、心跳超时、GO 后控制帧超时或 RES 急停触发模拟 VCU 锁存；RES 急停不受上线条件限制。
- 普通驾驶急停后 FSD 清零一次并停发控制，已开门的 CAN 接口发一次离线中位 `0x210`，持续发 `0x301=0`。模拟 VCU 立即请求满制动并每 0.1 s 维持；车辆模型执行，不能靠恢复心跳解锁。正常 FINISH 不走急停。

### 5.4 LiDAR 与 RViz

- Hesai 128 参数默认值在 `lidar_simulator.yaml`，系统启动时由 `modules.lidar_simulator` 覆盖：
  `fov_deg: 360.0` 请求最大前向窗口，但外部 `track_loader` 子模块仍有独立车前方过滤；
  `120°` 只用于显式退化测试。`track_file` 仍由 launch 注入。
- 整车闭环保留 `enable_occlusion: true`，同时使用 `max_range: 20.0` 与下游检测距离一致。
- `show_track_labels: false` 默认关闭完整赛道的 ID/type 文字，仅保留锥桶 marker。
- RViz 默认关闭 `/hesai/pandar` 原始点云和 `/perception/lidar/cones_viz` 未知色检测层。
  检查颜色时优先看 `/sim/lidar/track_cones` 与 `/mapping/cone_map_viz`。
- RViz 中中心线为品红细线、实际行驶轨迹为黄色、MPC 路径箭头按速度渐变色；
  `/control/target_viz` 的路径箭头和预测线可分别由 `visualization.arrow.enabled`、
  `visualization.prediction.enabled` 关闭。
- RViz 的 `MarkerArray` 使用真实 `Topic` 字段；看到 `visualization_marker_array`
  表示 RViz 回退到默认占位而非系统发布者。

### 5.5 时序与路径调试

- 动态数据按 ROS 采样戳判断年龄，断流和持续故障按单调时钟判断。零戳、超前超过 50 ms、过期、重复和倒序样本不得续期。无 Header 的状态按本地接收计时。
- 普通驾驶必需的位姿、速度、任务、许可流、路径、控制失效默认 0.5 s 锁存；GNSS 非 4 或受监控传感器断流默认 2 s，启动自检宽限 4 s。心跳、GO 后控制帧和车辆执行器输入各自独立监控 0.5 s。
- 冻结几何可以复用，局部路径不得刷新旧时间戳掩盖失效。车辆外层 `dt=0.02 s` 仅启动时指定，每步默认积分 40 次、只发布一次里程计。
- 路径调试同时观察 `/control/target_viz` 与 `/planning/driven_trajectory_viz`。
  前者是 MPC 处理的最终参考路径、预测与匹配点；后者来自定位估计且只做显示平滑。判断仿真车辆真实轨迹应对照
  `/sim/ground_truth`。

### 5.6 定位链

INS 是 `WUTA-SIM/ins_simulator` submodule，默认与 KISS-ICP + EKF 一起启动；默认由
`/sim/ground_truth -> /chcnav/odometry -> ekf_node -> /localization/pose` 约束定位。
KISS 的 `/kiss/odometry` 保留用于诊断和 map_saver，不直接把全局 pose 送进 EKF；仅当
`fuse_kiss_odometry:=true` 时，sanitizer 才把通过检查的增量速度/yaw rate 送入 EKF。

### 5.7 赛项规则约束

- Trackdrive 只在正式 `/system/lap_count` 达到 `MissionState.trackdrive_finish_laps` 后切换停车路径。`path_generator` 固定过线投影，沿中心线弧长从 `anchor.brake=0.0 m` 到 `anchor.stop=25.0 m` 对速度平方做线性插值，保留曲率限速，末点速度为零。不要把滚动路径末点当作停车点，也不要通过修改 PID 强制全段禁油。停稳后由控制器上报 `/system/mission_complete`，任务机复核圈数才进入 `FINISH`。
- Acceleration 的规则源为 [FSAC 2026 赛规](../reference/FSAC2026_RULES.md) 与
  `acceleration.yaml`：起步 `x=-0.30 m`，计时区 `x=0..75 m`，停止点为 `x=160 m`
  （终点线后 85 m）。修改路径速度剖面时必须保持终点线前不制动、停止区内停车。
- Skidpad/Acceleration 的零速终点不得在进入 `finish_position_tolerance` 前推进为当前进度点。

## 6. 运行检查

```bash
ros2 node list
ros2 topic list -t
ros2 topic info -v /sim/lidar/track_cones
ros2 topic echo --once /chcnav/odometry
ros2 topic echo --once /kiss/odometry
ros2 topic echo --once /odometry/filtered
ros2 topic echo --once /localization/pose
ros2 run tf2_tools view_frames
```

最小闭环应具备 `vehicle_model`、`lidar_simulator`、`can_simulator`、`ins_simulator`、
`kiss_icp_node`、`ekf_node`、`localization_manager`、`simulation_bridge` 与
`map -> odom -> base_link -> lidar`。完整默认链再包含 `track_truth_map_publisher`、
`mission_manager`、`boundary_detector_node`、`path_generator_node`、`controller_node` 和 `wuta_logger`。
用 `ros2 param get /mission_manager trackdrive_finish_laps` 核对实际完赛圈数。

RViz Fixed Frame 设为 `map`。若 `Visible Cones` 报 transform 错误，检查
`/odometry/filtered`、静态 `map -> odom`、EKF 的 `odom -> base_link` 和静态
`base_link -> lidar`；若 MarkerArray topic 显示为 `visualization_marker_array`，
重新加载本仓库安装的 RViz 配置。

## 7. 开发工作流

1. 在所属 package 修改源码、launch 或 config；接口变更同时修改 `msg` 定义、调用方和
   [系统架构与接口](../explanation/ARCHITECTURE.md)。
2. 按最小范围构建，例如：

   ```bash
   cd WUTA-SIM
   colcon build --packages-select lidar_sim simulator_bringup --symlink-install
   ```

3. source 两层 install 后运行对应 launch；不要让旧 ROS/RViz 进程混入测试。
4. 检查接口与 TF：`ros2 node list`、`ros2 topic list -t`、
   `ros2 run tf2_tools view_frames`。
5. 运行已有 LiDAR 核心测试：

   ```bash
   cd WUTA-SIM/perception_simulation
   python3 -m pytest tests/test_lidar_core.py -q
   ```

## 8. 代码与 Git 规范

- C++：遵循现有 rclcpp 风格，类放 `include/<package>/`，实现放 `src/`；使用
  `ament_target_dependencies` 声明依赖；提交前执行 `colcon build`。
- Python：4 空格缩进与现有 `rclpy` 生命周期结构；通过 `setup.py` 的
  `console_scripts` 暴露节点。
- ROS 命名：全局接口使用绝对名（如 `/planning/...`）；frame 名使用
  `map`、`base_link`、`lidar`，新增 frame 必须同时记录发布者。
- Git：一个提交只处理一个可审查目的；提交信息使用动词开头，例如
  `fix(rviz): restore marker topics`。不提交 `build/`、`install/`、`log/` 或临时地图。
- 子模块：主仓库只记录 commit 指针。先在子模块内提交并推送，再回主仓库提交指针；
  子模块里改代码前先 `git switch main`（`WUTA-FSD` 用 `mpc_test`），避免在 detached HEAD
  上提交出远程不存在的指针。

## 9. 新增 package 清单

新增 ROS package 前，至少提供 `package.xml`、CMakeLists/setup.py、可执行入口、launch 或
明确运行说明、config（若有参数）、测试和文档。若新增 topic/service/action，必须在合并前
更新 [系统架构与接口](../explanation/ARCHITECTURE.md) 中的节点表和接口表。

## 10. 独立感知包开发

现有感知包保留供独立开发，整车启动入口不提供检测融合模式。

新消息需先构建 wuta_msgs，再构建 camera_detection、lidar_detection、detection_fusion、
cone_map_builder、boundary_detector 和 mission_manager，最后构建 simulator_bringup overlay。

算法测试分别在 camera_detection 和 detection_fusion 包内运行
`PYTHONPATH=. python3 -m pytest test -q`。模拟检测用于接口与算法回归，不能用于评价模型精度。
