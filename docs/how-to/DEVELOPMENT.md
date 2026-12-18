# WUTA 开发与运行指南

当前颜色接口为 RED=0、YELLOW=1、BLUE=2、ORANGE=3、UNKNOWN=4，FSAC 2027 语义为
蓝左、黄右、红起终区、橙起终线。默认仿真走真值注入（`use_track_truth_map:=true`），
感知链路暂不启用。颜色语义见 [系统架构](../explanation/ARCHITECTURE.md#10-锥桶颜色在各层的约定)；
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

# 真值定位调试：自动关闭 INS/KISS-ICP/EKF，由 bridge 发布真值定位
./start_simulator.sh --skip-build use_ground_truth_localization:=true

# 双目模拟 / LiDAR 后融合
./start_simulator.sh --rviz use_detection_fusion:=true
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
- 仅少量运行时参数由 launch 注入，如 `mission_manager` 的 `mission_mode`、
  `wuta_logger` 的 `record.run_dir`。
- `--symlink-install` 下修改 YAML 后重启节点或整套仿真即可生效，无需重新编译。

### 4.2 SIM 参数

- 各模拟器包的 `config/*.yaml` 是独立启动默认值。
- 统一入口为根目录 `config/simulator_defaults.yaml` 的 `modules` 段，`start_simulator.sh`
  启动时按模块合并覆盖；`launch_arguments` 只保留启动编排项（启动哪些链路、RViz、启动间隔）。
- 合并结果写入 `<运行目录>/configs/sim/params_*.yaml`，通过 `vehicle_config`、`can_config`、
  `ins_config`、`lidar_config`、`bringup_config` 传给 `simulator.launch.py`。
- `channel`、`mission_mode`、`auto_start`、`track_file`、`manual_ready` 也在对应模块段维护；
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
真值地图和颜色节点加载同一文件。车辆起点由所选赛道 YAML 的 `track.start_pose` 决定，
不通过启动参数传入。

## 5. 调试模式

### 5.1 规划/控制隔离（真值地图）

`./start_simulator.sh use_track_truth_map:=true --rviz` 从同一赛道 YAML 发布
`/mapping/cone_map`，并自动停用 LiDAR 检测与 cone_map_builder。该模式只把锥桶坐标和正确颜色
作为模拟相机结果，首个正式圈后才闭环；规划仍必须从 ConeMap 生成中心线，不得读取 YAML
reference centerline，也不得用该模式评价感知、定位或建图。

### 5.2 仅模拟相机颜色

`./start_simulator.sh use_track_truth_map:=false use_simulated_cone_colors:=true --rviz`：
检测器改发 `/perception/lidar/cones_raw`，颜色节点按采样时刻真值位姿匹配 YAML 后改发
`/perception/lidar/cones`。它只修改 `color`；坐标、去重、命中次数、闭环和 ConeMap
均来自在线链路。未匹配锥桶保持未知色，builder 的位置颜色启发式在此模式下关闭。

### 5.3 手动状态机与真值定位

```bash
./start_simulator.sh manual_ready:=true auto_start:=false --rviz
```

在 RViz 选择 **Publish Point** 并点击地图后，bridge 才发布 ready，状态机进入 `READY`；
随后可发布 `/system/start_command=true` 进入 `EXPLORE`。不要另启 MissionState 发布者。

需要跳过 INS/KISS/EKF 时使用 `use_ground_truth_localization:=true`；启动文件会自动关闭
INS、KISS-ICP、EKF 和 localization_manager，由 bridge 发布真值 `/localization/pose` 与 TF。
不要与默认 EKF TF 同时开启。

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

- 点云、ConeArray 必须保留采样时间；`cones_viz` 必须在采样时刻精确转换到 `map` 后发布，
  禁止用零时间戳将历史检测套用到当前 TF。
- ConeMapBuilder 只使用检测采样时刻 TF；暂时不可用时在 `pending_detection_timeout_sec`
  内排队重试，默认不使用 latest TF。
- 闭环冻结前会以现有 `merge_distance` 合并已收敛的重复轨迹；不要为了消除重复堆叠而扩大
  在线半径，以免紧邻赛段的真实锥桶被合并。
- 路径调试同时观察 `/control/target_viz` 与 `/planning/driven_trajectory_viz`。
  前者是 MPC 处理的最终参考路径、预测与匹配点；后者来自定位估计且只做显示平滑。判断仿真车辆真实轨迹应对照
  `/sim/ground_truth`。

### 5.6 定位链

INS 是 `WUTA-SIM/ins_simulator` submodule，默认与 KISS-ICP + EKF 一起启动；默认由
`/sim/ground_truth -> /chcnav/odometry -> ekf_node -> /localization/pose` 约束定位。
KISS 的 `/kiss/odometry` 保留用于诊断和 map_saver，不直接把全局 pose 送进 EKF；仅当
`fuse_kiss_odometry:=true` 时，sanitizer 才把通过检查的增量速度/yaw rate 送入 EKF。

### 5.7 赛项规则约束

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
`map -> odom -> base_link -> lidar`。完整默认链再包含 `lidar_detection_node`、
`cone_map_builder`、`boundary_detector_node`、`path_generator_node`、`controller_node`。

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

## 10. 后融合开发

融合为专项模式：`./start_simulator.sh use_detection_fusion:=true --rviz`，可用
`--skip-build`、`--lightweight`；默认 `use_detection_fusion=false`，轻量回归不传该参数。

该模式启动 `simulated_stereo_detections`、`detection_fusion_node_cpp` 与
`base_link -> sim_camera_left_optical_frame` 静态 TF；LiDAR 点云经过检测代码，
不直接读取 YAML 作为 ConeMap，默认定位为 INS/EKF，融合输出 `/perception/fused/cones`。

新消息需先构建 wuta_msgs，再构建 camera_detection、lidar_detection、detection_fusion、
cone_map_builder、boundary_detector 和 mission_manager，最后构建 simulator_bringup overlay。

算法测试分别在 camera_detection 和 detection_fusion 包内运行
`PYTHONPATH=. python3 -m pytest test -q`。模拟检测用于接口与算法回归，不能用于评价模型精度。
