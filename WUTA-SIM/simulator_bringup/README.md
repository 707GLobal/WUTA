# simulator_bringup

`simulator_bringup` 是 WUTA 仿真系统的统一 ROS 2 启动包。各模拟器仍是独立包；
本包通过包含它们各自的 launch 文件进行编排，并可选启动 WUTA-FSD Level A
闭环。默认定位链由 `ins_simulator`、KISS-ICP、EKF 和 localization_manager 组成：
INS 将 ground truth 加噪后发布 `/chcnav/odometry`、`/chcnav/velocity` 和
`/chcnav/gnss_status`（`UInt8=4`），KISS-ICP 从 `/hesai/pandar` 生成
`/kiss/odometry` 供诊断和地图保存；默认 EKF 使用 INS 的位姿、纵向速度和 yaw rate，融合后经
localization_manager 发布 `/localization/pose`。可显式启用经过一致性检查的 KISS 增量速度融合。

## Dependency order

1. `vehicle_model` 先启动，接收 WUTA-FSD 的
   `autoware_msgs/msg/Command`（只订阅 `/sim/can_control_command`），发布 `/sim/ground_truth`。
2. `lidar_sim` 在 ground truth 源启动后再启动。
3. `can_simulator`（严格 VCU，`vcan0`）、`lidar_sim` 与 `ins_simulator` 默认启动；INS
   发布 `/chcnav/odometry`、`/chcnav/velocity` 和 `/chcnav/gnss_status`。
4. 随后默认启动 KISS-ICP、EKF 和 localization_manager，产生统一定位输出；默认不把 KISS
   全局位姿注入 EKF。
5. 启用 `launch_fsd` 时，WUTA-FSD 按数据流顺序启动：
   `lidar_detection` -> `cone_map_builder` -> `boundary_detector` ->
   `mission_manager` -> `path_generator` -> `controller`.

`simulation_bridge` 负责就绪状态、计时与延迟；出发/模式/急停由 `can_interface` 从
`0x1E4`/`0x501` 解析，bridge 不再发布这三类输入。`mission_manager` 是唯一的
`/system/mission_state` 发布者：就绪后进入 `READY`，收到开始输入进入 `EXPLORE`。
Trackdrive 完成首圈建图并通过地图、定位和冻结中心线门槛后进入 `RACE`，第三圈后进入
`FINISH`；Skidpad/Acceleration 仍由控制器的 `/system/mission_complete` 完成。
默认的 `/localization/pose` 与动态 `odom -> base_link` TF 由融合定位链发布；bridge 的真值
pose publisher 和 TF broadcaster 仅在 `use_ground_truth_localization:=true` 时创建。
根目录默认配置为 `false`，因此正常启动只有 `localization_manager` 发布
`/localization/pose`。

RViz 默认显示 `/system/status_viz`：任务模式、`EXPLORE/FINISH` 状态、
`/system/mission_complete` 对应的完成状态、`/sim/ground_truth` 的速度和位置、最近单圈用时以及
LiDAR 到控制命令的延迟。该话题只用于调试显示，
不参与控制或定位。

### 单圈用时与仿真延迟

`simulation_bridge` 在 `EXPLORE/MAPPING_DONE/RACE` 中以 `/sim/ground_truth` 的真值位姿和时间戳计时：
Acceleration 为 `x=0` 到 `x=75 m`，Skidpad 为 `x=0` 同向跨线的一圈，Trackdrive 为两个橙色锥桶
定义的 `x=0` 起终线一圈。每次完成发布 `/system/lap_time`（`std_msgs/Float64`，秒）。

每个 `/control/command` 均带有控制器填写的 `header.stamp`；bridge 发布
`/system/simulator_latency`（`std_msgs/Float64`，秒）为该时间戳减去最新
`/hesai/pandar.header.stamp`。可直接观察：

```bash
ros2 topic echo /system/lap_time
ros2 topic echo /system/simulator_latency
```

### Loaded Track Cones 真值快捷模式

规划和控制调试可跳过 LiDAR 检测与 `cone_map_builder`，直接把与 RViz
`/sim/lidar/track_cones` 相同 YAML 加载结果转换为 `/mapping/cone_map`：

```bash
./start_simulator.sh --rviz use_track_truth_map:=true
```

该模式启动 `track_truth_map_publisher`，并停用 `lidar_detection_node` 与
`cone_map_builder_node`，确保 `/mapping/cone_map` 只有一个发布者；`boundary_detector`、
`path_generator` 和 `controller` 仍照常启动。它把锥桶正确颜色直接赋给 ConeMap，模拟相机
提供可靠颜色；仅用于隔离验证规划/控制，不能用于评估感知或建图。
`track_truth_map_publisher` 同时将完全相同的算法输入地图渲染为
`/mapping/cone_map_viz`（`MarkerArray`）；因此现有 RViz 的 **Cone Map** 项在此模式下
仍会显示蓝、黄、橙锥桶。`/sim/lidar/track_cones` 本身仍是仅供 RViz 的 `MarkerArray`。
真值 `ConeMap` 第一圈保持 `is_closed=false`，收到正式 `/system/lap_count=1` 后置
`is_closed=true`。它只提供锥桶坐标和颜色，不向规划发布 YAML 中心线；完整中心线仍由
`boundary_detector` 从闭环 ConeMap 生成、排序、验收并冻结。

### 模拟相机颜色注入模式

需要验证实际 LiDAR 检测、去重和闭环建图时，关闭真值地图快捷模式，并只把赛道 YAML
中的正确颜色赋给当前帧检测锥桶：

```bash
./start_simulator.sh --rviz \
  use_track_truth_map:=false \
  use_simulated_cone_colors:=true
```

此时数据链为
`/hesai/pandar -> lidar_detection -> /perception/lidar/cones_raw
-> simulated_cone_colorizer -> /perception/lidar/cones -> cone_map_builder`。
颜色节点使用检测时间戳对应的 `/sim/ground_truth` 位姿，把检测中心转换到 `map`，在
`1.0 m` 门限内匹配 YAML 锥桶并只复制颜色；坐标、命中次数、去重、闭环判定和
`/mapping/cone_map` 均仍由在线检测与 `cone_map_builder` 产生。未匹配检测保留为未知色，
且该模式会关闭 builder 的左右位置颜色启发式，避免错误颜色覆盖模拟相机结果。

`use_track_truth_map` 与 `use_simulated_cone_colors` 解决不同问题：前者隔离验证规划/控制，
后者验证感知到建图的完整几何链路。当前默认 `use_track_truth_map: true`，即直接注入
赛道坐标与颜色；两者都只是无相机仿真替代，接入真实相机后应由
`camera_detection`/`detection_fusion` 提供颜色。

将 `use_simulated_cone_colors:=false` 时，传统 LiDAR 检测仍输出未知色，builder 以
锥桶距离车辆最近的一次观测左右侧作为无相机兜底。该标签不是语义识别结果；闭环后如果
少量侧别错误破坏蓝黄配对，`boundary_detector` 会从同一在线 ConeMap 的局部边界切向筛选
横跨赛道锥桶对，并在原覆盖率与闭合距离门槛下生成全局中心线。真值模式与真实建图模式的
地图都会在正式 `/system/lap_count=1` 时冻结，几何回环检测作为提前到达或圈次话题异常时的兜底。

LiDAR 调参集中在 `perception_simulation/config/lidar_simulator.yaml`：`fov_deg: 360.0`
把当前外部 `track_loader` 子模块允许的前向窗口扩到最大，保证急弯中两侧锥桶仍可见；
该子模块目前仍有独立的车前方过滤，因此这还不等同于真实 Hesai 128 的完整水平环视。
`max_range: 20.0` 与 `lidar_detection.max_detection_range` 对齐：既过滤紧邻赛段中被
边界遮挡的锥桶，也避免为检测器必然丢弃的 20–50 米锥桶执行遮挡计算；
`enable_occlusion: true` 保留视线遮挡，`show_track_labels: false` 关闭逐锥 ID/type
文字以降低 RViz CPU 占用。遮挡判定批量变换静态赛道锥桶，并用向量化 AABB 相交测试
保持 10 Hz 扫描更新。顶层 launch 只注入 `track_file`，不再重复声明这些调参项；需要
临时覆盖时直接改 YAML，或在启动命令后追加 `--ros-args -p fov_deg:=120.0`。

### RViz 手动就绪调试

需要手动控制状态机就绪时，以 `./start_simulator.sh manual_ready:=true` 启动（模块参数，
也可直接改 `simulator_defaults.yaml` 的 `modules.simulation_bridge`）。bridge 会在 RViz
点击前保持 `/system/lidar_ready=false` 与 `/system/localization_ready=false`；选择 RViz
工具栏的 **Publish Point** 后在地图任意位置点击一次，即锁存就绪。配合
`auto_start:=false`（`modules.can_simulator`）可先停在 `READY`，再从终端发布
`/system/start_command=true`；若保留 `auto_start: true`，点击后会自动进入 `EXPLORE`。

## Build

推荐从仓库根目录使用一键脚本。它会先调用 WUTA-FSD 自带的
`ros2_ws/build_ws.sh` 完整构建 16 个 FSD 包，再构建模拟器 overlay：

```bash
cd /path/to/WUTA
./start_simulator.sh
```

### 一键脚本用法

| 参数 | 作用 |
|---|---|
| 无参数 | 增量构建完整 WUTA-FSD 和模拟器，然后启动完整闭环 |
| `--clean` | 清理两个工作区后重新完整构建并启动 |
| `--build-only` | 完成构建后退出，不启动 ROS 节点 |
| `--skip-build` | 使用已有安装空间直接启动 |
| `--rviz` | 启动时同时打开 RViz2 默认可视化配置 |
| `--config PATH` | 读取 YAML 构建/启动默认参数；命令行标志与 `name:=value` 可覆盖其中任意项 |
| `-h` / `--help` | 显示脚本帮助 |
| `--` | 后续参数全部原样传给 ROS launch |

构建和启动示例：

```bash
# 默认：增量构建并启动模拟器和 WUTA-FSD
./start_simulator.sh

# 默认闭环，并同时打开 RViz2
./start_simulator.sh --rviz

# 清理两个工作区，完整重建后启动
./start_simulator.sh --clean

# 只构建，不启动
./start_simulator.sh --build-only

# 清理后只构建，用于验证完整构建
./start_simulator.sh --clean --build-only

# 使用已有构建结果启动完整闭环
./start_simulator.sh --skip-build

# 使用已有构建结果启动完整闭环，并打开 RViz2
./start_simulator.sh --skip-build --rviz

# 只启动模拟器，不启动 WUTA-FSD 算法链
./start_simulator.sh --skip-build launch_fsd:=false

# 选择赛道和任务模式
./start_simulator.sh track_file:=skidpad mission_mode:=skidpad

# Skidpad 完整闭环并打开 RViz（赛道 YAML 起点为 -15 m）
./start_simulator.sh --rviz track_file:=skidpad mission_mode:=skidpad

# Acceleration：-0.30 m 起步，75 m 计时，100 m 停止区
./start_simulator.sh --rviz track_file:=acceleration mission_mode:=acceleration

# 真值定位调试：不启动 INS、KISS-ICP 或 EKF
./start_simulator.sh --skip-build use_ground_truth_localization:=true

# 使用另一套启动默认值；命令行参数优先
./start_simulator.sh --config config/simulator_defaults.yaml \
  track_file:=skidpad mission_mode:=skidpad

# 调整依赖阶段之间的启动间隔
./start_simulator.sh startup_delay:=1.0

# 使用自定义赛道（起点由该 YAML 的 track.start_pose 决定）
./start_simulator.sh -- track_file:=/path/to/track.yaml
```

手动构建时，必须先完整构建并加载 WUTA-FSD，再构建模拟器 overlay。这样
`vehicle_model` 才能找到 `autoware_msgs`：

```bash
cd /path/to/WUTA/WUTA-FSD/ros2_ws
./build_ws.sh
source install/setup.bash

cd ../../WUTA-SIM
colcon build --base-paths . --symlink-install \
  --packages-up-to simulator_bringup
source install/setup.bash
```

## Run

```bash
ros2 launch simulator_bringup simulator.launch.py
```

Useful overrides（`auto_start` / `manual_ready` 等模块参数通过一键脚本或
`simulator_defaults.yaml` 的 `modules` 段设置）：

```bash
ros2 launch simulator_bringup simulator.launch.py launch_fsd:=false
ros2 launch simulator_bringup simulator.launch.py launch_rviz:=true
./start_simulator.sh track_file:=skidpad mission_mode:=skidpad
ros2 launch simulator_bringup simulator.launch.py startup_delay:=1.0
ros2 launch simulator_bringup simulator.launch.py use_ground_truth_localization:=true
./start_simulator.sh auto_start:=false
ros2 launch simulator_bringup simulator.launch.py \
  track_file:=trackdrive mission_mode:=trackdrive
ros2 launch simulator_bringup simulator.launch.py \
  use_track_truth_map:=false use_simulated_cone_colors:=true
ros2 launch simulator_bringup simulator.launch.py \
  track_file:=/path/to/track.yaml
```

`track_file` 和 `mission_mode` 应选择同一比赛项目。直接 `ros2 launch` 时模块参数取模块
YAML 默认值；切换赛项/赛道建议用 `./start_simulator.sh`，脚本会把同一份值注入
can_simulator、bridge 与 mission_manager。车辆起点直接从所选赛道 YAML 的
`track.start_pose` 读取；修改赛道起点只需改该 YAML，不再传 `start_x/start_y/start_yaw`。

Trackdrive 正式圈次由 `mission_manager` 使用 `/localization/pose` 穿越有限起终线计算并发布
`/system/lap_count`；完成圈数由 FSD
[`mission_manager.yaml`](../../WUTA-FSD/ros2_ws/src/system/mission_manager/config/mission_manager.yaml)
唯一决定（默认 3 圈，之后进入 `FINISH` 并停车）。`simulation_bridge` 的真值跨线只发布
`/system/lap_time` 并核对正式圈次，不拥有完成权，也不再接收完成圈数参数。

定位相关参数如下。`use_ground_truth_localization:=true` 是唯一推荐的“无需 INS/EKF”调试
方式：启动文件会自动关闭 INS、KISS-ICP、EKF 与 localization_manager，并由 bridge 发布
真值 `/localization/pose` 和 `map -> base_link`。不要只设置 `launch_ins:=false`，否则 EKF
失去 INS 输入；也不要只设置 `launch_localization:=false` 后启动 FSD，因为控制链将没有
`/localization/pose`。

| 场景 | 参数 | 结果 |
| --- | --- | --- |
| 默认闭环 | 不传定位参数（`fuse_kiss_odometry:=false`） | KISS 持续提供诊断；INS 约束 EKF，EKF 发布 `odom -> base_link`；不是直接真值定位 |
| 可选 KISS 速度冗余 | `fuse_kiss_odometry:=true` | sanitizer 检查 KISS 增量，只把车体系速度/yaw rate 送入 EKF；KISS 全局 pose 不融合 |
| 真值定位调试（不接 INS/EKF） | `use_ground_truth_localization:=true` | bridge 发布真值 pose/TF；INS 与融合定位自动关闭 |
| 仅仿真传感器/RViz | `launch_fsd:=false use_ground_truth_localization:=true` | 不启动 FSD 感知、规划、控制；保留真值传感器与 TF |

其他常用 launch 参数：`auto_start:=false` 停留在 `IDLE` 等待外部任务状态；车辆起点由
`track_file` 指向的赛道 YAML 中 `track.start_pose` 决定（Skidpad `-15 m`、
Acceleration `-0.30 m`、Trackdrive `0 m` 已写在各自赛道文件里）。

### 各模块参数 YAML

各仿真模块的参数分两层：包内 `config/*.yaml` 是独立启动时的默认值；
[`config/simulator_defaults.yaml`](../../config/simulator_defaults.yaml) 的 `modules` 段
按模块列出全部可调项（含 `channel`、`mission_mode`、`auto_start`、`track_file`、
`manual_ready` 等运行时项），系统启动时覆盖模块默认值。`launch_arguments` 只保留启动编排项。

| 模块 | 模块默认文件 | 顶层派生/注入项 |
| --- | --- | --- |
| `vehicle_model` | `WUTA-SIM/vehicle_model/src/vehicle_model/config/vehicle_model.yaml` | `start_x/y/yaw`（来自赛道 YAML） |
| `can_simulator` | `WUTA-SIM/can_simulator/src/can_simulator/config/can_simulator.yaml` | 无；`channel` 同时派生给 FSD `can_interface` |
| `ins_simulator` | `WUTA-SIM/ins_simulator/config/ins_simulator.yaml` | 无 |
| `lidar_sim` | `WUTA-SIM/perception_simulation/config/lidar_simulator.yaml` | 无；`track_file` 同时派生给起点与辅助节点 |
| `simulator_bringup` 辅助节点 | `WUTA-SIM/simulator_bringup/config/simulator_nodes.yaml` | `track_file`、真值定位、`map_frame`、`mission_mode_cmd` |

### 启动默认参数配置

根目录的 [`config/simulator_defaults.yaml`](../../config/simulator_defaults.yaml) 是
`start_simulator.sh` 的默认参数来源，分为三段：

- `build`：`clean`、`skip_build`、`build_only`
- `launch_arguments`：启动编排项（`launch_fsd`、建图/融合模式、定位链路、RViz、启动间隔）
- `modules`：各仿真模块的全部可调参数，系统启动时覆盖模块 `config/*.yaml`

脚本使用 PyYAML 解析配置，把 `modules` 合并进模块默认 YAML，生成
`<运行目录>/configs/sim/params_*.yaml` 后传给 `simulator.launch.py`，并据此派生
`can_device`、`mission_mode`、`track_file` 等内部参数；若出现模块 YAML 中不存在的键会直接
报错。命令行模块参数会被合并回 `modules`。使用另一份配置可传入：

```bash
./start_simulator.sh --config /path/to/simulator_defaults.yaml --rviz
```

## RViz2 visualization

推荐直接用一键脚本启动完整闭环和 RViz2：

```bash
cd /path/to/WUTA
./start_simulator.sh --rviz
```

若已经构建完成，可跳过构建：

```bash
cd /path/to/WUTA
./start_simulator.sh --skip-build --rviz
```

该命令等价于启动 `simulator_bringup` 时传入 `launch_rviz:=true`，并加载默认
RViz 配置：

```bash
ros2 launch simulator_bringup simulator.launch.py launch_rviz:=true
```

默认配置文件安装在：

```text
share/simulator_bringup/rviz/wuta_simulator.rviz
```

源码路径为：

```text
WUTA-SIM/simulator_bringup/rviz/wuta_simulator.rviz
```

默认 RViz 设置：

| Display | Topic | 用途 |
|---|---|---|
| `TF` | `map -> odom -> base_link -> lidar` | 坐标系关系 |
| `Odometry` | `/sim/ground_truth` | 车辆真值位置 |
| `PointCloud2` | `/hesai/pandar` | LiDAR 仿真点云 |
| `MarkerArray` | `/sim/lidar/visible_cones` | LiDAR 当前可见锥筒 |
| `MarkerArray` | `/sim/lidar/track_cones` | 从赛道 YAML 读取的全量锥筒地图 |
| `MarkerArray` | `/perception/lidar/cones_viz` | 感知检测锥筒 |
| `MarkerArray` | `/mapping/cone_map_viz` | 建图后的全局锥筒地图 |
| `MarkerArray` | `/planning/centerline_viz` | 规划中心线 |
| `MarkerArray` | `/control/target_viz` | 最终路径 + MPC 预测/匹配点/状态 |

RViz 的 `Fixed Frame` 已配置为 `map`。`/hesai/pandar` 点云已配置为
`Best Effort` QoS，以匹配传感器数据发布方式。

只可视化模拟器、不启动 WUTA-FSD 算法链时：

```bash
./start_simulator.sh --skip-build --rviz launch_fsd:=false
```

此时可见的主要 topic 是 `/sim/ground_truth`、`/hesai/pandar` 和
`/sim/lidar/visible_cones`、`/sim/lidar/track_cones`；感知、建图、规划和控制相关
可视化 topic 不会发布。

也可以手动启动 RViz2：

```bash
source /opt/ros/humble/setup.bash
source /path/to/WUTA/WUTA-FSD/ros2_ws/install/setup.bash
source /path/to/WUTA/WUTA-SIM/install/setup.bash
rviz2 -d /path/to/WUTA/WUTA-SIM/install/simulator_bringup/share/simulator_bringup/rviz/wuta_simulator.rviz
```

常用检查命令：

```bash
ros2 topic list
ros2 topic hz /hesai/pandar
ros2 topic hz /perception/lidar/cones
ros2 topic hz /mapping/cone_map
ros2 topic hz /planning/centerline
ros2 run tf2_tools view_frames
```

如果 RViz 提示 `No transform from [lidar] to [map]`，先确认仿真仍在运行，并检查静态
`map -> odom`、EKF 的 `odom -> base_link`、以及静态 `base_link -> lidar`。如果只缺点云显示，检查 `/hesai/pandar` Display 的
`Reliability Policy` 是否为 `Best Effort`。

## 独立双目后融合实验

`./start_simulator.sh use_detection_fusion:=true --rviz`，或
`ros2 launch simulator_bringup simulator.launch.py use_detection_fusion:=true`。
该模式以模拟相机检测进入 detection_fusion，LiDAR 点云经过真实检测代码，不直接读取 YAML
作为 ConeMap；默认定位为 INS/EKF。总开关默认 `false`；相机模拟不是 YOLO 推理或真实
深度图渲染。
