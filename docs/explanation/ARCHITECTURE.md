# WUTA ROS 2 系统架构与接口

> 依据：`WUTA-SIM/simulator_bringup/launch/simulator.launch.py`、各包
> `package.xml`、`CMakeLists.txt`、`setup.py`、`config/*.yaml` 与节点源码。
> 本文同时描述系统架构和 ROS 接口；接口名、类型与默认值均以当前源码为准。

## 1. System Overview

WUTA 是面向 Formula Student Driverless 赛道的 ROS 2 系统。当前仿真以赛道 YAML 提供锥桶位置和颜色，以模拟 INS 提供定位输入。规划自行生成中心线和控制路径，不读取 YAML 参考轨迹。Controller 经 CAN 接口向模拟 VCU 发送控制请求，车辆模型只执行 VCU 指令。

INS 模拟器已作为默认 submodule 组件接入：它将真值加噪后发布 `/chcnav/odometry`。
默认 bringup 同时启动 KISS-ICP、robot_localization EKF 与 localization_manager：KISS
处理 `/hesai/pandar` 并保留 `/kiss/odometry` 供诊断和地图保存；EKF 默认只融合
`/chcnav/odometry` 的绝对位姿、纵向速度和 yaw rate，再由 localization_manager 统一发布
`/localization/pose`。显式启用 `fuse_kiss_odometry` 时，KISS 增量会先经过一致性检查，且只以
速度/yaw rate 进入 EKF。NDT 组件仍不在默认 bringup。

### 启动边界

- 脚本、GUI 与直接 launch 统一使用 `use_track_truth_map: true`，拒绝 false 和已删除的顶层参数 `use_ground_truth_localization`、`launch_ins`、`launch_localization`、`use_simulated_cone_colors`、`use_detection_fusion`。脚本在停旧进程和构建前校验配置及命令行，launch 在创建节点前拒绝旧参数，不回退到真值定位。
- `launch_fsd=true` 时唯一地图源是 `track_truth_map_publisher`。不启动检测、模拟相机及外参、上色、融合、`cone_map_builder`，不评测这些模块或迁移旧感知颜色规则；源码和独立入口保留。合成点云仍用于雷达自检、KISS 和可视化。
- `launch_fsd=false` 保留车辆、传感器、CAN、定位链与静态 TF；关闭任务机、真值地图、规划、控制和 FSD 记录节点，不保证自动发车。`--smoke` 按模式检查完整闭环或基础输入，不等待感知分支。

## 2. ROS 2 System Architecture

```mermaid
graph TD
  VM[vehicle_model] -->|/sim/ground_truth| LS[lidar_simulator]
  VM -->|/sim/ground_truth| SB[simulation_bridge]
  VM -->|/sim/ground_truth| INS[ins_simulator]
  LS -->|/hesai/pandar| MM[mission_manager]
  LS -->|/hesai/pandar| KISS[kiss_icp_node]
  LS -->|scan stamp| SB
  INS -->|/chcnav/gnss_status, /chcnav/odometry| MM
  KISS -->|/kiss/odometry| KS[kiss_odom_sanitizer_node optional]
  KS -->|/kiss/odometry_sanitized velocity| EKF[ekf_node]
  INS -->|/chcnav/odometry| EKF
  EKF -->|/odometry/filtered| LM[localization_manager]
  INS -->|/chcnav/odometry| LM
  LM -->|/localization/pose| BD[boundary_detector_node]
  LM -->|/localization/pose| PG[path_generator_node]
  LM -->|/localization/pose| CTRL[controller_node]
  LS -->|/sim/lidar/track_cones| RVIZ[RViz2]
  TTM[track_truth_map_publisher] -->|/mapping/cone_map| BD
  TTM -->|/mapping/cone_map| MM
  LS -->|/sim/lidar/visible_cones| RVIZ
  CI[can_interface] -->|/system/start_command, /system/mission_mode_cmd| MM
  CI <-->|/system/emergency| MM
  CTRL <-->|/system/emergency| MM
  CTRL <-->|/system/emergency| CI
  MM -->|/system/mission_state, /system/devices_inspection| CI
  LM -->|/system/localization_ready| MM
  LM -->|/system/localization_confidence, /localization/pose| MM
  LM -->|/system/lap_count| MM
  LM -->|/system/lap_count| SB
  LM -->|/system/lap_count| PG
  LM -->|/system/lap_count| CTRL
  LM -->|/system/lap_count| TTM
  MM -->|/system/mission_state| BD
  BD -->|/planning/centerline| PG[path_generator_node]
  BD -->|/planning/global_centerline_ready| MM
  BD -->|/planning/path_confidence| PG
  MM -->|/system/mission_state| PG
  PG -->|/planning/final_waypoints| CTRL[controller_node]
  INS -->|/chcnav/velocity| CTRL
  MM -->|/system/mission_state| CTRL
  CTRL -->|/control/command| CI
  CI -->|0x210, 0x301 over vcan0| CAN[can_simulator]
  GUI[GUI] -->|/sim/can_res_command| CAN
  CAN -->|0x211/0x501/0x1E4 over vcan0| CI
  CAN -->|/sim/can_control_command| VM
  CTRL -->|command stamp| SB
  CTRL -->|/system/mission_complete| MM
  TFSTATICMAP[static_transform_publisher] -->|map -> odom TF| RVIZ
  EKF -->|odom -> base_link TF| RVIZ
  TFSTATIC[static_transform_publisher] -->|base_link -> lidar TF| RVIZ
```

`mission_manager` 由 `simulator.launch.py` 在 `launch_fsd=true` 时启动，是唯一的
`/system/mission_state` 发布者；正式圈次由 localization_manager 统计并发布
`/system/lap_count`。`ndt_localization` 与 `map_saver` 仍只在源码中实现，未由默认 bringup 启动。

## 3. Node Architecture

| Node（可执行名） | Package | 默认 bringup | 职责；主要输入 → 输出 |
| --- | --- | --- | --- |
| `vehicle_model` | `vehicle_model` | 是 | 自行车模型；只订阅 `/sim/can_control_command` → `/sim/ground_truth` |
| `can_simulator` | `can_simulator` | 是 | 严格 VCU 模拟，`vcan0` 收发 `0x210/0x301/0x501/0x211/0x1E4`；`0x210` → `/sim/can_control_command`；`0x301` 超时发 `0x1E4=0x10` |
| `can_interface` | `can_interface` | 是（`can.device:=vcan0`） | CAN ↔ ROS 适配：`/control/command` → `0x210`、`0x301` 心跳；解析 `0x501/0x211/0x1E4` 为 `/system/mission_mode_cmd`、start 与 emergency；仿真关闭 `go_gate` 与 `mode_cache` |
| `ins_simulator` | `ins_simulator` submodule | 是 | 真值加噪的 CG-410 适配；`/sim/ground_truth` → `/chcnav/odometry`、`/chcnav/velocity`、`/chcnav/gnss_status` |
| `lidar_simulator` | `lidar_sim` | 是 | YAML 赛道/车辆位姿生成点云与真值 marker；`/sim/ground_truth` → `/hesai/pandar`、`/sim/lidar/*` |
| `track_truth_map_publisher` | `simulator_bringup` | 仅 `launch_fsd=true` | YAML 锥桶 → `/mapping/cone_map`；正式圈数达到 `mapping_laps` 后置 `is_closed=true`、`quality_ok=true` |
| `simulation_bridge` | `simulator_bringup` | 是 | 仅真值计时、圈次对照与 LiDAR→命令延迟观测；不发布定位、TF、就绪、模式、启动或急停，不参与驾驶门控 |
| `boundary_detector_node` | `boundary_detector` | 是（`launch_fsd`） | EXPLORE 局部中心线；闭环后优先按蓝左黄右配对，少量侧别错误时以局部边界切向筛选横跨赛道锥桶对，排序验收并冻结全局中心线 |
| `path_generator_node` | `path_generator` | 是（`launch_fsd`） | Trackdrive 从冻结环线切取 120 m 局部地平线（剩余不足 15 m 迟滞重切），重采样 0.5 m 后平滑，按圈次、曲率、可见距离和置信度限速并透传曲率；Skidpad 固定四圈 + 出口停车路径 |
| `controller_node` | `controller` | 是（`launch_fsd`） | 五维 LTV-MPC 输出转角与纵向加速度请求，再经速度 PID 转为开度；Trackdrive/Skidpad/Acceleration 停车后发布 `/system/mission_complete` |
| `mission_manager_node` | `mission_manager` | 是（`launch_fsd`） | 唯一 MissionState 发布者；消费 `ConeMap.quality_ok`、定位就绪与 `/system/lap_count`，下发 `trackdrive_finish_laps`，收到停车完成信号后复核正式圈数；传感器自检故障切 EMERGENCY |
| `localization_manager_node` | `localization_manager` | 是 | EKF/NDT 位姿源切换；发布 `/localization/pose`、ready 与置信度；用定位穿越正式起终线统计并发布 `/system/lap_count` |
| `kiss_icp_node` | KISS-ICP ROS package | 是 | 点云 → `/kiss/odometry`；TF 由 EKF 单独发布 |
| `kiss_odom_sanitizer_node` | `kiss_icp_wrapper` | 仅 `fuse_kiss_odometry=true` | 将 KISS 相邻位姿增量换算为车体系速度/yaw rate，并用有限值、硬速度上限及 INS 一致性检查过滤；不输出 KISS 全局位姿 |
| `ndt_localization_node` | `ndt_localization` | 否 | PCL NDT 匹配；点云、初始位姿、状态 → `/ndt/pose`、路径 |
| `map_saver_node` | `ndt_localization` | 否 | 探索阶段累积/下采样点云并保存 PCD；点云、KISS odom、状态 → `/ndt/map_ready` |
| `ekf_node` / `ukf_node` / `navsat_transform_node` / `robot_localization_listener_node` | `robot_localization`（源码依赖） | 仅 `ekf_node` 是 | 第三方滤波、地理坐标转换和监听工具 |

`autoware_msgs`、`wuta_msgs` 和 `wuta_tools` 是接口/工具包，不提供节点。
`camera_detection` 提供 C++ `stereo_detection_adapter_cpp`（检测框+对齐深度），
并保留 Python `stereo_detection_adapter` 作为备用；
`detection_fusion` 提供 C++ `detection_fusion_node_cpp`（投影/三维一对一关联及位置/颜色融合），
并保留 Python `detection_fusion_node` 作为备用。
这些节点仅供独立启动；`camera_detection` 提供 C++ TensorRT 的
`lwdetr_tensorrt_node` 用于 LW-DETR；默认 YOLO 由 Python `yolov8_node` 使用 TensorRT，
也支持 PT、ONNX。`simulator_bringup` 的 `simulated_stereo_detections` 模拟相机观测。
`kiss_icp_wrapper` 提供上述可选 sanitizer。

`simulation_bridge` 不发布位姿、TF、定位状态、就绪、模式、启动或急停信号。手动发车使用 `auto_start:=false` 和 RES GO，不通过 RViz 点击伪造就绪。脚本和直接 launch 均把所选赛项交给 `can_simulator`，由 `0x501` 经 `can_interface` 传给任务机，不向任务机注入 `mission_mode` 参数。

## 4. Topic Interface

除特别说明外，`create_publisher(..., 10)` / `create_subscription(..., 10)` 表示 depth 10、
可靠、volatile 的默认 QoS；`SensorDataQoS` 表示 best-effort、volatile、keep-last 的传感器 QoS。

| Topic | Type | Publisher | Subscriber | 频率 / QoS |
| --- | --- | --- | --- | --- |
| `/sim/ground_truth` | `nav_msgs/msg/Odometry` | `vehicle_model` | lidar_simulator、ins_simulator、simulation_bridge | vehicle `dt`，默认 50 Hz；depth 50 |
| `/hesai/pandar` | `sensor_msgs/msg/PointCloud2` | `lidar_simulator` | mission_manager、KISS-ICP、simulation_bridge、RViz | 默认 10 Hz；发布 depth 10；采样戳用于延迟对照 |
| `/sim/lidar/visible_cones` | `visualization_msgs/msg/MarkerArray` | `lidar_simulator` | RViz | 随扫描；depth 10；`lidar` frame；marker stamp=0（最新 TF） |
| `/sim/lidar/track_cones` | `visualization_msgs/msg/MarkerArray` | `lidar_simulator` | RViz | 启动时一次；Reliable + Transient Local；`map` frame |
| `/chcnav/velocity` | `geometry_msgs/msg/TwistStamped` | `ins_simulator` | controller | 与 `/chcnav/odometry` 的 twist 同步；20 Hz；`base_link` frame；depth 20 |
| `/chcnav/odometry` | `nav_msgs/msg/Odometry` | `ins_simulator` | `ekf_node`、localization_manager、mission_manager、可选 KISS 净化器 | 默认启动，20 Hz；depth 20；`frame_id=odom`、`child_frame_id=base_link` |
| `/chcnav/gnss_status` | `std_msgs/msg/UInt8` | `ins_simulator` | mission_manager | 20 Hz；`data=4` 表示 RTK 固定；depth 10 |
| `/localization/pose` | `geometry_msgs/msg/PoseStamped` | localization_manager | 规划、控制、wuta_logger | 合格的定位位姿；depth 10 |
| `/mapping/cone_map` | `wuta_msgs/msg/ConeMap` | track_truth_map_publisher | boundary_detector、mission_manager | 5 Hz；Reliable + Transient Local、depth 1 |
| `/mapping/cone_map_viz` | `visualization_msgs/msg/MarkerArray` | track_truth_map_publisher | RViz | 5 Hz；Reliable + Transient Local、depth 1 |
| `/planning/centerline` | `autoware_msgs/msg/Lane` | boundary_detector | path_generator、wuta_logger | EXPLORE 为局部中心线；闭环验收后为冻结的有序全局中心线；depth 10 |
| `/planning/centerline_viz` | `visualization_msgs/msg/MarkerArray` | boundary_detector | RViz | 有订阅者时；depth 10 |
| `/planning/global_centerline_ready` | `std_msgs/msg/Bool` | boundary_detector | mission_manager、path_generator、wuta_logger | 全局中心线验收结果；Reliable + Transient Local |
| `/planning/path_confidence` | `std_msgs/msg/Float32` | boundary_detector | path_generator | 局部/全局路径置信度 `[0,1]`；Reliable + Transient Local |
| `/planning/final_waypoints` | `autoware_msgs/msg/Lane` | path_generator | controller、wuta_logger | 中心线或任务状态触发；depth 10 |
| `/planning/driven_trajectory_viz` | `visualization_msgs/msg/MarkerArray` | path_generator | RViz | `/localization/pose` 经仅可视化的一阶平滑和空间降采样后累积；每 3 个位置点更新；depth 10 |
| `/control/command` | `autoware_msgs/msg/Command` | controller | can_interface、simulation_bridge | 控制定时器，默认 50 Hz；depth 10；`header.stamp` 在控制器发布前写入，是仿真端到端延迟的终点 |
| `/sim/can_control_command` | `autoware_msgs/msg/Command` | can_simulator（解码 `0x210`） | vehicle_model | 带 ROS 戳，车辆取最新值；`throttle_brake` 为 [-1,1] 开度，`angle` 单位度，`speed=0`；VCU 急停立即制动，之后 10 Hz 维持 |
| `/sim/can_res_command` | `std_msgs/msg/UInt8` | GUI/外部 | can_simulator | 16 急停、17 遥控上线、18 传感器失效（模拟 `0x301` 丢失）、19 GO；事件式；depth 10 |
| `/system/mission_complete` | `std_msgs/msg/Bool` | controller | mission_manager | Trackdrive 停稳后发布 `true`，任务机复核正式圈数；Skidpad 在计时线后 25 m 停车点（x=40 m）或 Acceleration 在终点线后 85 m 停止区末端（x=160 m）停车后一次发布 `true`；mission_manager 据此进入 FINISH；depth 10 |
| `/control/target_viz` | `visualization_msgs/msg/MarkerArray` | controller | RViz | 有订阅者时按 `visualization.publish_rate_hz` 节流；`path` 箭头（按 MPC 处理后速度着色）+ `prediction` 预测 + `matched` 匹配点；`visualization.arrow.enabled`、`visualization.prediction.enabled` 可分别关闭前两组；depth 10 |
| `/system/mission_state` | `wuta_msgs/msg/MissionState` | mission_manager | 规划、控制、定位、can_interface、simulation_bridge | **唯一发布者**；10 Hz；depth 10 |
| `/system/devices_inspection` | `wuta_msgs/msg/DevicesInspection` | mission_manager | can_interface | 正常 1 Hz，急停时一次失败；depth 10 |
| `/system/lap_count` | `std_msgs/msg/UInt32` | localization_manager | mission_manager、path_generator、controller、track_truth_map_publisher、simulation_bridge | 有效定位穿越正式起终线；Reliable + Transient Local |
| `/system/start_command` | `std_msgs/msg/Bool` | can_interface（`0x1E4` GO） | mission_manager | 仍须满足赛项门控；depth 10 |
| `/system/lap_time` | `std_msgs/msg/Float64` | simulation_bridge | RViz/记录工具 | 仿真真值跨线用时；仅用于成绩和正式圈次对照，不控制 Trackdrive 状态机 |
| `/system/simulator_latency` | `std_msgs/msg/Float64` | simulation_bridge | 记录工具 | 仅有效样本；单位 s；`/control/command.header.stamp - 最新 /hesai/pandar.header.stamp` |
| `/system/localization_ready` | `std_msgs/msg/Bool` | localization_manager | mission_manager | 无效立即撤销；depth 10 |
| `/system/localization_confidence` | `std_msgs/msg/Float32` | localization_manager | mission_manager、path_generator | 协方差派生置信度 `[0,1]`；depth 10 |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | robot_localization `ekf_node` | localization_manager | 默认融合输出；50 Hz；`odom` frame |
| `/kiss/odometry` | `nav_msgs/msg/Odometry` | `kiss_icp_node` | `kiss_odom_sanitizer_node`（可选）、map_saver | 默认约 10 Hz；`odom` frame；KISS 不发布 TF；默认只作诊断/地图保存，不直接进入 EKF |
| `/kiss/odometry_sanitized` | `nav_msgs/msg/Odometry` | `kiss_odom_sanitizer_node` | `ekf_node` | 仅 `fuse_kiss_odometry=true`；只携带通过检查的车体系 `vx/vy/yaw_rate`，不携带可融合的 KISS pose |
| `/ndt/pose` | `geometry_msgs/msg/PoseStamped` | ndt_localization | localization_manager | NDT 激活时；depth 10 |
| `/ndt/path` | `nav_msgs/msg/Path` | ndt_localization | 工具/RViz | NDT 激活时；depth 10 |
| `/ndt/aligned_cloud` | `sensor_msgs/msg/PointCloud2` | ndt_localization | 工具/RViz | 有订阅者时；depth 10 |
| `/ndt/map_ready` | `std_msgs/msg/Bool` | map_saver | mission_manager、外部编排 | 保存成功时发布 `true`；仅当 `prefer_ndt_in_race=true` 时作为 RACE 门槛；depth 10 |
| `/initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | 外部（RViz/定位工具） | ndt_localization | depth 10 |
| `/system/emergency` | `std_msgs/msg/Bool` | can_interface、mission_manager、controller | mission_manager、controller、can_interface | 首次本地故障上报，不转发回环；Reliable + Transient Local、depth 1 |
| `/system/mission_mode_cmd` | `std_msgs/msg/String` | can_interface（`0x501`） | mission_manager | `trackdrive`/`skidpad`/`acceleration`/`ebs_test`/`inspection`；depth 10 |

KISS-ICP 在 `publish_debug_clouds=true` 时还会发布相对名称 `kiss/frame`、
`kiss/keypoints`、`kiss/local_map`（均 `PointCloud2`）；默认配置关闭这些调试点云。

### 4.1 时间与运行保护

带 Header 的动态数据以 ROS 时间核对源戳，拒绝非法、零、过期或超前超过 50 ms 的时间戳；容差内超前按年龄 0。按来源记录最后有效戳，重复、倒序和无效样本不续期、不计圈。急停和显式撤权优先，不受时间过滤阻挡。

启动宽限、断流、持续异常和 CAN 超时由单调钟（`steady_clock` / `time.monotonic()`）独立定期检查，不依赖输入回调或 ROS 时间推进，不新增 `/clock`。源年龄和本地接收间隔任一越界即失效，不跨钟域相减。无 Header 的 Bool/UInt8 分别记录最后接收和最后有效值。时钟跳变后重建定位、进度和授权基线，不解除锁存。

普通驾驶为 `EXPLORE/MAPPING_DONE/RACE`，切换不重置计时。已知异常立即禁正驱动，短时恢复须收到新有效控制，不重放缓存。持续失效按下表锁存；从最后有效输入计时，过期后不重复加宽限。

| 输入与责任方 | 默认期限与处理 |
| --- | --- |
| 真值 → INS、LiDAR、bridge | 0.5 s。INS 默认 `use_ground_truth_stamp=true`，速度和里程计同戳，不用旧真值重采样或在真值缺失、过期时独立报告 GNSS=4。LiDAR 顶层 `use_start_pose_until_odom=false`，等首帧、不复发旧扫描；bridge 排除陈旧和倒序样本 |
| 定位管理 | 位姿 0.5 s；校验 EKF/NDT 的 frame、姿态、有限性和时戳，EKF 模式还检查实际 INS 里程计。无效立即撤销 ready，旧预测不能恢复；按有效采样时间计圈，不跨失效间隔补算。可选 KISS 净化保留 0.25 s INS 对齐窗和增量限制，旧帧不覆盖基线 |
| 任务机 | 启动宽限 4 s；自检周期 1 s，运行期由输入回调及 100 ms 状态周期检查。发车、进入 RACE 要求新鲜 ready；ready 连续 false 或中断 0.5 s 锁存。GNSS 非 4 立即禁正驱动，持续非 4 或启用传感器断流按 `sensor_timeout_sec=2.0 s`，坏值不重启计时 |
| Controller、CAN 接口 | 两端独立检查任务状态、定位/速度/路径或控制指令的新鲜度，断流 0.5 s 按失联处理；`/system/emergency` 锁存后停止普通控制发送，由 VCU 负责紧急制动 |
| 规划、Controller | `mpc.reference.path_timeout=0.5 s`，进入驾驶首条必需路径等待不超过此值，期间无驱动。空、无效或重放路径不续期；在线局部路径沿用源戳，不能给旧路径改戳。静态地图、冻结全局线、固定路径和圈次事件不按流超时，锚定、匹配和更新进度须有效位姿，生成新参考还须有效任务和进度。加速方向拟合仍用 1 s 观测窗 |
| MPC 求解 | 单次失败纵向中位，短时保持限幅后的最近有效转角，无历史则中位；连续无有效解 0.5 s 上报故障，成功才重置 |

### 4.2 CAN 门控与急停

- 标准心跳 `0x301`（DLC=1，仅 0/1）周期 50 ms。首次 1 前的 0 表示未上线，不 GO、不驱动；自动、手动 GO 均要求新鲜正常心跳和自检通过，5 s 等待仅在 SIM。GO 前不缓存正开度。标准 `0x210`（DLC=8）保留 Signal3 在线位和 Signal4 完成位，在线位不能替代心跳。上线后收到 0 立即锁存，心跳中断和 GO 后控制中断各独立限时 0.5 s；首帧从首个 GO 计，之后从最后有效在线控制计。非法帧、离线控制不续期，迟到帧不解除故障。
- **FSD 判故障并退出控制，不请求紧急满刹。** 各源仅首次本地故障上报 `/system/emergency`，不转发收到的事件。任务机锁存 EMERGENCY、撤销 GO 与许可、仅发布一次自检失败，不再报成功。Controller 收到急停、EMERGENCY 或自行确认故障后清 PID/MPC 请求，绕过 PID，只发一次带当前戳的全零 `/control/command`（速度、转角、开度），随后停止发布。
- CAN 接口对 RES `0x1E4=0x10`、自检失败、急停、EMERGENCY 或本地确认故障独立锁存，禁普通发送、清缓存、立即发 `0x301=0`。仅在自检已通过且发送门已开时发一次中位离线 `0x210`（`7F FF 7F FF 00 00 00 00`），无论成功与否随后停发 `0x210`，每 50 ms 保持 `0x301=0`。两端按各自首次获知故障计一次，不假定 DDS 跨话题有序。
- **模拟 VCU 执行急停。** 心跳或控制故障、始终有效的 RES 16 或 GUI 断流注入 18（不是新 CAN 码）触发后，立即发 `throttle_brake=-1.0`、`angle=0`，再单次回送 `0x1E4=0x10`；每 0.1 s 持续制动，不依赖控制帧。中位、恢复心跳、自检、GO 或重复事件均不解除锁存。
- 车辆只检查执行器消息的有限性、顺序和新鲜度，首条有效指令前静止，此后断流 `actuation_timeout_sec=0.5` 秒独立锁存满制动直到重启。单帧正常制动 -1 不触发锁存。
- Trackdrive 停车仍属 `RACE`，不新增状态或话题。正式圈数达到 `MissionState.trackdrive_finish_laps` 后，`path_generator` 固定过线位置在冻结中心线上的投影，沿弧长从 `trackdrive.anchor.brake=0.0 m` 到 `trackdrive.anchor.stop=25.0 m` 线性插值速度平方，保留曲率限速，末点为零速。
- Controller 仅在圈数达标且收到有效终端停车路径后按停车目标跟踪。行驶中沿用原 PID，可按需补油；末点位置容差 1.0 m，停稳速度阈值 0.1 m/s。有效停车段内提前停稳不再起步，连续停稳 0.5 s 也可上报 `/system/mission_complete`。任务机收到完成信号并复核圈数后才进入 `FINISH`，CAN 置完成位，记录器关闭轨迹文件。
- FINISH 保留普通 PID 制动和完成信号，不因定位停发升级急停。车检不强加路径/定位门槛；台架保留专用联锁及中位保护，`receive_only` 零发送，手动记录不发车。以上仅描述仿真协作，不代表实车 VCU 制动已验证。

## 5. Message Structure

```text
wuta_msgs/msg/Cone
  geometry_msgs/Point position
  uint8 color  # RED=0, YELLOW=1, BLUE=2, ORANGE=3, UNKNOWN=4；缺省为 4
  float32 confidence

wuta_msgs/msg/ConeArray
  std_msgs/Header header  # sensor 或 map frame
  Cone[] cones

wuta_msgs/msg/ConeMap
  std_msgs/Header header  # map
  Cone[] red_cones       # 起终点区域小锥（不是边界）
  Cone[] blue_cones      # 左边界
  Cone[] yellow_cones    # 右边界
  Cone[] orange_cones    # 起终线大锥（不是边界）
  Cone[] unknown_cones
  bool is_closed
  bool quality_ok        # 建图质量结论，供任务机 RACE 门控

wuta_msgs/msg/CameraConeDetection
  uint32 detection_id
  float64[4] bbox_xyxy  # 校正左目原图像素 [xmin, ymin, xmax, ymax]
  float32[5] color_probabilities  # [RED, YELLOW, BLUE, ORANGE, UNKNOWN]
  float32 confidence
  bool position_valid
  geometry_msgs/Point position  # 左目光学帧，米
  float64[9] position_covariance  # 行优先 3x3

wuta_msgs/msg/CameraConeDetectionArray
  std_msgs/Header header  # 曝光时间、校正左目光学帧
  CameraConeDetection[] detections

wuta_msgs/msg/MissionState
  Header header; uint8 state; uint8 mission_mode; uint8 localization_mode
  string description
  bool brake_bench_mode
  uint32 trackdrive_finish_laps

autoware_msgs/msg/Lane
  Header header
  Waypoint[] waypoints  # PoseStamped pose + TwistStamped twist

autoware_msgs/msg/Command
  std_msgs/Header header  # controller writes publish timestamp; frame_id=base_link
  float64 speed
  float64 angle
  float64 throttle_brake
```

## 6. Service and Action Interface

本项目自身节点未定义 `.srv` 或 `.action`。默认 bringup 中的 KISS-ICP 节点创建 reset service。

作为源码依赖引入的 KISS-ICP ROS 节点创建相对名 `reset` service：

| Service | Type | Request | Response | 作用 |
| --- | --- | --- | --- | --- |
| `/kiss/reset`（kiss_icp_node） | `std_srvs/srv/Empty` | 空 | 空 | 重置 KISS-ICP 状态 |

仓库中的 robot_localization 包定义以下服务类型。它们由该第三方包的过滤/地理坐标节点
按自身配置提供，不由 WUTA 的 `simulator.launch.py` 启动，因此不能视为默认系统服务。

| Type | Request | Response |
| --- | --- | --- |
| `robot_localization/srv/FromLL` | `geographic_msgs/GeoPoint ll_point` | `geometry_msgs/Point map_point` |
| `robot_localization/srv/ToLL` | `geometry_msgs/Point map_point` | `geographic_msgs/GeoPoint ll_point` |
| `robot_localization/srv/SetDatum` | `geographic_msgs/GeoPose geo_pose` | 空 |
| `robot_localization/srv/SetPose` | `geometry_msgs/PoseWithCovarianceStamped pose` | 空 |
| `robot_localization/srv/GetState` | `builtin_interfaces/Time time_stamp`、`string frame_id` | `float64[15] state`、`float64[225] covariance` |
| `robot_localization/srv/ToggleFilterProcessing` | `bool on` | `bool status` |

仓库中未定义 action 文件。

## 7. TF Frame

默认仿真 TF 树：

```text
map
 └─ odom            static: simulator.launch.py，仿真中与 map 同原点
     └─ base_link   dynamic: ekf_node
         └─ lidar   static: simulator.launch.py，平移 (0, 0, 1) m
```

KISS-ICP 的 `lidar_odom_frame=odom`、`base_frame=base_link`，且
`publish_odom_tf=false`，避免与 EKF 竞争 TF。EKF 配置为 `world_frame=odom`，发布唯一的
动态 `odom -> base_link`。bridge 不发布 TF，顶层不挂载模拟相机外参。

`/hesai/pandar` 保留真值采样时间。仅用于 RViz 的
`/sim/lidar/visible_cones` 使用零时间戳请求最新 `map -> odom -> base_link -> lidar` TF。
`/sim/lidar/track_cones` 与 `/mapping/cone_map_viz` 直接在 `map`。

## 8. Parameters

仿真模块参数分两层：各包 `config/*.yaml` 是独立启动默认值；
`config/simulator_defaults.yaml` 的 `modules` 段在系统启动时按模块覆盖，合并结果生成到
`<运行目录>/configs/sim/params_*.yaml` 后由 `simulator.launch.py` 通过
`vehicle_config`/`can_config`/`ins_config`/`lidar_config`/`bringup_config` 注入。
模块运行时项（`channel`、`mission_mode`、`auto_start`、`track_file`）也在
对应模块段维护；脚本据此派生 `can_device`、`mission_mode`、`track_file` 等内部 launch
参数。`launch_arguments` 只保留启动编排项（FSD 模式、定位链路、RViz、启动间隔）。
FSD 参数不在该合并范围内，直接读取各包 `config/*.yaml`；任务机可执行文件为 `mission_manager_node`，ROS 节点名为 `/mission_manager`，与 YAML 根键 `mission_manager` 对应。Trackdrive 完成圈数、自检周期仅取自 [mission_manager.yaml](../../WUTA-FSD/ros2_ws/src/system/mission_manager/config/mission_manager.yaml)。SIM 覆盖雷达话题 `/hesai/pandar` 和 `check_camera=false`，保留雷达自检。

| Node | 参数（类型） | 来源 / 说明 |
| --- | --- | --- |
| vehicle_model | `wheel_base`、`max_steer_angle`、`dt`、动力学参数（double）；`start_x/y/yaw`（double） | `config/vehicle_model.yaml`；只订阅 `/sim/can_control_command`；`start_x/y/yaw` 仍由所选赛道 YAML 的 `track.start_pose` 注入 |
| ins_simulator | `frame_id=odom`、`child_frame_id=base_link`、`publish_rate`、`gnss_status_rate/value`、位置/速度/角度噪声 | `config/ins_simulator.yaml`；发布 `/chcnav/odometry`、`/chcnav/velocity`、`/chcnav/gnss_status`；协方差有下限 |
| can_simulator | `channel`、`mission_mode`、`auto_start`、帧 ID、`go_gate.*`、`control_timeout_sec`、`heartbeat_timeout_sec`、`steer.max_steer_angle` | `config/can_simulator.yaml`；运行时项在 `modules.can_simulator` 维护，`channel` 同时派生给 FSD `can_interface` 的 `can.device`；`0x301` 超时发 `0x1E4=0x10` 急停；帧日志写入 `$WUTA_RUN_DIR/can/` |
| can_interface | `can.device`、`frames.*`、`go_gate.enabled`、`mode_cache.enabled` | `can.device` 由 `modules.can_simulator.channel` 派生；仿真同时传 `go_gate.enabled:=false`、`mode_cache.enabled:=false` |
| lidar_simulator | `track_file`、topic/frame 名（string）、`publish_rate_hz`/FOV/范围/噪声（double）、点数（int）、开关（bool） | `config/lidar_simulator.yaml`；`track_file` 在 `modules.lidar_simulator` 维护，并派生给车辆起点与辅助节点 |
| simulation_bridge | `ground_truth_topic`、`timing_min_lap_duration` | `config/simulator_nodes.yaml`；仅观测真值圈时与延迟，不注入状态 |
| track_truth_map_publisher | `map_topic`、`visualization_topic`、`map_frame`（string）；`mapping_laps`（int）、`publish_rate_hz`（double）；`track_file` 由顶层 launch 注入 | `config/simulator_nodes.yaml`；默认 `use_track_truth_map:=true` 时把 YAML 锥桶坐标/颜色原样转换为 ConeMap（blue=左、yellow=右、red=起终区、orange=起终线）；达到正式建图圈数后闭环并写 `quality_ok=true`，不发布 YAML 中心线 |
| boundary_detector_node | 局部 `pairing_distance`/配对/Delaunay 参数；全局宽度、去重、几何邻域/切向一致性、最大段长/闭合距离、最小点数/覆盖率 | 只根据 ConeMap 与定位生成中心线；蓝左/黄右配对，红锥（起终区）和橙锥（起终线）不参与；失败时从蓝/黄/未知锥估计局部切向并筛选横跨赛道锥桶对，再以同一质量门槛验收并冻结；不读取 YAML 中心线 |
| path_generator_node | `trackdrive_explore_*`、`trackdrive_race_lap2/lap3_*`、`trackdrive_launch_*`、局部地平线（120 m / 迟滞重切 15 m）、重采样 0.5 m、平滑、可见距离与置信度参数；其他赛项参数 | `config/path_generator.yaml`；探索圈上限 6.0 m/s，比赛圈第 2/3 圈上限均为 13.0 m/s，曲率限速下限 3.0 m/s；起步前 5 m 限速 3.0 m/s；冻结环线切片后取曲率、可见距离、路径/定位置信度的最低速度上限；`angular.z` 透传有符号曲率 κ |
| wuta_logger | `record.*`、`topics.*` | `config/wuta_logger.yaml`；`planned.csv` 只记录 `/planning/final_waypoints` 的目标路径与目标速度（`index,lap,x_m,y_m,yaw_rad,target_speed_mps,t_sec,frame_id`）；`driven.csv` 记录位姿、`vx/vy/yaw_rate`、指令、`lap`、源时间戳；`centerline.csv` 独立记录 `/planning/centerline` 的原始中心线（`msg_stamp_sec,t_sec,frame_id,index,lap,closed,x_m,y_m,yaw_rad,ds_m,s_m,kappa_1pm`），`closed` 由 `/planning/global_centerline_ready` 标记冻结全局线（1）与 EXPLORE 局部线（0），`kappa_1pm` 为位置三点差分曲率，几何未变化的帧去重；当前闭环不落盘建图结果 |
| controller_node | 车辆几何、顶层 `mpc.*` 基线及各赛项 `mpc.*` 差异覆盖、`visualization.*`（含 `arrow.enabled`、`prediction.enabled`）、`control.rate_hz`、`max_steering_rate_deg_s`、Trackdrive/Skidpad/Acceleration 完成位置与速度阈值 | `config/controller.yaml`；五维 LTV-MPC 单一控制器；`visualization.enabled=false` 时关闭 `/control/target_viz`；未知 MPC 键或残留 `pure_pursuit` 键启动即抛异常 |
| mission_manager | `trackdrive_finish_laps`（int，默认 3）；传感器自检 `check_lidar`/`check_imu`/`check_camera`、`sensor_timeout_sec`、`selfcheck_*`、各传感器话题 | `config/mission_manager.yaml`；检查传感器、发布急停通知，消费 `ConeMap.quality_ok`、定位就绪/置信度与 `/system/lap_count`，校验完成信号与正式圈数；自检失败切 EMERGENCY |
| localization_manager | `min_localization_confidence`、`localization_timeout_sec`、`prefer_ndt_in_race`、`lap_min_duration_sec`、`lap_min_distance`、`lap_arm_distance`、`lap_line_half_width`、`lap_heading_tolerance_deg` | `config/localization_manager.yaml`；EKF/NDT 选源、发布 ready/置信度，并统计正式圈次发布 `/system/lap_count`；FINISH/EMERGENCY 时停止转发 |
| ekf_node | `odom0/odom1` 配置、INS pose 门限、过程噪声 | `localization_manager/config/ekf.yaml`；INS 提供绝对 pose、纵向速度和 yaw rate；可选 KISS sanitizer 只提供速度约束，KISS pose 永不融合 |
| kiss_odom_sanitizer_node | 输入/输出/INS topic、INS 超时、硬速度/yaw rate 上限、INS 速度/yaw rate 差值门限 | 仅 `fuse_kiss_odometry=true`；从 KISS 增量推导 twist，拒绝非有限、异常时间间隔、过大增量及与 INS 不一致的样本 |
| ndt_localization / map_saver | 地图路径、NDT/体素参数、累积距离 | `config/ndt_localization.yaml` |
| kiss_icp_node | frame/TF、协方差、范围、体素、阈值、迭代参数 | `kiss_icp_wrapper/config/kiss_icp_hesai128.yaml` |

完整参数名、默认值与类型以对应 YAML 和节点 `declare_parameter` 为准。

## 9. 双目后融合接口（独立模式）

| Topic | Type | Publisher → Subscriber |
| --- | --- | --- |
| `/camera/yolo/cones` | `wuta_msgs/msg/CameraConeDetectionArray` | 默认 YOLO 为 yolov8_node（Python/TensorRT），选择 LW-DETR 时为 lwdetr_tensorrt_node（C++）→ stereo_detection_adapter_cpp（C++）或备用 stereo_detection_adapter（Python）；同号五项颜色概率，Reliable/Volatile depth 10 |
| `/camera/yolo/image_annotated` | `sensor_msgs/msg/Image` | 相机检测节点 → rqt_image_view；原分辨率 bgr8，叠加框、颜色类别与置信度，保留对应曝光 stamp/frame；Best Effort/Volatile depth 5 |
| `/perception/camera/yolo/status` | `std_msgs/msg/String` | 相机检测节点 → 调试工具；JSON 检测数、推理耗时、曝光 stamp_ns、device、backend 与 providers；Reliable/Volatile depth 10 |
| `/camera/left/depth_registered` | `sensor_msgs/msg/Image` | 通用外部双目驱动 → 双目深度适配节点 |
| `/camera/left/camera_info` | `sensor_msgs/msg/CameraInfo` | 通用外部标定发布器 → 双目深度适配节点 |
| `/perception/camera/cones` | `wuta_msgs/msg/CameraConeDetectionArray` | stereo_detection_adapter_cpp、备用 Python 适配节点或 simulated_stereo_detections → 后融合节点 |
| `/perception/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | stereo_detection_adapter_cpp、备用 Python 适配节点或 simulated_stereo_detections → 后融合节点 |
| `/perception/fused/cones` | `wuta_msgs/msg/ConeArray` | detection_fusion_node_cpp 或备用 detection_fusion_node（Python）→ cone_map_builder（订阅 remap） |
| `/perception/fusion/status` | `std_msgs/msg/String` | 后融合节点 → 调试工具；每输出帧的 JSON 计数/回退原因 |
| `/perception/debug/red_cones` | `wuta_msgs/msg/ConeArray` | `debug_red:=true` 时融合节点发布 RED=0；保留雷达帧与采样时间，Reliable/Volatile depth 10，不进入地图 |
| `/perception/debug/red_status` | `std_msgs/msg/String` | `debug_red:=true` 时发布单帧 JSON，含候选数、输出数、来源、时间与延迟 |
| `/perception/debug/red_markers` | `visualization_msgs/msg/MarkerArray` | `debug_red:=true` 时每帧 DELETEALL 后重绘当前红锥，0.25 s 自动过期 |
| `/perception/debug/orange_cones` | `wuta_msgs/msg/ConeArray` | `debug_orange:=true` 时融合节点发布 ORANGE=3；保留雷达帧与采样时间，不进入地图 |
| `/perception/debug/orange_status` | `std_msgs/msg/String` | `debug_orange:=true` 时的 JSON 状态 |
| `/perception/debug/orange_markers` | `visualization_msgs/msg/MarkerArray` | `debug_orange:=true` 时每帧重绘当前橙锥 |

原 `/perception/lidar/cones_raw` 在后融合模式由 lidar_detection 发布，融合节点订阅；
输出频率随 LiDAR（默认 10 Hz），保留原采样 stamp/frame。相机模拟默认 20 Hz。
输入 Best Effort/Volatile，输出 Reliable/Volatile depth 10。相机发布器两种来源互斥。
融合参数默认值位于 `detection_fusion/config/fusion.yaml`，均为启动参数。
`debug_red:=true` 或 `debug_orange:=true` 时不启动 cone_map_builder；两者互斥并要求
`fusion_backend:=cpp`。红/橙调试话题可用 `debug_red_*`、`debug_orange_*` 节点参数覆盖，
这组话题参数不是 launch 透传参数。builder 的 `allow_semantic_color_correction`
（bool，默认 false）与 `semantic_color_confirmation_hits`（int，默认 1）在独立融合入口
覆盖为 true/3，并关闭 `assign_colors`。以上仅为独立接口，当前顶层仿真不提供融合入口或相机外参。
融合不发布车辆定位 TF。没有新增 Service/Action。

## 10. 锥桶颜色在各层的约定

模型原始编号与 FSD 一致：RED=0、YELLOW=1、BLUE=2、ORANGE=3、UNKNOWN=4。
当前默认仿真链路是真值注入：`use_track_truth_map:=true`，赛道 YAML 的
blue/yellow/red/orange 原样发布为 `/mapping/cone_map`，由
`track_truth_map_publisher` 在闭环时写 `quality_ok=true`。
边界检测使用蓝左/黄右，红锥（起终区）和橙锥（起终线）不参与配对；
任务机消费 `ConeMap.quality_ok`。路径生成器和控制器消费中心线/路径，
不重新解释模型类别编号。

相机/融合/建图链路仍然保留，但只有在恢复真实感知并完成四类模型后才会启用：
相机发布五项概率，双目适配保持颜色证据，后融合将接受的下标直接写入 `Cone.color`，
建图累计颜色票后分别发布五个分组。相机融合模式关闭位置猜色；仅在无颜色检测且开启
`assign_colors` 时，建图可按车体对齐的传感器侧向坐标猜色（2027 语义应为蓝左/黄右）。
FSAC 2027 颜色方案迁移见
[迁移方案](../proposals/FSAC2027_CONE_COLORS_MIGRATION.md)。

## 11. Hardware / Simulation Architecture

当前默认路径是软件仿真，而非真实硬件驱动：

- 车辆：`vehicle_model` 使用运动学/动力学自行车模型，轴距默认 1.614 m。外层 `dt` 默认 20 ms（50 Hz），启动时要求有限正值，运行中不可改。每周期只发一次真值；内部按 `N=ceil(dt/0.0005)` 等分，默认 40 步、每步最多 0.5 ms。每步更新转向惯性、模型切换、轮胎力和姿态，速度限制为非负再积分位移，不调整轮胎刚度或 MPC 权重；
- LiDAR：`lidar_simulator` 读取 `tracks/*.yaml`，以 `lidar` frame 发布合成点云；
- 速度反馈：`ins_simulator` 发布 `/chcnav/velocity`；`can_simulator` 解码 0x210；
- TF：bringup 发布静态 `map -> odom`（仿真中两者同原点）与 `base_link -> lidar`（z=1 m）；
  EKF 发布动态 `odom -> base_link`，因此完整链为 `map -> odom -> base_link -> lidar`；
- `ins_simulator`、KISS-ICP 与 EKF 均默认启动，但默认定位解由 INS 输入约束；KISS 输出用于诊断，
  仅在显式启用 sanitizer 后以速度约束参与 EKF。

## 12. Software Stack

| 层 | 当前实现 |
| --- | --- |
| ROS | ROS 2 Humble（工作环境与脚本均使用 `/opt/ros/humble`） |
| 客户端库 | C++ `rclcpp`；Python `rclpy` |
| 构建 | `ament_cmake`、`ament_python`、`colcon` |
| DDS | 使用 ROS 2 默认 RMW/DDS；仓库未固定某一 DDS 实现 |
| 点云/定位 | PCL、KISS-ICP 源码、robot_localization、PCL NDT |
| 可视化 | RViz2、`visualization_msgs/MarkerArray` |
| 仿真资产 | 赛道 YAML；仓库未发现 URDF、xacro、SDF 或 Gazebo world 文件 |
