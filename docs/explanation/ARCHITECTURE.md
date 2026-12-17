# WUTA ROS 2 系统架构与接口

> 依据：`WUTA-SIM/simulator_bringup/launch/simulator.launch.py`、各包
> `package.xml`、`CMakeLists.txt`、`setup.py`、`config/*.yaml` 与节点源码。
> 本文同时描述系统架构和 ROS 接口；接口名、类型与默认值均以当前源码为准。

## 1. System Overview

WUTA 是面向 Formula Student Driverless 赛道的 ROS 2 系统。当前代码提供一个以
自行车模型、赛道 YAML 与合成 LiDAR 为输入的闭环仿真：点云经锥筒检测、锥筒地图、
边界/中心线、路径生成与 MPC 控制后，重新驱动车辆模型。

INS 模拟器已作为默认 submodule 组件接入：它将真值加噪后发布 `/chcnav/odometry`。
默认 bringup 同时启动 KISS-ICP、robot_localization EKF 与 localization_manager：KISS
处理 `/hesai/pandar` 并保留 `/kiss/odometry` 供诊断和地图保存；EKF 默认只融合
`/chcnav/odometry` 的绝对位姿、纵向速度和 yaw rate，再由 localization_manager 统一发布
`/localization/pose`。显式启用 `fuse_kiss_odometry` 时，KISS 增量会先经过一致性检查，且只以
速度/yaw rate 进入 EKF。NDT 组件仍不在默认 bringup。

能力边界：

- 赛道 YAML 读取、可见性/遮挡/噪声建模与 `PointCloud2` 合成；
- 传统 PCL 锥筒检测（DL 后端为接口占位）；
- 锥筒在线去重、闭环冻结前最终收敛合并、颜色启发式、闭环检测与 YAML 保存；
- Trackdrive 第一圈局部中心线、闭环地图生成的冻结全局中心线、分圈曲率限速，以及 Skidpad/Acceleration 的解析路径；
- 五维 LTV-MPC 命令与仿真车辆闭环；
- RViz 真值、感知、地图、中心线和 MPC 路径/目标可视化。

## 2. ROS 2 System Architecture

```mermaid
graph TD
  VM[vehicle_model] -->|/sim/ground_truth| LS[lidar_simulator]
  VM -->|/sim/ground_truth| SB[simulation_bridge]
  VM -->|/sim/ground_truth| INS[ins_simulator]
  LS -->|/hesai/pandar| LD[lidar_detection_node]
  LS -->|/hesai/pandar| KISS[kiss_icp_node]
  LS -->|scan stamp| SB
  VM -->|timestamped pose| SCC[simulated_cone_colorizer]
  KISS -->|/kiss/odometry| KS[kiss_odom_sanitizer_node optional]
  KS -->|/kiss/odometry_sanitized velocity| EKF[ekf_node]
  INS -->|/chcnav/odometry| EKF
  EKF -->|/odometry/filtered| LM[localization_manager]
  LM -->|/localization/pose| CMB[cone_map_builder]
  LM -->|/localization/pose| BD[boundary_detector_node]
  LM -->|/localization/pose| PG[path_generator_node]
  LM -->|/localization/pose| CTRL[controller_node]
  LS -->|/sim/lidar/track_cones| RVIZ[RViz2]
  TTM[track_truth_map_publisher] -->|/mapping/cone_map truth shortcut| BD
  LS -->|/sim/lidar/visible_cones| RVIZ
  LD -->|/perception/lidar/cones_raw, optional| SCC
  SCC -->|/perception/lidar/cones with truth color| CMB
  LD -->|/perception/lidar/cones, normal mode| CMB
  CMB -->|/mapping/cone_map| BD
  CMB -->|quality_ok in ConeMap| MM[mission_manager_node]
  SB -->|/system/lidar_ready| MM
  SB -->|/system/start_command, /system/mission_mode_cmd, /system/emergency| MM
  CI[can_interface] -->|/system/start_command, /system/mission_mode_cmd (CAN)| MM
  LM -->|/system/localization_ready| MM
  LM -->|/system/localization_confidence, /localization/pose| MM
  LM -->|/system/lap_count| MM
  LM -->|/system/lap_count| CMB
  LM -->|/system/lap_count| PG
  LM -->|/system/lap_count| TTM
  MM -->|/system/mission_state| BD
  BD -->|/planning/centerline| PG[path_generator_node]
  BD -->|/planning/global_centerline_ready, /planning/path_confidence| MM
  MM -->|/system/mission_state| PG
  PG -->|/planning/final_waypoints| CTRL[controller_node]
  INS -->|/chcnav/velocity| CTRL
  MM -->|/system/mission_state| CTRL
  CTRL -->|/control/command| CI
  CI -->|0x210 over vcan0| CAN[can_simulator]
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
| `ins_simulator` | `ins_simulator` submodule | 是（`launch_ins=true` 且未启用真值定位） | 真值加噪的 CG-410 适配；`/sim/ground_truth` → `/chcnav/odometry`、`/chcnav/velocity`、`/chcnav/gnss_status` |
| `lidar_simulator` | `lidar_sim` | 是 | YAML 赛道/车辆位姿生成点云与真值 marker；`/sim/ground_truth` → `/hesai/pandar`、`/sim/lidar/*` |
| `track_truth_map_publisher` | `simulator_bringup` | 仅 `launch_fsd=true` 且 `use_track_truth_map=true` | 将 YAML 锥桶坐标和正确颜色转换为 `/mapping/cone_map`，模拟相机提供可靠颜色；达到正式建图圈数后置 `is_closed=true`，但不发布 YAML 中心线 |
| `simulated_cone_colorizer` | `simulator_bringup` | 仅 `launch_fsd=true`、`use_track_truth_map=false` 且 `use_simulated_cone_colors=true` | 按检测时间戳和真值位姿匹配 YAML 锥桶，只把正确颜色赋给 LiDAR 检测；不发布坐标、地图或中心线 |
| `simulation_bridge` | `simulator_bringup` | 是 | 就绪、真值单圈对照计时、LiDAR→命令延迟、真值调试 pose/TF 与状态可视化；CAN 模式下停发 start/mode/emergency；不拥有 Trackdrive 圈次或 MissionState |
| `lidar_detection_node` | `lidar_detection` | 是（`launch_fsd=true` 且 `use_track_truth_map=false`） | PCL/DL 检测；`/hesai/pandar` → `/perception/lidar/cones`、可视化 |
| `cone_map_builder_node` | `cone_map_builder` | 是（`launch_fsd=true` 且 `use_track_truth_map=false`） | 精确时间 TF 变换、在线轨迹去重、颜色融合与地图质量判定；检测、pose 与正式圈次 → 闭合 `/mapping/cone_map`（含 `quality_ok`） |
| `boundary_detector_node` | `boundary_detector` | 是（`launch_fsd`） | EXPLORE 局部中心线；闭环后优先从红蓝锥配对，少量侧别错误时以局部边界切向筛选横跨赛道锥桶对，排序验收并冻结全局中心线 |
| `path_generator_node` | `path_generator` | 是（`launch_fsd`） | Trackdrive 从冻结环线切取 120 m 局部地平线（剩余不足 15 m 迟滞重切），重采样 0.5 m 后平滑，按圈次、曲率、可见距离和置信度限速并透传曲率；Skidpad 固定四圈 + 出口停车路径 |
| `controller_node` | `controller` | 是（`launch_fsd`） | 五维 LTV-MPC 输出转角与纵向加速度请求，再经速度 PID 转为开度；Skidpad/Acceleration 停车后发布 `/system/mission_complete` |
| `mission_manager_node` | `mission_manager` | 是（`launch_fsd`） | 唯一 MissionState 发布者；消费 `ConeMap.quality_ok`、定位就绪与 `/system/lap_count`，保留 `trackdrive_finish_laps` 完成判定；传感器自检故障切 EMERGENCY |
| `localization_manager_node` | `localization_manager` | 是（`launch_localization=true` 且未启用真值定位） | EKF/NDT 位姿源切换；发布 `/localization/pose`、ready 与置信度；用定位穿越正式起终线统计并发布 `/system/lap_count` |
| `kiss_icp_node` | KISS-ICP ROS package | 是（`launch_localization=true` 且未启用真值定位） | 点云 → `/kiss/odometry`；TF 由 EKF 单独发布 |
| `kiss_odom_sanitizer_node` | `kiss_icp_wrapper` | 仅 `fuse_kiss_odometry=true` | 将 KISS 相邻位姿增量换算为车体系速度/yaw rate，并用有限值、硬速度上限及 INS 一致性检查过滤；不输出 KISS 全局位姿 |
| `ndt_localization_node` | `ndt_localization` | 否 | PCL NDT 匹配；点云、初始位姿、状态 → `/ndt/pose`、路径 |
| `map_saver_node` | `ndt_localization` | 否 | 探索阶段累积/下采样点云并保存 PCD；点云、KISS odom、状态 → `/ndt/map_ready` |
| `ekf_node` / `ukf_node` / `navsat_transform_node` / `robot_localization_listener_node` | `robot_localization`（源码依赖） | 仅 `ekf_node` 是（`launch_localization=true` 且未启用真值定位） | 第三方滤波、地理坐标转换和监听工具 |

`autoware_msgs`、`wuta_msgs` 和 `wuta_tools` 是接口/工具包，不提供节点。
`camera_detection` 提供 C++ `stereo_detection_adapter_cpp`（检测框+对齐深度），
并保留 Python `stereo_detection_adapter` 作为备用；
`detection_fusion` 提供 C++ `detection_fusion_node_cpp`（投影/三维一对一关联及位置/颜色融合），
并保留 Python `detection_fusion_node` 作为备用。
它们通过 `use_detection_fusion=true` 启用；`camera_detection` 提供 C++ TensorRT 的
`lwdetr_tensorrt_node` 用于 LW-DETR；默认 YOLO 由 Python `yolov8_node` 使用 TensorRT，
也支持 PT、ONNX。`simulator_bringup` 的 `simulated_stereo_detections` 模拟相机观测。
`kiss_icp_wrapper` 提供上述可选 sanitizer。

仿真中 `simulation_bridge` 负责就绪、计时与延迟；出发/模式/急停由
`can_simulator` + `can_interface` 提供 0x210/0x501/0x211/0x1E4 链路，bridge 不发布这三类输入。

## 4. Topic Interface

除特别说明外，`create_publisher(..., 10)` / `create_subscription(..., 10)` 表示 depth 10、
可靠、volatile 的默认 QoS；`SensorDataQoS` 表示 best-effort、volatile、keep-last 的传感器 QoS。

| Topic | Type | Publisher | Subscriber | 频率 / QoS |
| --- | --- | --- | --- | --- |
| `/sim/ground_truth` | `nav_msgs/msg/Odometry` | `vehicle_model` | lidar_simulator、ins_simulator、simulation_bridge | vehicle `dt`，默认 50 Hz；depth 50 |
| `/hesai/pandar` | `sensor_msgs/msg/PointCloud2` | `lidar_simulator` | lidar_detection、NDT、map_saver、KISS-ICP、simulation_bridge | 默认 10 Hz；发布 depth 10；检测/NDT/map_saver 用 SensorDataQoS；其 `header.stamp` 是仿真端到端延迟的起点 |
| `/sim/lidar/visible_cones` | `visualization_msgs/msg/MarkerArray` | `lidar_simulator` | RViz | 随扫描；depth 10；`lidar` frame；marker stamp=0（最新 TF） |
| `/sim/lidar/track_cones` | `visualization_msgs/msg/MarkerArray` | `lidar_simulator` | RViz | 启动时一次；Reliable + Transient Local；`map` frame |
| `/chcnav/velocity` | `geometry_msgs/msg/TwistStamped` | `ins_simulator` | controller | 与 `/chcnav/odometry` 的 twist 同步；20 Hz；`base_link` frame；depth 20 |
| `/chcnav/odometry` | `nav_msgs/msg/Odometry` | `ins_simulator` | `ekf_node`、mission_manager | 默认启动，20 Hz；depth 20；`frame_id=odom`、`child_frame_id=base_link` |
| `/chcnav/gnss_status` | `std_msgs/msg/UInt8` | `ins_simulator` | mission_manager | 20 Hz；`data=4` 表示 RTK 固定；depth 10 |
| `/localization/pose` | `geometry_msgs/msg/PoseStamped` | `localization_manager`（默认）或 simulation_bridge（真值回退） | 建图/规划/控制 | 随 EKF 输出；bridge 仅在 `use_ground_truth_localization=true` 时注册发布器；depth 10 |
| `/perception/lidar/cones_raw` | `wuta_msgs/msg/ConeArray` | lidar_detection（仅模拟颜色模式） | simulated_cone_colorizer | 随点云；保留原检测坐标和采样时间；depth 10 |
| `/perception/lidar/cones` | `wuta_msgs/msg/ConeArray` | 默认 lidar_detection；模拟颜色模式为 simulated_cone_colorizer | cone_map_builder | 随点云；独立后融合模式改订阅 `/perception/fused/cones`；depth 10 |
| `/perception/lidar/cones_viz` | `visualization_msgs/msg/MarkerArray` | lidar_detection | RViz | 有订阅者时；转换到 `map` 后发布；使用采样时间；depth 10 |
| `/mapping/cone_map` | `wuta_msgs/msg/ConeMap` | 默认 `cone_map_builder`；`use_track_truth_map=true` 时 `track_truth_map_publisher` | boundary_detector、mission_manager | 5 Hz；builder 为 Reliable + Volatile、depth 10，真值快捷模式为 Reliable + Transient Local、depth 1；两种模式互斥 |
| `/mapping/cone_map_viz` | `visualization_msgs/msg/MarkerArray` | 默认 cone_map_builder；`use_track_truth_map=true` 时 track_truth_map_publisher | RViz | 5 Hz；builder 为 Reliable + Volatile、depth 10，真值快捷模式为 Reliable + Transient Local、depth 1；按算法输入渲染红/黄/蓝/橙锥桶，未知为灰白 |
| `/planning/centerline` | `autoware_msgs/msg/Lane` | boundary_detector | path_generator、wuta_logger | EXPLORE 为局部中心线；闭环验收后为冻结的有序全局中心线；depth 10 |
| `/planning/centerline_viz` | `visualization_msgs/msg/MarkerArray` | boundary_detector | RViz | 有订阅者时；depth 10 |
| `/planning/global_centerline_ready` | `std_msgs/msg/Bool` | boundary_detector | mission_manager、path_generator、wuta_logger | 全局中心线验收结果；Reliable + Transient Local |
| `/planning/path_confidence` | `std_msgs/msg/Float32` | boundary_detector | path_generator | 局部/全局路径置信度 `[0,1]`；Reliable + Transient Local |
| `/planning/final_waypoints` | `autoware_msgs/msg/Lane` | path_generator | controller、wuta_logger | 中心线或任务状态触发；depth 10 |
| `/planning/driven_trajectory_viz` | `visualization_msgs/msg/MarkerArray` | path_generator | RViz | `/localization/pose` 经仅可视化的一阶平滑和空间降采样后累积；每 3 个位置点更新；depth 10 |
| `/control/command` | `autoware_msgs/msg/Command` | controller | can_interface、simulation_bridge | 控制定时器，默认 50 Hz；depth 10；`header.stamp` 在控制器发布前写入，是仿真端到端延迟的终点 |
| `/sim/can_control_command` | `autoware_msgs/msg/Command` | can_simulator（解码 `0x210`） | vehicle_model | 收到 `0x210` 即发；`throttle_brake` 为 [-1,1] 开度，`angle` 单位度，`speed=0`；急停锁存后固定 `throttle_brake=-1`、`angle=0`；0.5 s 超时归零；depth 10 |
| `/sim/can_res_command` | `std_msgs/msg/UInt8` | GUI/外部 | can_simulator | 16 急停、17 遥控上线、18 传感器失效（模拟 `0x301` 丢失）、19 GO；事件式；depth 10 |
| `/system/mission_complete` | `std_msgs/msg/Bool` | controller | mission_manager | Skidpad 在计时线后 25 m 停车点（x=40 m）或 Acceleration 在终点线后 85 m 停止区末端（x=160 m）停车后一次发布 `true`；mission_manager 据此进入 FINISH；depth 10 |
| `/control/target_viz` | `visualization_msgs/msg/MarkerArray` | controller | RViz | 有订阅者时按 `visualization.publish_rate_hz` 节流；`path` 箭头（按 MPC 处理后速度着色）+ `prediction` 预测 + `matched` 匹配点；`visualization.arrow.enabled`、`visualization.prediction.enabled` 可分别关闭前两组；depth 10 |
| `/system/mission_state` | `wuta_msgs/msg/MissionState` | mission_manager | 规划/控制/定位/NDT/map_saver、simulation_bridge | **唯一发布者**；10 Hz；depth 10 |
| `/system/lap_count` | `std_msgs/msg/UInt32` | localization_manager | mission_manager、cone_map_builder、path_generator、track_truth_map_publisher、simulation_bridge | 由定位位姿穿越正式起终线生成；Reliable + Transient Local；builder 在首个正式建图圈后冻结地图，第三圈后 FINISH |
| `/system/start_command` | `std_msgs/msg/Bool` | can_interface（`0x1E4` GO）或外部 | mission_manager | 出发输入；`true` 使 READY 进入 EXPLORE；depth 10 |
| `/clicked_point` | `geometry_msgs/msg/PointStamped` | RViz Publish Point | simulation_bridge | `manual_ready=true` 时，一次点击锁存人工就绪并使 bridge 发布 ready；depth 10 |
| `/system/lap_time` | `std_msgs/msg/Float64` | simulation_bridge | RViz/记录工具 | 仿真真值跨线用时；仅用于成绩和正式圈次对照，不控制 Trackdrive 状态机 |
| `/system/simulator_latency` | `std_msgs/msg/Float64` | simulation_bridge | 记录工具 | 每个控制命令发布；单位 s；`/control/command.header.stamp - 最新 /hesai/pandar.header.stamp` |
| `/system/lidar_ready` | `std_msgs/msg/Bool` | simulation_bridge | mission_manager | 10 Hz；depth 10 |
| `/system/localization_ready` | `std_msgs/msg/Bool` | localization_manager（默认）或 simulation_bridge（真值回退） | mission_manager | 随定位输出；depth 10 |
| `/system/localization_confidence` | `std_msgs/msg/Float32` | localization_manager（默认）或 simulation_bridge（真值回退） | mission_manager、path_generator | 协方差派生或真值调试置信度 `[0,1]`；depth 10 |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | robot_localization `ekf_node` | localization_manager | 默认融合输出；50 Hz；`odom` frame |
| `/kiss/odometry` | `nav_msgs/msg/Odometry` | `kiss_icp_node` | `kiss_odom_sanitizer_node`（可选）、map_saver | 默认约 10 Hz；`odom` frame；KISS 不发布 TF；默认只作诊断/地图保存，不直接进入 EKF |
| `/kiss/odometry_sanitized` | `nav_msgs/msg/Odometry` | `kiss_odom_sanitizer_node` | `ekf_node` | 仅 `fuse_kiss_odometry=true`；只携带通过检查的车体系 `vx/vy/yaw_rate`，不携带可融合的 KISS pose |
| `/ndt/pose` | `geometry_msgs/msg/PoseStamped` | ndt_localization | localization_manager | NDT 激活时；depth 10 |
| `/ndt/path` | `nav_msgs/msg/Path` | ndt_localization | 工具/RViz | NDT 激活时；depth 10 |
| `/ndt/aligned_cloud` | `sensor_msgs/msg/PointCloud2` | ndt_localization | 工具/RViz | 有订阅者时；depth 10 |
| `/ndt/map_ready` | `std_msgs/msg/Bool` | map_saver | mission_manager、外部编排 | 保存成功时发布 `true`；仅当 `prefer_ndt_in_race=true` 时作为 RACE 门槛；depth 10 |
| `/initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | 外部（RViz/定位工具） | ndt_localization | depth 10 |
| `/system/emergency` | `std_msgs/msg/Bool` | can_interface（RC 急停）、mission_manager（自检故障）或外部 | mission_manager | depth 10 |
| `/system/mission_mode_cmd` | `std_msgs/msg/String` | can_interface（`0x501`） | mission_manager | `trackdrive`/`skidpad`/`acceleration`/`ebs_test`/`inspection`；depth 10 |
| `/system/inspection_trigger` | `std_msgs/msg/Bool` | simulation_bridge（仿真固定 `false`）或外部；实车 CAN 接口待实现 | mission_manager | depth 10 |
| `/system/inspection_result` | `std_msgs/msg/String` | mission_manager | 外部 | 车检触发后；当前内容为未实现提示 |

KISS-ICP 在 `publish_debug_clouds=true` 时还会发布相对名称 `kiss/frame`、
`kiss/keypoints`、`kiss/local_map`（均 `PointCloud2`）；默认配置关闭这些调试点云。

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

autoware_msgs/msg/Lane
  Header header
  Waypoint[] waypoints  # PoseStamped pose + TwistStamped twist

autoware_msgs/msg/Command
  std_msgs/Header header  # controller writes publish timestamp; frame_id=base_link
  float64 speed
  float64 angle
  int32 dv_state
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
动态 `odom -> base_link`。`use_ground_truth_localization:=true` 时，simulation_bridge
改为发布真值 `odom -> base_link`（`map -> odom` 仍为静态恒等），因此不能和默认 EKF TF
同时用于 FSD。

`use_detection_fusion:=true` 时额外发布静态
`base_link -> sim_camera_left_optical_frame`（xyz `0 0 0.5`，光学系 x 右/y 下/z 前），
供相机检测与融合使用；默认不发布。

`/hesai/pandar` 与 `/perception/lidar/cones` 保留 ground-truth 采样时间，供感知和建图
使用。`/perception/lidar/cones_viz` 在采样时刻精确转换到 `map` 后发布，因此 RViz 不再
需要查询历史 `map -> lidar` TF。仅用于 RViz 的
`/sim/lidar/visible_cones` 使用零时间戳请求最新 `map -> odom -> base_link -> lidar` TF。
`/sim/lidar/track_cones` 与 `/mapping/cone_map_viz` 直接在 `map`。

## 8. Parameters

仿真模块参数分两层：各包 `config/*.yaml` 是独立启动默认值；
`config/simulator_defaults.yaml` 的 `modules` 段在系统启动时按模块覆盖，合并结果生成到
`<运行目录>/configs/sim/params_*.yaml` 后由 `simulator.launch.py` 通过
`vehicle_config`/`can_config`/`ins_config`/`lidar_config`/`bringup_config` 注入。
模块运行时项（`channel`、`mission_mode`、`auto_start`、`track_file`、`manual_ready`）也在
对应模块段维护；脚本据此派生 `can_device`、`mission_mode`、`track_file` 等内部 launch
参数。`launch_arguments` 只保留启动编排项（FSD 模式、定位链路、RViz、启动间隔）。
FSD 参数不在该合并范围内，直接读取各包 `config/*.yaml`；Trackdrive 完成圈数由
`mission_manager.yaml` 唯一决定，bridge 只统计真值圈次用于对照。

| Node | 参数（类型） | 来源 / 说明 |
| --- | --- | --- |
| vehicle_model | `wheel_base`、`max_steer_angle`、`dt`、动力学参数（double）；`start_x/y/yaw`（double） | `config/vehicle_model.yaml`；只订阅 `/sim/can_control_command`；`start_x/y/yaw` 仍由所选赛道 YAML 的 `track.start_pose` 注入 |
| ins_simulator | `frame_id=odom`、`child_frame_id=base_link`、`publish_rate`、`gnss_status_rate/value`、位置/速度/角度噪声 | `config/ins_simulator.yaml`；发布 `/chcnav/odometry`、`/chcnav/velocity`、`/chcnav/gnss_status`；协方差有下限 |
| can_simulator | `channel`、`mission_mode`、`auto_start`、帧 ID、`go_gate.*`、`control_timeout_sec`、`heartbeat_timeout_sec`、`steer.max_steer_angle` | `config/can_simulator.yaml`；运行时项在 `modules.can_simulator` 维护，`channel` 同时派生给 FSD `can_interface` 的 `can.device`；`0x301` 超时发 `0x1E4=0x10` 急停；帧日志写入 `$WUTA_RUN_DIR/can/` |
| can_interface | `can.device`、`frames.*`、`go_gate.enabled`、`mode_cache.enabled` | `can.device` 由 `modules.can_simulator.channel` 派生；仿真同时传 `go_gate.enabled:=false`、`mode_cache.enabled:=false` |
| lidar_simulator | `track_file`、topic/frame 名（string）、`publish_rate_hz`/FOV/范围/噪声（double）、点数（int）、开关（bool） | `config/lidar_simulator.yaml`；`track_file` 在 `modules.lidar_simulator` 维护，并派生给车辆起点与辅助节点 |
| simulation_bridge | `ground_truth_topic`、`base_frame`、`manual_ready`（string/bool）；`publish_start_command`、`publish_mission_mode_cmd`、`publish_emergency`（bool）；`timing_min_lap_duration`（double）；`map_frame`、`mission_mode_cmd`、`publish_truth_localization` 由顶层 launch 注入 | `config/simulator_nodes.yaml`；提供仿真就绪/GO/急停/车检输入、真值计时、延迟、真值定位调试和状态显示；CAN 模式停发 start/mode/emergency；只统计真值圈次用于对照 |
| track_truth_map_publisher | `map_topic`、`visualization_topic`、`map_frame`（string）；`mapping_laps`（int）、`publish_rate_hz`（double）；`track_file` 由顶层 launch 注入 | `config/simulator_nodes.yaml`；默认 `use_track_truth_map:=true` 时把 YAML 锥桶坐标/颜色原样转换为 ConeMap（blue=左、yellow=右、red=起终区、orange=起终线）；达到正式建图圈数后闭环并写 `quality_ok=true`，不发布 YAML 中心线 |
| simulated_cone_colorizer | `input_topic`、`output_topic`、`ground_truth_topic`（string）；`max_match_distance`、`max_pose_age_sec`、`lidar_offset_x/y`（double）；`pose_history_size`（int）；`track_file` 由顶层 launch 注入 | `config/simulator_nodes.yaml`；仅原有模拟颜色模式启动；与检测级后融合路径互斥 |
| simulated_stereo_detections | `publish_rate_hz`、`max_range`、`seed`、`depth_dropout_probability`、`color_error_probability`；`track_file` 由顶层 launch 注入 | `config/simulator_nodes.yaml`；仅 `use_detection_fusion:=true` 时启动，向 `/perception/camera/cones` 发布模拟相机检测 |
| lidar_detection_node | `detector_type`、topic 名、地面/体素/聚类/几何阈值（含 `ground_max_tilt_deg`）、`model_path` | `config/lidar_detection.yaml`；RANSAC 地面法向约束到雷达 Z 轴，避免室内墙面被当作地面 |
| cone_map_builder | `merge_distance`、`consolidation_distance`、`min_hit_count`、`mapping_laps`、`min_red_cones`、`min_blue_cones`、`min_map_average_confidence`、`min_map_color_balance`、几何闭环阈值、`assign_colors`、`map_save_path`、`tf_lookup_timeout_sec`、`pending_detection_timeout_sec`、`max_pending_detections`、`localization_jump_*`、`use_latest_tf_fallback` | `config/cone_map_builder.yaml`；真实感知模式使用：每帧关联兼容轨迹并记录同帧共视近邻；定位跳变时清空待处理检测并暂停融合；闭环后按红/蓝数量、平衡与平均置信度写入 `ConeMap.quality_ok`；默认只使用检测采样时刻 TF。默认真值注入模式不启动本节点 |
| boundary_detector_node | 局部 `pairing_distance`/配对/Delaunay 参数；全局宽度、去重、几何邻域/切向一致性、最大段长/闭合距离、最小点数/覆盖率 | 只根据 ConeMap 与定位生成中心线；蓝左/黄右配对，红锥（起终区）和橙锥（起终线）不参与；失败时从蓝/黄/未知锥估计局部切向并筛选横跨赛道锥桶对，再以同一质量门槛验收并冻结；不读取 YAML 中心线 |
| path_generator_node | `trackdrive_explore_*`、`trackdrive_race_lap2/lap3_*`、`trackdrive_launch_*`、局部地平线（120 m / 迟滞重切 15 m）、重采样 0.5 m、平滑、可见距离与置信度参数；其他赛项参数 | `config/path_generator.yaml`；探索圈上限 6.0 m/s，比赛圈第 2/3 圈上限均为 13.0 m/s，曲率限速下限 3.0 m/s；起步前 5 m 限速 3.0 m/s；冻结环线切片后取曲率、可见距离、路径/定位置信度的最低速度上限；`angular.z` 透传有符号曲率 κ |
| wuta_logger | `record.*`、`topics.*` | `config/wuta_logger.yaml`；`planned.csv` 只记录 `/planning/final_waypoints` 的目标路径与目标速度（`index,lap,x_m,y_m,yaw_rad,target_speed_mps,t_sec,frame_id`）；`driven.csv` 记录位姿、`vx/vy/yaw_rate`、指令、`lap`、源时间戳；`centerline.csv` 独立记录 `/planning/centerline` 的原始中心线（`msg_stamp_sec,t_sec,frame_id,index,lap,closed,x_m,y_m,yaw_rad,ds_m,s_m,kappa_1pm`），`closed` 由 `/planning/global_centerline_ready` 标记冻结全局线（1）与 EXPLORE 局部线（0），`kappa_1pm` 为位置三点差分曲率，几何未变化的帧去重；地图仍由 `cone_map_builder` 保存 |
| controller_node | 车辆几何、顶层 `mpc.*` 基线及各赛项 `mpc.*` 差异覆盖、`visualization.*`（含 `arrow.enabled`、`prediction.enabled`）、`control.rate_hz`、`max_steering_rate_deg_s`、Skidpad/Acceleration 完成位置与速度阈值 | `config/controller.yaml`；五维 LTV-MPC 单一控制器；`visualization.enabled=false` 时关闭 `/control/target_viz`；未知 MPC 键或残留 `pure_pursuit` 键启动即抛异常 |
| mission_manager | `trackdrive_finish_laps`（int，默认 3）；传感器自检 `check_lidar`/`check_imu`/`check_camera`、`sensor_timeout_sec`、`selfcheck_*`、各传感器话题 | `config/mission_manager.yaml`；只消费 `ConeMap.quality_ok`、定位就绪/置信度与 `/system/lap_count`，保留完成圈数判定；自检失败切 EMERGENCY |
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
覆盖为 true/3，并关闭 `assign_colors`。启动参数 `use_detection_fusion`（bool，默认 false）。

`use_detection_fusion=true` 时由 `simulator.launch.py` 挂载
`base_link -> sim_camera_left_optical_frame` 静态 TF（坐标轴右/下/前，安装高度 0.5 m）。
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

- 车辆：`vehicle_model` 的运动学自行车模型，轴距默认 1.614 m；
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
