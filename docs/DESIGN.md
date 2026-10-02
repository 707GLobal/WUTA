# WUTA ROS 2 内部设计

颜色设计以模型原始编号为准：RED=0、YELLOW=1、BLUE=2、ORANGE=3、UNKNOWN=4。
当前边界为红左/蓝右，传递与迁移说明见 [锥桶颜色](CONE_COLORS.md)。

## 1. 模块设计与代码位置

| 模块 | 核心类 / 位置 | 初始化与运行 |
| --- | --- | --- |
| 车辆仿真 | `VehicleModel`；`WUTA-SIM/vehicle_model/src/vehicle_model/vehicle_model/vehicle_model.py` | 订阅命令；按 `dt` 积分自行车模型并发布 Odometry |
| LiDAR 仿真 | `LidarSimulatorNode`、`LidarSimulator`；`WUTA-SIM/perception_simulation/lidar_sim/` | 加载 YAML；启动时发布静态地图；定时生成 scan |
| 仿真桥接 | `SimulationBridge`；`WUTA-SIM/simulator_bringup/simulator_bringup/simulation_bridge.py` | 发布就绪和仿真开始输入；以真值跨线计单圈、以 LiDAR/命令头时间戳计延迟；订阅 MissionState 做状态可视化；真值 pose/TF 仅作显式回退 |
| 任务状态机 | `MissionManager`；`WUTA-FSD/ros2_ws/src/system/mission_manager/` | 唯一发布 MissionState；验证地图/定位/中心线门槛，按定位过线统计 Trackdrive 三圈 |
| 感知 | `LidarDetectionNode` 与 `TraditionalDetector`；`WUTA-FSD/.../perception/lidar_detection/` | PointCloud2 转 PCL，检测后发布 ConeArray |
| 锥筒地图 | `ConeMapBuilder`；`WUTA-FSD/.../mapping/cone_map_builder/` | 用 TF 变换检测，去重、颜色分配、闭环和定时发布 |
| 边界/中心线 | `BoundaryDetectorNode` 与 `PathSearch`；`WUTA-FSD/.../planning/boundary_detector/` | EXPLORE 局部搜索；闭环后从红蓝锥地图生成、验收并冻结有序全局中心线 |
| 路径 | `PathGeneratorNode`；`WUTA-FSD/.../planning/path_generator/` | Trackdrive 环线切片和分圈速度剖面；Skidpad 固定四圈、退出和停车路径；Acceleration 解析直线路径 |
| 控制 | `ControllerNode`、`PurePursuit`、`TwistFilter`；`WUTA-FSD/.../control/controller/` | 定时计算目标点、转向与速度限幅 |
| 定位 | `INSSimulator`、`kiss_icp_node`、`kiss_odom_sanitizer_node`、`ekf_node`、`LocalizationManager`、`NdtLocalization` | 默认由 INS 约束 EKF，KISS 保持诊断输出；可选 sanitizer 只融合 KISS 增量速度；NDT 仅在 NDT 模式运行 |

所有自定义 C++ 节点以 `rclcpp::spin(std::make_shared<...>())` 运行；Python 节点以
单节点 `rclpy.spin(node)` 运行。它们没有 ROS lifecycle 状态机，启动、运行和
shutdown 分别对应构造函数、回调/定时器和 `destroy_node()`/`rclcpp::shutdown()`。

## 2. Algorithm Design

### 2.1 LiDAR 与真值地图

```text
track YAML + vehicle pose
  -> 视场/距离/前向筛选
  -> 可选锥筒遮挡判断与检测概率
  -> 锥筒表面点 + 高斯噪声 + 地面点
  -> PointCloud2（lidar frame）
```

YAML 中的全部锥筒另作为静态 `map` marker 发布。marker 的圆柱高度按 YAML 底面位置
居中，颜色/尺寸来自锥筒规格，文本 marker 给出编号、类型和尺寸。此真值话题不进入
FSD 建图链路。

### 2.2 传统锥筒检测与地图

检测器以高度阈值或 RANSAC 去地面、体素下采样、欧氏聚类，再以宽度/高度/距离筛选。
`ConeMapBuilder` 以消息时间戳查询 `map <- sensor_frame`，以最近且语义颜色兼容的轨迹在
`merge_distance` 内做命中次数加权平均；同一帧中一个轨迹最多匹配一个检测，未确认锥筒在发布前由 `min_hit_count` 过滤。
启用 `assign_colors` 时，未知色可按车体对齐的传感器侧向坐标猜色：y>=0 为红色，y<0 为蓝色。
上游相机/融合提供的语义颜色始终优先，未知色位置兜底采用距离最近的一次左右观测，
避免远处相邻赛段的重复观测主导颜色。每个检测帧后按独立的
`consolidation_distance` 对兼容、从未同帧共视的轨迹做传递式合并，及时清除定位修正后逐渐收敛的重复堆叠，同时保留密集弯道真实相邻锥桶；
`min_hit_count=3` 再过滤短寿命候选。若相邻定位回调位移超过 1 m，builder 清空待处理检测并冷却 2 s，避免 KISS-ICP 错误重定位时将整段检测写入错误 map 位置。收到正式 `/system/lap_count` 达到
`mapping_laps` 后地图冻结并保存 YAML；累计行驶、起点距离和朝向组成的几何回环检测保留为
独立兜底。

无相机仿真可启用 `use_simulated_cone_colors`。检测器先将无颜色 ConeArray 发布到
`/perception/lidar/cones_raw`，`simulated_cone_colorizer` 使用同一采样时刻的真值位姿
将检测中心变换到 `map`，与 YAML 锥桶做距离门控匹配后仅复制颜色，再交给
`ConeMapBuilder`。builder 在该模式下关闭左右位置颜色启发式，但仍独立负责坐标估计、
命中融合、去重和闭环；因此该模式可评价建图几何，不等同于 `use_track_truth_map` 的
完整 ConeMap 快捷输入。独立后融合模式实机默认使用 C++ 双目深度适配与后融合节点，
输出 `/perception/fused/cones` 接入现有建图；原 Python 节点可通过启动参数切回。
实机已接入 ZED 2i/M1 外部驱动，默认使用 `yolov8sp2-int8.engine`，以
1280x768 张量推理，red/yellow/blue 原始类别编号 0/1/2 直接对应 FSD 红/黄/蓝。选择 LW-DETR engine
时会由 C++ `lwdetr_tensorrt_node` 处理；原 Python `yolov8_node` 保留供 YOLO 使用。
实机地面 RANSAC 法向限制为雷达 Z 轴 5° 内；未匹配相机框可从同帧原始点云裁剪并按
注册深度 ±0.4 m 分层，以 0.05 m 体素和 0.15 m 连通距离补充几何合格的真实点簇。
实机仅发布匹配框的目标，颜色概率门限 0.6；地图至少累计三次颜色支持且占有效颜色票
70% 才确认颜色，不要求三次连续。位置融合在实机保持关闭。
详见 [后融合设计与入口](LATE_FUSION.md)，包含时间补偿、关联与颜色确认以及实现限制。
实地门限与红锥/橙锥当前帧调试说明集中在
[perception/config](../WUTA-FSD/ros2_ws/src/perception/config/README.md)。

### 2.3 规划与控制

Trackdrive：EXPLORE 时，`BoundaryDetectorNode` 提取 lookahead 范围内的红/蓝/未知锥筒，
优先红左/蓝右配对生成局部中心线，语义颜色暂缺或配对不足时由 Delaunay 几何搜索保守兜底。
黄锥和橙锥不参与边界配对或几何候选集合。对于相邻赛段过近的紧凑布局，单靠无颜色
LiDAR 锥筒的 Delaunay 几何关系无法可靠消除跨段歧义，已接入的相机颜色还须与几何/时序
门控共同验收。`ConeMap.is_closed=true` 后，它从闭环锥桶地图配对
红蓝边界、按车辆初始航向排序并验收覆盖率/闭合距离/段长，成功后冻结有方向的全局中心线；
若少量左右侧标签错误使彩色配对无法闭合，则从同一 ConeMap 估计锥桶边界局部切向，只保留
近似垂直于两端切向的横跨赛道锥桶对，再执行相同的排序和质量门槛。该兜底不读取赛道 YAML
或真值中心线。`PathGeneratorNode` 从冻结环线按连续进度切取 40 m
前向路径，按三点曲率计算 `v=sqrt(lateral_accel_limit / |curvature|)`。第一、二、三圈默认
速度上限依次为 7、9、10 m/s，且取前向可见距离、路径置信度和定位置信度形成的更低安全上限。
Skidpad 按 `skidpad_start_*` 固定 map 参考生成：右环顺时针
两圈、左环逆时针两圈，再沿进入方向退出 25 m 并制动；不以实时定位位姿重建。Acceleration
按赛道 map 参考穿过 75 m 终点线后在 100 m 停止区恒减速度制动。控制器在 `EXPLORE`、
`MAPPING_DONE` 或 `RACE` 启用，避免门槛验收期间停车：通常以速度
比例的 lookahead 选择目标点，Pure Pursuit 计算命令，`TwistFilter` 再执行车辆约束/安全
过滤。Trackdrive 默认使用受限动态前视：检查车辆前方 12 m 局部中心线曲率，直线保持
`trackdrive_lookahead=5.0 m`，高曲率弯道平滑缩短至 `trackdrive_min_lookahead=3.0 m`，且不以规划目标速度为输入；
前视距离再按 `trackdrive_lookahead_rate_limit=3.0 m/s` 限制变化。首个有效前向目标出现后，控制器以
`trackdrive_start_speed=3.0 m/s` 固定目标速度持续 `trackdrive_start_speed_duration=4.0 s`，使初始在线建图和
局部中心线稳定；该阶段结束后再采用前视点的曲率速度。短暂失去前向目标时以低速保留上一有效命令，
超时后停车；Acceleration 保持动态前视。Skidpad 专用 `skidpad_lookahead=3.0 m` 覆盖通用动态前视（5 m/s 下原本为 10 m）：
圆的半径仅 9.125 m，10 m 前视会跨越交叉点的曲率切换，从而在第一/三圈切入内侧、或在第四圈
出口过早卸载转向。自交叉 Skidpad 路径通过单调前向进度索引保持圈序；零速终点只有在车辆
进入完成位置容差后才能成为进度点，避免定位噪声导致出口或停止区提前停车；停车后控制器通知
`mission_manager` 发布 `FINISH`。

### 2.4 定位模式

`ins_simulator` 默认以 20 Hz 缓存 `/sim/ground_truth`，向位置、yaw、速度和角速度注入
可配置高斯噪声及协方差，再发布 `/cg410/odometry`。KISS-ICP 将 `/hesai/pandar` 注册为
`/kiss/odometry`；其 `lidar_odom_frame=odom` 且不发布 TF。仿真默认
`fuse_kiss_odometry=false`：EKF 使用 CG-410 INS 的绝对位置、航向、纵向速度和 yaw rate，
KISS 持续运行并为诊断及 map_saver 提供数据，但其全局位姿不进入 EKF。

显式设置 `fuse_kiss_odometry=true` 时，`kiss_odom_sanitizer_node` 根据相邻 KISS 位姿增量计算
车体系平面速度和 yaw rate。节点检查有限值、时间间隔、硬速度/角速度上限，并与最近 INS
速度和 yaw rate 做一致性比较；通过后只发布 `/kiss/odometry_sanitized` 的 twist 分量。
因此 KISS 的任意全局原点、回环漂移或错误重定位都不会作为绝对 pose 注入 EKF。该可选模式已完成
首圈及进入 RACE 的冒烟验证，默认仍保持关闭。
bringup 另发布静态同原点
`map -> odom` 与 `base_link -> lidar`，避免 TF 发布者冲突。`LocalizationManager` 在
`LOC_KISS_ICP` 时将 `/odometry/filtered` 转为 `/localization/pose`，在 `LOC_NDT` 时接受
`/ndt/pose`；它拒绝非有限位姿/协方差，并在 `FINISH` 停止继续转发位姿（`EMERGENCY` 后
仍转发，供 driven trajectory 绘制制动轨迹，但定位保持不可用）。
`use_ground_truth_localization:=true` 是调试回退，不应与默认 EKF TF 并用。
该参数为 `false` 时，`simulation_bridge` 不创建真值 pose publisher 或 TF broadcaster。
NDT 读取 PCD 地图、等待初始位姿，在 NDT 模式对降采样 scan 匹配并维护最多 500 个 pose
的路径。`map_saver` 的传感器到 map 变换在源码中仍标为 TODO，使用它保存地图前必须验证
TF 假设。

### 2.5 调试可视化与状态机

`path_generator` 发布 `/planning/final_waypoints_viz`（规划参考路径）和
`/planning/driven_trajectory_viz`（定位估计的实际行驶轨迹）。后者只在可视化层对
`/localization/pose` 做一阶平滑与最小空间间隔采样，并拒绝非有限值及超过
`driven_trajectory_max_step` 的显示跳变；`FINISH` 后停止追加（`EMERGENCY` 后继续追加，
覆盖车辆制动滑行段，车辆停稳后由最小空间间隔自然截止）。它不回写 EKF、不改变
建图，也不改变控制输入。
因此 Ground Truth 用于判断仿真车辆真实运动，Driven Trajectory 用于观察实车可获得的定位轨迹。

`simulation_bridge` 不拥有任务状态：它发布就绪、可选真值定位，并在仿真中作为临时 VCU 输入源
周期发布 `/system/mission_mode_cmd`、`/system/start_command`、`/system/emergency=false` 与
`/system/inspection_trigger=false`；它订阅唯一的 `/system/mission_state` 生成
`/system/status_viz` 文字 marker。`mission_manager` 在两项 ready 后进入 READY，收到
`/system/start_command` 后进入 EXPLORE。Trackdrive 在地图闭合、地图质量、定位质量、冻结
全局中心线及第一圈均通过后进入 RACE；它用 `/localization/pose` 建立有限起终线并发布
`/system/lap_count`，第三圈后进入 FINISH。Skidpad/Acceleration 仍接收控制器的
`/system/mission_complete`。`manual_ready:=true` 时，bridge 以 RViz
`/clicked_point` 锁存人工 ready，供调试状态机。

FSD 的 `ros2_ws/src/system/can_interface/` 是实车 CAN/VCU 适配预留源码：其接口约定为 CAN
输入发布任务控制与车速、订阅任务状态/车检结果回传 CAN。该目录当前缺少 ROS package 构建文件，
默认 bringup 不编译、不启动；文档中的实车 CAN 输入均为待实现，不可当作已有硬件能力。

### 2.6 仿真赛项指标

`SimulationBridge` 以 `/sim/ground_truth` 的 `Odometry.header.stamp` 和位置计算成绩，因此
不受 INS/KISS-ICP/EKF 估计误差影响。Acceleration 从 `x=0` 起点线到 `x=75` 终点线；
Skidpad 在 `x=0` 的同一条线完成每个圆；Trackdrive 的正式圈次不使用仿真真值线，而由
`mission_manager` 以首次有效定位位姿及航向建立有限起终线，检查离线距离、累计距离、用时、
横向范围、穿越方向和航向。`SimulationBridge` 的真值过线只发布 `/system/lap_time` 并对照
正式 `/system/lap_count`，不触发 Trackdrive 完成。

控制器每次发布 `autoware_msgs/Command` 前填充 `header.stamp`。bridge 保存最新
`/hesai/pandar.header.stamp`，在收到命令时发布两者之差到 `/system/simulator_latency`；这表示
从最近一帧 LiDAR 采样发布到控制命令发布的端到端时延，不包含 DDS 到 bridge 的观测延迟。

## 3. Communication and Concurrency Design

Topic 被用于连续流（点云、位姿、路径、命令和状态）；当前项目没有自定义 action。KISS
的 `reset` 使用 service，因为它是一次性状态改变。

`ConeMapBuilder` 明确创建两个 `MutuallyExclusive` callback group：50 Hz pose 回调和较慢的
锥筒整合回调互不占用同一个组；其 `main` 使用 `MultiThreadedExecutor`，使这两个组可并行执行。
其他项目节点未创建 callback group，按单执行器回调模型运行。

时间设计：INS 使用 ground-truth header stamp；KISS 使用点云 stamp；EKF 用融合输出时间戳
发布 `odom -> base_link`。LiDAR 点云和 ConeArray 保留采样时间；`cones_viz` 在采样时刻
精确转换到 `map` 后发布。ConeMapBuilder 先按检测采样时间等待 TF，暂时不可用时排队重试，默认不使用 latest TF，
避免因为车辆运动把历史检测转换到错误位置。

## 4. Design Decisions

| 问题 | 选择 | 原因与替代方案 |
| --- | --- | --- |
| 真值赛道如何调试 | 默认 `/sim/lidar/track_cones` 只作静态 marker；`use_track_truth_map` 提供完整 ConeMap 快捷输入；`use_simulated_cone_colors` 只给在线 LiDAR 检测补颜色 | 快捷地图用于隔离规划/控制；颜色注入保留在线坐标、去重和闭环建图。两种模式均不向规划提供 YAML 中心线，也不替代正式相机融合 |
| 坐标变换与跳变保护 | ConeMapBuilder 只按检测时间查询 TF，短暂缺失时排队重试；定位跳变超过 1 m 时清队列并暂停 2 s | 保持传感器时序，避免用车辆当前位姿转换历史点云；即使时间戳正确，也不让错误 KISS/EKF 重定位固化为重复锥桶 |
| Trackdrive 路径 | EXPLORE 局部路径 + 闭环地图冻结全局中心线 | 第一圈在线建图，后两圈沿已验收的有序环线竞速；中心线始终由 ConeMap 推导 |
| 紧凑赛道跨段歧义 | 已实现检测级颜色融合与模拟入口，实机已接入 ZED/M1 和 YOLO TensorRT | 采用投影与空间门控关联；颜色不能单独保证消除跨段歧义，仍需验证几何与时序一致性。相机编号同号传入 ConeArray，红/蓝边界保留在 ConeMap 内 |
| Skidpad 交叉点跟踪 | Pure Pursuit 单调局部进度窗口 | 四圈与出口存在几何接近/重合点，按全部未来点搜索会直接跳至出口；每次只在有限连续窗口内推进可保证圈序 |
| Skidpad 横向前视 | 固定 `skidpad_lookahead=3.0 m` | 通用 `v×2.0` 在 5 m/s 时为 10 m，接近圆半径并跨越交叉点的曲率突变；短前视保留当前圆的转向至实际切换点 |
| Trackdrive 横向前视 | 曲率预判的受限动态前视（3–5 m），短暂目标丢失低速保持 | 在前方 12 m 计算稳健曲率，弯前缩短、直线拉长；不依赖 path_generator 目标速度，且以 3 m/s 限制变化，抑制地图刷新和噪声造成的指令突变。局部中心线短暂反向/缺失时最多保持 0.5 s、2 m/s，超时停车 |
| Trackdrive 纵向速度 | 第一圈 7、第二圈 9、第三圈 10 m/s 上限，叠加曲率/可见距离/路径与定位置信度限速 | 第一圈保持已有速度；只有门槛通过才逐圈提速，质量下降时自动回到保守速度 |
| 转向抖动抑制 | 连续 Pure Pursuit 曲率 + `max_steering_rate_deg_s` | 移除小横向误差的非连续放大；输出再按控制频率限转向速率，避免定位噪声直接成为执行器突变 |
| Acceleration 停车 | 固定 map 路径 + 终点线后恒减速度 | 计时 75 m 内保持速度；停止区使用 `v²=2aΔx`，避免线性速度-距离剖面造成停止点前无限逼近 |
| 仿真状态所有权 | mission_manager 唯一发布 MissionState | bridge 与状态机同时发布会产生竞争；bridge 只提供仿真 ready/start 输入与状态显示 |
| 定位 TF 所有权 | EKF 是默认唯一动态 TF 发布者 | 防止 KISS、真值 bridge 与 EKF 同时发布 `base_link`；真值 bridge 仅以显式参数回退 |
| RViz marker 话题 | `.rviz` 使用 `Topic` 字段 | 无效字段会被 RViz 回退为 `visualization_marker_array`，该默认名不是系统接口 |
