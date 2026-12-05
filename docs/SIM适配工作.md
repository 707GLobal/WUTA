# SIM 适配工作

本文只记录“让 WUTA-SIM 对齐当前 WUTA-FSD”的实施口径，不展开 FSD 模块原理。原则：优先改 launch 参数与 SIM 侧适配，不改 FSD 业务逻辑；能复用就不新写。

## 1. 已确认决策

| 项 | 决策 |
|---|---|
| 感知链路 | 默认关闭融合（`use_detection_fusion=false`）；专项开启时走完整链路：`lidar_detection + simulated_stereo_detections + detection_fusion + cone_map_builder` |
| GNSS 心跳 | 在 `ins_simulator` 内发布 `/chcnav/gnss_status`（`std_msgs/UInt8`，`data=4`）；`mission_manager` 自 `c236a1a` 起改用标准消息，不改其安全逻辑 |
| CAN | `can_simulator` 改为严格 VCU 模拟器，走 `vcan0`，与 `can_interface` 对接收发 |
| 档位/发车 | 严格走 CAN：`can_simulator` 发 `0x501` 档位帧和 `0x1E4` GO；`simulation_bridge` 停发 start/mode |
| 日志目录 | `wuta_logs/simulation/<赛项>/<YYYYmmdd_HHMMSS>/`，赛项为 `acceleration`、`skidpad`、`trackdrive`；`latest` 指向最近一次运行 |
| 日志内容 | 复用 FSD 已有落盘：`path_generator` 轨迹、`cone_map_builder` 地图；`fsd_modules/` 放 FSD 节点日志软链，`sim_modules/` 放 `manager.log`、`gui.log`；参数快照分 `configs/sim`、`configs/fsd`；ROS 原始日志进 `ros/`；启动脚本负责建目录、写 `sim_modules/manager.log` 与 `run.json`、复制参数快照、转换赛道并建立日志软链，不复制节点日志内容 |
| GUI | 删除参数页与日志页，只保留构建/启动两页；参数改 `config/*.yaml`，起点改所选赛道 YAML；GUI 启动日志写入运行目录的 `sim_modules/gui.log`，不再写根目录 `logs/` |
| 纯仿真边界 | 当前无实车传感器：删除实车入口、YOLO 训练与硬件文档；融合入口并入 `simulator.launch.py`；FSD 代码与 `camera_detection` 包不动（见第 11 节） |
| 验收 | `compileall` 通过 + `--build-only` 通过 + 10 秒无头冒烟通过 |
| 消息依赖 | FSD 自 `c236a1a` 起不再依赖 `msg_interfaces`，可直接 `colcon build`；不 source FINAL/HIL overlay |
| 外部依赖 | `robot_localization` 子模块保持 3.5.4（`8696ee5`，`origin/humble-devel`），不改其源码；不要用 `7dfb6aa`（3.10.1 Rolling，生命周期 EKF，Humble 编译失败） |
| INS 行为参考 | `humble-chcnav-cgi_ros2pkg` 的 `ChcnavFsdBridge`：`/chcnav/devpvt` → `/chcnav/odometry` + `/chcnav/velocity` + `/chcnav/gnss_status`，不发布 TF |
| CAN 参考 | `zlgcan_bridge` 的 SocketCAN 收发骨架 + `docs/VCU - 工控机_电机报文 CAN通信协议.md` |
| 默认链路 | CAN 是唯一控制链路，`vcan0` 缺失时启动直接失败；不再提供 ROS 直连旁路 |
| 纵向执行 | `vehicle_model` 用 CAN 解出的 `throttle_brake` 积分车速，复用现有 `max_accel=3.0`、`max_decel=7.5` |
| GNSS 状态 | `/chcnav/gnss_status` 只发 `std_msgs/UInt8`，`4`=RTK 固定；不再构造 `Hcinspvatzcb` 大报文 |
| 旧话题 | 删除 `/cg410/odometry` 和 `/localization/velocity`，只保留 `/chcnav/*` |

## 2. 实施前基线问题

以下问题已在 P0/P1 处理并可构建，冒烟通过前不视为完成。

1. **启动脚本依赖已删除的 `build_ws.sh`**：原脚本强制检查 `WUTA-FSD/ros2_ws/build_ws.sh`，该文件已不存在。现改为直接 `colcon build` FSD 17 包，`--skip-build` 可跳过构建。
2. ~~**`mission_manager` 依赖缺失**~~（已由 `c236a1a` 解决）：`mission_manager` 改用 `std_msgs/UInt8` 的 `/chcnav/gnss_status`，FSD 可直接构建，不再需要 `msg_interfaces` 或 FINAL overlay。
3. **GNSS 门控挡住发车**：[mission_manager.cpp](file:///home/ubuntu22/WUTA/WUTA-FSD/ros2_ws/src/system/mission_manager/src/mission_manager.cpp#L135-L147) 要求 `/chcnav/gnss_status` 的 `data==4`。`ins_simulator` 已按 20 Hz 发布 `UInt8=4`，需冒烟确认能进入 RACE。
4. **完整融合与 CAN 接线**：[simulator.launch.py](file:///home/ubuntu22/WUTA/WUTA-SIM/simulator_bringup/launch/simulator.launch.py) 已启动 `simulated_stereo_detections`、相机静态 TF 和 `can_interface_node`；`use_detection_fusion` 默认 `false`，融合专项传 `true`。
5. **`robot_localization` 指针被改到 Rolling**：`ae07e0e` 把子模块从 `8696ee5`（3.5.4，humble-devel，普通 `Node`）改到 `7dfb6aa`（3.10.1，Rolling，生命周期节点），Humble 下源码编译失败。处理：指针恢复 `8696ee5`，不改其源码，也不改 FSD 业务代码。

## 3. 接口契约

| 链路 | FSD 期望 | SIM 改造前 | 改动 |
|---|---|---|---|
| INS 位姿 | `/chcnav/odometry`，`frame_id=odom`、`child_frame_id=base_link` | `/cg410/odometry`，frame `map` [ins_simulator.py](file:///home/ubuntu22/WUTA/WUTA-SIM/ins_simulator/ins_simulator/ins_simulator.py#L35-L42) | 默认值改 `/chcnav/odometry`、`frame_id=odom`；删除 `/cg410/odometry` |
| INS 心跳 | `/chcnav/gnss_status`（`std_msgs/UInt8`），`data=4` | 无 | `ins_simulator` 新增：20 Hz 发布 `UInt8=4` |
| 车速 | `/chcnav/velocity`（`TwistStamped`，frame `base_link`），数值等于 odometry 的 twist | `/localization/velocity` [can_simulator.py](file:///home/ubuntu22/WUTA/WUTA-SIM/can_simulator/src/can_simulator/can_simulator/can_simulator.py) | 移到 `ins_simulator` 发布；删除 `/localization/velocity`，CAN 节点不再发速度 |
| INS 协方差 | 位置/角度/速度方差必须大于 0，EKF 用马氏门限，0 会让门限失效 | 已有 `_fill_covariance` [ins_simulator.py](file:///home/ubuntu22/WUTA/WUTA-SIM/ins_simulator/ins_simulator/ins_simulator.py#L185-L213) | 加下限：位置 ≥1e-6、角度 ≥1e-8、速度 ≥2.5e-3；噪声参数设 0 时也不能为 0 |
| 雷达检测 | 包内 yaml 默认 `input_topic=/rslidar_points`（C++ 默认 `/hesai/pandar`） | 点云 `/hesai/pandar`，launch 未覆盖 | 覆盖 `input_topic=/hesai/pandar`，并沿用 FINAL 调参：`use_ransac=false`、`ground_z_threshold=-0.95`、`voxel_leaf_size=0.1`、`voxel_before_ground=false` |
| 融合 | `pointcloud_topic=/rslidar_points`；`fixed_frame` 默认已是 `odom` | 只用默认 yaml | 覆盖 `pointcloud_topic=/hesai/pandar`、`guided_clustering=false`、`fuse_positions=false`、`publish_unmatched_lidar=false`、`min_color_probability=0.6` |
| 任务机 | `lidar_topic=/rslidar_points`、`check_camera=true` | 无相机图像 | 覆盖 `lidar_topic=/hesai/pandar`、`check_camera=false` |
| 相机 TF | `base_link→sim_camera_left_optical_frame` | 只有 `base_link→lidar` | 增加静态 TF（见 3.1） |
| 车辆几何 | 1.614 m / 28° [controller.yaml](file:///home/ubuntu22/WUTA/WUTA-FSD/ros2_ws/src/control/controller/config/controller.yaml#L6-L7) | 1.614 m / 28° [vehicle_model.yaml](file:///home/ubuntu22/WUTA/WUTA-SIM/vehicle_model/src/vehicle_model/config/vehicle_model.yaml) | 已统一为 controller 值；顶层不再覆盖几何参数 |
| 控制语义 | 控制器输出 `throttle_brake` PID 开度 | `vehicle_model` 直接用 `Command.speed` [vehicle_model.py](file:///home/ubuntu22/WUTA/WUTA-SIM/vehicle_model/src/vehicle_model/vehicle_model/vehicle_model.py#L169-L176) | CAN 是唯一输入：只订阅 `/sim/can_control_command`，`a = throttle_brake>=0 ? throttle_brake*max_accel : throttle_brake*max_decel`，复用现有 3.0/7.5；负开度视为制动，`v` 不低于 0，不模拟倒车 |
| 赛道颜色 | 左红右蓝 | `trackdrive` 左蓝右黄；`acceleration`/`skidpad` 已是红/蓝 | 启动时写入 `configs/sim/track.yaml`：仅含 `yellow_cones` 的赛道做 `blue→red`、`yellow→blue`；已是红/蓝的赛道原样复制 |
| 默认赛道 | `trackdrive.yaml` 存在 | 配置默认 `track6`，不存在 | 改为 `trackdrive` |
| 相机检测 | 融合需要 `/perception/camera/cones` 与 `/perception/camera/camera_info`，frame `sim_camera_left_optical_frame` | launch 未启动 `simulated_stereo_detections` | 增加节点（仅 `use_detection_fusion=true` 时），传 `track_file` |
| 融合开关 | 默认关闭融合（本项目决策） | launch 默认 `false`，`simulator_defaults.yaml` 无此项 | 保持默认 `false` 并写入 `config/simulator_defaults.yaml`；融合专项传 `use_detection_fusion:=true`；模拟相机与相机 TF 仅在 `true` 时启动，已并入 `simulator.launch.py`，删除 `fusion_simulator.launch.py` |
| CAN 节点 | CAN 模式需 `can_interface` 收发 `0x210/0x301`、解析 `0x501/0x211/0x1E4` | launch 未包含 | 增加 `can_interface_node`，传 `can.device:=vcan0`、`mode_cache.enabled:=false`、`go_gate.enabled:=false` |
| 记录路径 | `record.run_dir`、`map_save_path` | launch 未声明 | 增加 launch 参数并传给 `path_generator`、`cone_map_builder` |
| 日志接线 | FINAL 有 `fsd_modules/`、`ros/` | 节点日志只到终端/`~/.ros/log` | 设 `ROS_LOG_DIR` 并软链到运行目录，见第 6 节；不改 FSD launch 的 `output` |

### 3.1 坐标系与 TF 约定

结论：可以对齐，无左右/正负翻转。改动集中在 SIM 侧与 launch 参数，不改 FSD 业务代码。

TF 契约（两种定位模式必须一致）：

| 变换 | 发布者 | 值 | 说明 |
|---|---|---|---|
| `map→odom` | 静态 TF（launch） | 恒等 | 仿真无建图漂移，保持恒等 |
| `odom→base_link` | EKF（`publish_tf=true`）或真值 bridge | 位姿真值 | 全程只能有一个发布者 |
| `base_link→lidar` | 静态 TF | `0 0 1.0` | 必须与 `lidar_simulator.yaml`、颜色节点 offset 一致 |
| `base_link→sim_camera_left_optical_frame` | 静态 TF | xyz `0 0 0.5`，quat `-0.5 0.5 -0.5 0.5` | REP-103 光学系：x 右、y 下、z 前 |

修改清单：

1. **相机 TF（硬缺口）**：新增上述静态 TF。否则融合查 `camera←lidar` 失败，全部报 `transform_unavailable`，颜色永远关联不上。
2. **INS frame 改 `odom`**：`/chcnav/odometry` 的 `frame_id=odom`、`child_frame_id=base_link`，对齐 EKF 的 `world_frame=odom`。`map→odom` 恒等时，`localization_manager` 把 EKF 位姿直接标成 `map` 仍然成立，不改它。
3. **真值模式统一 TF 树**：`simulation_bridge` 的 `map_frame` 传 `odom`，改发 `odom→base_link`（`/localization/pose` 的 frame 同步为 `odom`）。控制器只读位姿、不查 TF，不受影响；两种模式 TF 树一致，RViz 固定帧不用切换。
4. **雷达/相机外参保持 SIM 安装位置**：当前雷达 z=1.0、x/y=0，颜色节点 `lidar_offset_x/y=0`，二者已一致。不要只把 TF 改成实车 x=2.33 而不同步 offset，否则锥桶整体偏 2.33 m；改外参必须 TF、`lidar_simulator.yaml`、颜色节点 offset 三处同步。一期不动。
5. **融合输出在雷达系**：`detection_fusion` 的 `output.header=lidar.header`，`cone_map_builder` 靠 TF 转到 `map`，所以第 1、4 条必须先正确。
6. **角度单位**：赛道 YAML 的 `track.start_pose.yaw` 是弧度；`start_pose.x/y` 为米。起点只改赛道 YAML，不再通过启动参数或 GUI 设置。
7. **雷达 frame 名保持 `lidar`**：只通过参数覆盖 `lidar_detection input_topic`、fusion `pointcloud_topic`、mission `lidar_topic` 三处，不在代码里写死 `/rslidar_points`。
8. **EKF 版本**：`robot_localization` 保持 3.5.4（`8696ee5`，普通 `rclcpp::Node`），`localization.launch.py` 用普通 `Node` 启动即可；不要升到 3.10.1（生命周期节点，原 launch 不会 configure/activate）。

验证：默认模式下 `ros2 run tf2_tools view_frames` 应只有一棵树 `map→odom→base_link→lidar`；`use_detection_fusion:=true` 时树中增加 `sim_camera_left_optical_frame`。`odom→base_link` 在任一模式下只有一个发布者（EKF 或真值 bridge 二选一）。

来源：第 1、2、4、6、7 条与 [run_wuta_sim_validation.py](file:///home/ubuntu22/WUTA2026_FINAL/tools/run_wuta_sim_validation.py#L86-L103) 的已验证组合一致（`frame_id=odom`、相机 TF 值、`map→odom` 恒等、三处话题覆盖、赛道颜色转换均逐行对应）。第 3 条 FINAL 未启用真值定位（`publish_truth_localization=False`），是推论；CAN 与 `/chcnav/gnss_status` 也不在 FINAL 验证范围内（脚本不启动 `can_interface`、不发心跳），需冒烟单独确认。

## 4. 实施顺序

### P0 构建与启动
- `robot_localization` 子模块指针恢复 `8696ee5`（3.5.4）：不改其源码，不升级 Rolling；`colcon build` 直接编译 17 包。
- `start_simulator.sh`：删除 `build_ws.sh` 依赖，改为直接 `colcon build` FSD 全部 17 包；保留 `--clean/--lightweight/--build-only`；自 `c236a1a` 起无 `msg_interfaces` 等外部 overlay。
- 新增 `--can-device`（默认 `vcan0`）、`--smoke`（10 秒无头自检）；CAN 固定启用，不再提供 `--no-can`。
- 启动前预检：`ip link show vcan0`、FSD/SIM install 是否齐全；失败时给出单行修复命令。
- 每次启动按 `mission_mode` 创建 `wuta_logs/simulation/<赛项>/<YYYYmmdd_HHMMSS>`，导出 `WUTA_RUN_DIR`、`ROS_LOG_DIR=$WUTA_RUN_DIR/ros`，更新 `latest` 软链；`mission_mode` 非法时回退 `trackdrive`。
- `ros2 launch` 输出用 `tee` 写 `log/launch.log`；脚本阶段写入 `sim_modules/manager.log`；启动后扫描 `ROS_LOG_DIR` 建立 `fsd_modules/` 软链（见 6.4），不改 FSD launch 的 `output`。
- 启动时把本次实际加载的 SIM/FSD 参数文件分别复制到 `configs/sim/`、`configs/fsd/`；转换后的赛道写到 `configs/sim/track.yaml`。
- 把 `record.run_dir`、`map_save_path` 指向该运行目录（见第 6 节）。

### P1 定位、车辆与感知接线
- `ins_simulator`：按 `ChcnavFsdBridge` 行为改造——`/chcnav/odometry`（frame `odom`、child `base_link`、含协方差下限）、`/chcnav/velocity`（`TwistStamped`，frame `base_link`，数值等于 odom.twist）、`/chcnav/gnss_status`（`std_msgs/UInt8`，`data=4`，20 Hz）；不发布任何 TF。
- `ins_simulator.launch.py` 默认值同步为 `/chcnav/odometry`、`frame_id=odom`，并增加 `/chcnav/gnss_status` 话题与 20 Hz 参数。
- `simulator.launch.py`：给 `lidar_detection`、`detection_fusion`、`mission_manager`、`cone_map_builder` 增加参数覆盖（沿用 `WUTA2026_FINAL/tools/run_wuta_sim_validation.py` 已验证组合）。
- 增加 `simulated_stereo_detections`（仅 `use_detection_fusion=true`），传 `track_file`；同一条件下加入相机静态 TF；`use_detection_fusion` 默认 `false`，融合专项传 `true`。这两项从 `fusion_simulator.launch.py` 合并进来，随后删除该文件与 `start_fusion_simulator.sh`。
- `simulation_bridge` 新增 `publish_mission_mode_cmd` 参数（已新增），CAN 模式置 false。
- launch 增加 `record_run_dir`、`map_save_path` 参数，分别传给 `path_generator` 与 `cone_map_builder`。
- 按 3.1 增加相机静态 TF；真值模式 `simulation_bridge` 改用 `odom`。
- 融合改用 `detection_fusion_node_cpp`：原 launch 写的 `detection_fusion_node` 未在包内构建，只有 `_cpp` 存在；现已切到 `_cpp`，`cone_map_builder` remap 到 `/perception/fused/cones`，`assign_colors=false`。
- 赛道颜色：含 `yellow_cones` 的赛道（如 `trackdrive`）一次性转成 `blue→red`、`yellow→blue`；`acceleration`/`skidpad` 已是红/蓝，原样复制。结果写入 `configs/sim/track.yaml`，所有节点统一传这个文件（FINAL 做法），不改各节点加载逻辑。
- `vehicle_model` 只订阅 `/sim/can_control_command`，用 `throttle_brake` 积分速度（复用 `max_accel/max_decel`），转向取 `steer_deg`；删除 `/cg410/odometry` 与 ROS 直连分支。

### P2 can_simulator 严格 VCU
见第 5 节：`simulator.launch.py` 增加 `can_interface_node`（`can.device:=vcan0`、`mode_cache.enabled:=false`、`go_gate.enabled:=false`）；`can_simulator` 发送 DLC 8 的 `0x211/0x501/0x1E4`，接收 `0x210/0x301`；`simulation_bridge` 在 CAN 模式下关闭 `publish_start_command` 与 `publish_mission_mode_cmd`。

### P3 GUI 精简
见第 7 节：删除参数页及其全部参数注入链路。

### P4 验收
见第 8 节。

## 5. can_simulator 规格（严格实车）

### 5.1 通道与进程
- 传输：SocketCAN `vcan0`，Python 标准库 `socket.AF_CAN`（`CAN_RAW`），不引入 `python-can`。
- 接口名固定 `vcan0`：`hil_test` 把 `vcan*` 判为仿真，`zlgcan_bridge` 固定用 `can0` 接真实盒子，两者不能混名。
- 同一总线上只允许 `can_interface` 和 `can_simulator` 两个进程；启动预检只检查接口存在，不检测其它进程，运行中不要额外启动 CAN 程序。
- 创建命令：`sudo modprobe vcan && sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0`。
- `can_interface` 以 `can.device:=vcan0` 启动；仿真不接 ZLG 盒，不复用 `zlgcan_bridge` 的设备层。

### 5.2 报文

协议以 [VCU - 工控机_电机报文 CAN通信协议.md](file:///home/ubuntu22/WUTA/docs/VCU%20-%20工控机_电机报文%20CAN通信协议.md) 为准。仿真 VCU 发出的帧一律标准帧、DLC 8，未用字节补 0；接收侧按 DLC 1~8 兼容（FSD 自己的 `0x301` 只发 DLC 1）。

| 方向 | ID | DLC | 周期 | 内容 |
|---|---|---|---|---|
| VCU→FSD | `0x501` | 8 | 1 Hz | `data[0]` 档位：1 操控性、2 直线加速、3 高速循迹、4 八字、5 EBS、6 车检 |
| VCU→FSD | `0x211` | 8 | 10 Hz | `data[0]` 状态：6 等高压 → 7 自检中 → 8 自检完成 |
| RES→FSD | `0x1E4` | 8 | 事件 | `0x10` 急停、`0x11` 已连接、`0x13` GO |
| FSD→VCU | `0x210` | 8 | 100 ms | 控制帧：Byte1-2 Signal1、Byte3-4 Signal2、Byte5 上线、Byte6 完成 |
| FSD→VCU | `0x301` | 1 | 50 ms | 工控机心跳，Byte1=1 在线、0=自检未通过 |

`0x211` 完整状态表（`data[0]`）：0 静默、1 有人等高压、2 有人等控制器、3 有人等启动、4 有人驾驶、5 有人故障、6 无人等高压、7 无人自检中、8 无人自检完成、10 AS_Driving、11 AS_Finish1、12 AS_Emergency。仿真只主动走 6→7→8，其余状态不伪造。

`0x301` 的 Byte1 在 FSD 里从 0x00 开始，`/system/devices_inspection` 通过后才翻成 0x01。can_simulator 判“工控机在线”只看是否收到帧，不看 Byte1，否则前几秒会误判掉线。

`0x501` 的档位 1（操控性测试）在 [can_interface.cpp](file:///home/ubuntu22/WUTA/WUTA-FSD/ros2_ws/src/system/can_interface/src/can_interface.cpp) 的 `missionModeName` 里映射为空，FSD 会忽略，SIM 不要把它当选项目标。

帧 ID 必须与 [can_interface.yaml](file:///home/ubuntu22/WUTA/WUTA-FSD/ros2_ws/src/system/can_interface/config/can_interface.yaml#L10-L31) 一致；改 ID 只改 yaml 与 SIM 参数，不在代码里写死。

### 5.3 0x210 解码
与 `packControlFrame` 对应，大端：
- `s1 = (data[0]<<8) | data[1]`；`throttle_brake = (s1-32767)/32767`（s1≤32767）或 `/32768`（s1>32767），范围 [-1,1]；0=满制动、32767=0、65535=满驱动。
- `s2 = (data[2]<<8) | data[3]`；`steer_deg = (32767-s2)/32767`（s2≤32767）或 `/32768`（s2>32767）`* max_steer_angle`；正=左，`s2=0` 为满左（+28°），`s2=32767` 为 0°。
- `online = data[4]==1`，`finished = data[5]==1`，`data[6..7]` 忽略。
- 0.5 s 未收到 `0x210` 按实车超时逻辑归零（`throttle_brake=0, steer=0`），`online/finished` 一并置 0。
- 解码结果按 `autoware_msgs/Command` 发 `/sim/can_control_command`：`throttle_brake` 原值、`angle=steer_deg`、`speed=0`；`online=false` 或超时一律按 0 开度。`vehicle_model` 的 CAN 模式只消费这一个话题。

### 5.4 状态机与发车
1. 启动先停 6（无人等高压）；1 s 后进 7（自检中），再过 2 s 进 8（自检完成）；`0x211` 全程 10 Hz，状态切换只改 `data[0]`。
2. can_simulator 的 `go_gate.enabled=true`：必须出现 7→8，之后连续 5 s（`wait_sec`）且 `0x211` 间隔不超过 1 s（`stale_sec`）才放行 GO。仿真启动 `can_interface` 时传 `go_gate.enabled:=false`，只保留 can_simulator 这一层门控，避免两层 5 s 等待在毫秒级上互相错过导致 GO 边沿被丢。
3. `auto_start=true` 时门控满足后发一次 `0x1E4=0x13`；否则等 `/sim/can_res_command`（`std_msgs/UInt8`：16 急停、17 已连接、18 传感器失效、19 GO）。
4. GO 只发一次，不重放；`0x10` 急停锁存，之后不再发 GO，直到进程重启。急停锁存后 can_simulator 在本地强制下发 `throttle_brake=-1`、`angle=0`，车辆按 `max_decel` 停车，不再跟随 `0x210` 的零开度滑行。
5. 收到 `0x501` 前不改变 `0x211` 的无人分支；档位只体现在 `0x501`，`/system/mission_mode_cmd` 由 `can_interface` 解析后发布，`can_simulator` 不重复发。
6. `mode_cache.enabled=false`：仿真没有桥重启恢复场景，避免 `/run/zlgcan_bridge` 旧快照改变档位（启动脚本用参数覆盖，不改 FSD yaml）。
7. 进程退出前发 `0x211` 状态 0（静默）并停发 `0x501`；can_simulator 不再重发 GO。仿真里 `can_interface` 的 go_gate 已关闭，发车保险只在 SIM 层。
8. `0x301` 心跳监控：`can_interface` 心跳首次到达后，若超过 `heartbeat_timeout_sec`（默认 0.5 s）未再收到，can_simulator 按 VCU 逻辑发一次 `0x1E4=0x10` 急停并锁存。`/sim/can_res_command=18` 注入“传感器失效”，等待同一超时后触发该路径，用于验证 FSD 急停链路。

### 5.5 与 zlgcan_bridge 的复用边界
只复用三件事：`AF_CAN` 原始帧收发、按方向+ID 的文本落盘格式、模式快照语义。不复用 ZLG 设备层（`zlg_side.c`、`libusbcan-4e`），仿真没有硬件。

- 报文日志：沿用 `vcu2fsd/0x501.log`、`fsd2vcu/0x210.log` 的分文件格式，写入 `$WUTA_RUN_DIR/can/`。
- 模式快照：只在需要模拟桥重启恢复时才写 `/run/zlgcan_bridge/vcan0.mode`；默认关闭 `mode_cache`，不写。
- 接口名：仿真固定 `vcan0`，不能学桥用 `can0`，否则会被当成真实 VCU 接口。

### 5.6 与 FSD 的接口与冲突

| 风险 | 处理 |
|---|---|
| `simulation_bridge` 与 `can_interface` 同时发 `/system/start_command` | CAN 模式设置 bridge `publish_start_command=false`、`publish_mission_mode_cmd=false`、`publish_emergency=false`；后者已新增 |
| 两个节点同时发 `/system/mission_mode_cmd` | 同上；档位只由 `0x501` 驱动，bridge 的 mode 发布在 CAN 模式关闭 |
| `can_simulator` 现在发 `/localization/velocity`，迁移后可能再发 `/chcnav/velocity` 造成双源 | 速度只由 `ins_simulator` 发（`/chcnav/odometry` 的 twist 直接复用）；CAN 节点不参与 |
| `vehicle_model` 仍直接订阅 `/control/command` | 移除 ROS 直连，只订阅 `/sim/can_control_command` |
| `vcan0` 未创建，`can_interface` 静默降级 | 启动预检失败即退出，并打印创建命令 |
| `0x211` 断流导致 GO 被拒 | `can_simulator` 10 Hz 稳定发送，进程退出时停发 |
| `0x301` 心跳丢失 | `can_simulator` 超时后发 `0x1E4=0x10` 急停并锁存；GUI“传感器失效”注入 18 用于验证 |
| `can_interface` 与 `can_simulator` 各有一层 5 s go_gate，GO 边沿可能早于 FSD 门控打开而被丢 | 仿真启动 `can_interface` 时传 `go_gate.enabled:=false`，只由 can_simulator 门控；GO 仍只发一次 |
| 急停重复发布 | 只有 RES 急停路径发 `/system/emergency`；mission_manager 自检故障仍由它自己发。can_simulator 急停后本地强制 `-1` 开度制动 |

### 5.7 can_interface ↔ can_simulator 一致性对照

以 [can_interface.yaml](file:///home/ubuntu22/WUTA/WUTA-FSD/ros2_ws/src/system/can_interface/config/can_interface.yaml) 与 `packControlFrame` 为准；can_simulator 的参数默认值逐项对齐，不能各写一套。

| 项 | can_interface（FSD 侧） | can_simulator（VCU 侧） | 一致性要求 |
|---|---|---|---|
| CAN 通道 | `can.device`（实车 `can0`） | 固定 `vcan0` | 仿真启动传 `can.device:=vcan0`；同一总线只允许这两个进程 |
| `0x210` 控制 | 发送，DLC 8，100 ms 周期 + 收到 `/control/command` 立即发 | 接收，DLC 1~8 兼容，解码后发 `/sim/can_control_command` | 大端；`data[0..1]=Signal1`、`[2..3]=Signal2`、`[4]=online`、`[5]=finished`、`[6..7]=0` |
| `0x301` 心跳 | 发送，DLC 1，50 ms | 接收，DLC 1~8 兼容 | 判在线只看是否收到帧，不看 Byte1；超过 `heartbeat_timeout_sec` 未收到时发 `0x1E4=0x10` 急停 |
| `0x501` 档位 | 接收，DLC 1~8，变化沿解析 | 发送，DLC 8，1 Hz | `data[0]`：2 acceleration、3 trackdrive、4 skidpad、5 ebs_test、6 inspection；1 不转发 |
| `0x211` 状态 | 接收，DLC 1~8，10 Hz | 发送，DLC 8，10 Hz | `data[0]`：6→7→8；can_simulator 保持 10 Hz |
| `0x1E4` RES | 接收，DLC 1~8，事件 | 发送，DLC 8，事件 | `0x10` 急停、`0x11` 上线、`0x13` GO；FSD 只认变化沿 |
| Signal1 缩放 | `32767 + x*span`，制动 span 32767、驱动 span 32768 | 逆运算 `(s1-32767)/span` | 中心 32767；两侧跨度不同，不能统一按 `/32767` |
| Signal2 缩放 | `32767 - x*span`，左 span 32767、右 span 32768，`x=steer/28` | 逆运算 `(32767-s2)/span*28` | 正=左；s2=0 满左、32767 为 0°；28° 与 controller 一致 |
| 控制超时 | **无**，收到 `/control/command` 后持续发最后值 | 0.5 s 未收到 `0x210` 归零 | 已知差异，见第 10 节 |
| 发车门控 | `go_gate` 默认开，5 s / stale 1 s | `go_gate` 开，5 s / stale 1 s | 仿真只保留 can_simulator 门控；can_interface 传 `go_gate.enabled:=false` |
| 模式缓存 | `mode_cache.enabled` 默认 true | `mode_cache.enabled=false` | 仿真关闭，避免 `/run/zlgcan_bridge` 旧快照 |
| 帧格式 | 标准帧 | 标准帧 | 不使用扩展帧；ID 从 yaml/参数取，不写死 |

### 5.8 可用性检查
- `candump vcan0` 应同时看到 `0x210/0x301` 与 `0x211/0x501/0x1E4`。
- `ros2 topic hz /system/mission_mode_cmd` 应为 1 Hz（can_interface 保活）。
- `ros2 topic echo /system/start_command` 在 GO 后只出现一次 true。
- 断开 `can_simulator` 后，`candump` 中 `0x211/0x501/0x1E4` 停止，`/system/start_command` 不再重复出现；仿真关闭了 FSD 的 go_gate，不再依赖 can_interface 侧超时。
- `can_interface` 必须在 can_simulator 发 GO 前就绪；晚启动或重启会错过一次性 GO，用 `/sim/can_res_command` 补发。
- 按下 GUI“传感器失效”后约 `heartbeat_timeout_sec`（默认 0.5 s），`candump` 应出现一次 `0x1E4=0x10`，`/system/emergency` 变 `true`，mission_manager 进入 EMERGENCY。

## 6. 日志：复用已有落盘

不新增轨迹或锥桶记录节点。轨迹与地图复用 FSD 已有落盘，模块日志复用 ROS 自身的每进程日志：

| 内容 | 现成实现 | SIM 需要做的 |
|---|---|---|
| 规划/实际轨迹 | `path_generator` 的 `record.*`，[path_generator.yaml](file:///home/ubuntu22/WUTA/WUTA-FSD/ros2_ws/src/planning/path_generator/config/path_generator.yaml#L12-L23) | 启动时传 `record.run_dir=$WUTA_RUN_DIR`，保持 `record.enabled=true` |
| 锥桶地图 | `cone_map_builder` 的 `map_save_path`，[cone_map_builder.cpp](file:///home/ubuntu22/WUTA/WUTA-FSD/ros2_ws/src/mapping/cone_map_builder/src/cone_map_builder.cpp#L789-L818) | 传 `map_save_path=$WUTA_RUN_DIR/map/cone_map.yaml` |
| 任务/事件 | 各节点 ROS 日志；格式参考 [log_context.py](file:///home/ubuntu22/WUTA2026_FINAL/fsd_startup/log_context.py#L63-L106) | 只建 `run.json`、`sim_modules/manager.log`、`log/launch.log`，不复制归档/电台逻辑 |
| FSD 模块日志 | ROS 每进程日志 | 设 `ROS_LOG_DIR=$WUTA_RUN_DIR/ros`；启动后把 `<可执行名>_<pid>_<时间戳>.log` 软链到 `fsd_modules/<分类>/<节点>.log`（见 6.4）；不改 launch 的 `output` |
| SIM 模块日志 | ROS 每进程日志 | `manager.log`、`gui.log` 固定放这里；Python 节点日志名为 `python3_<pid>_<时间戳>.log`，不做节点名软链，统一看 `ros/`（见 6.4） |
| ROS 内部日志 | ROS 2 `ROS_LOG_DIR` | 本次运行全部落在 `ros/`，不写 `~/.ros/log` |
| 参数快照 | 本次实际加载的 yaml | 按模块复制到 `configs/sim/` 与 `configs/fsd/<分类>/`；launch 覆盖项记在 `run.json.args` |
| 赛道快照 | 原始 track yaml | 转换后复制到 `configs/sim/track.yaml` |

现有轨迹文件格式（不要再自定义）：
- `trajectory/planned.csv`：`index,phase,lap,x,y,yaw,velocity`
- `trajectory/driven.csv`：`t,x,y,z,yaw,speed,cmd_speed,cmd_angle,cmd_throttle[,speed_stamp,cmd_stamp]`

### 6.1 目录
```
wuta_logs/
  latest -> simulation/trackdrive/20261204_213000
  simulation/
    acceleration/20261204_211500/
    skidpad/20261204_212000/
    trackdrive/20261204_213000/
      run.json
      log/launch.log
      configs/
        sim/
          simulator_defaults.yaml
          track.yaml
          <SIM节点>.yaml
        fsd/
          perception/{lidar_detection.yaml,fusion.yaml}
          localization/{ekf.yaml,localization_manager.yaml}
          mapping/cone_map_builder.yaml
          planning/{boundary_detector.yaml,path_generator.yaml}
          control/controller.yaml
          system/{mission_manager.yaml,can_interface.yaml}
      fsd_modules/
        perception/{lidar_detection_node,detection_fusion_node}.log
        localization/{kiss_icp_node,kiss_odom_sanitizer_node,ekf_node,localization_manager}.log
        mapping/cone_map_builder.log
        planning/{boundary_detector_node,path_generator_node}.log
        control/controller_node.log
        system/{mission_manager_node,can_interface_node}.log
      sim_modules/
        manager.log
        gui.log
        rviz2.log
      ros/<launch时间戳>/launch.log
      ros/<可执行名>_<pid>_<时间戳>.log
      can/vcu2fsd/0x501.log
      can/fsd2vcu/0x210.log
      trajectory/planned.csv
      trajectory/driven.csv
      trajectory/segments/...
      map/cone_map.yaml
```

`simulation/` 下固定三个赛项目录：`acceleration`、`skidpad`、`trackdrive`；`mission_mode` 不在三者内时回退 `trackdrive`。`latest` 指向最近一次运行，不按赛项各建一份。`fsd_modules/` 下的 `<节点>.log` 是 `ros/` 原始文件的软链，ROS 不生成单独的 `.stderr.log`；C++ 节点日志名为 `<可执行名>_<pid>_<时间戳>.log`，Python 节点为 `python3_<pid>_<时间戳>.log`，后者不做节点名软链。未通过 GUI 启动时 `sim_modules/gui.log` 不生成。

### 6.2 脚本行为
- 启动时从 launch 参数 `mission_mode:=` 取赛项（缺省 `trackdrive`），创建 `wuta_logs/simulation/<赛项>/<YYYYmmdd_HHMMSS>`，导出 `WUTA_RUN_DIR`、`ROS_LOG_DIR=$WUTA_RUN_DIR/ros`，更新 `latest` 软链，并输出一行 `WUTA_RUN_DIR=<路径>` 供 GUI 写 `gui.log`。
- 启动后后台扫描 `ROS_LOG_DIR` 根目录，把可识别的 FSD 节点日志软链到 `fsd_modules/<分类>/<节点>.log`；`sim_modules/` 仅链接可执行名 `rviz2`（Python SIM 节点日志统一看 `ros/`）；不改节点 `output`，不复制内容。
- 启动时把本次实际加载的参数按来源复制到 `configs/sim/` 与 `configs/fsd/<分类>/`；SIM 节点共用 `simulator_defaults.yaml` 时不重复复制，有独立 yaml 的按节点名复制；`track.yaml` 复制到 `configs/sim/track.yaml`。
- `run.json` 只保留：`run_id/mode/mission/track/can_device/started_at/ended_at/exit_code/args/git_commit/status`。
- `sim_modules/manager.log` 记录脚本阶段、命令、退出码；`log/launch.log` 汇总 launch 输出；GUI 启动时另写 `sim_modules/gui.log`。
- 退出时写入结束时间与退出码；失败也保留目录；不自动删除历史目录。
- 默认不录 rosbag；需要时手动 `ros2 bag record`。
- 已知限制：`cone_map_builder` 只在闭环时保存地图；未闭环时该文件不存在，不额外加兜底写盘代码。

### 6.3 简洁性约束
- 不新增日志节点，不做每节点日志轮转，不复制 `fsd_startup` 的 manager/radio/archive。
- 启动脚本只做四件事：建目录并设 `ROS_LOG_DIR`、注入两个路径参数、汇总 `log/launch.log`、保存退出信息；`fsd_modules` 的节点日志只用软链，`sim_modules` 只放 `manager.log`/`gui.log`（另可链接 `rviz2`），不复制节点日志；参数快照按 SIM/FSD 各复制一份。

### 6.4 ROS 模块日志

- 落盘方式：设 `ROS_LOG_DIR` 后，ROS 自身为每个进程写平铺的 `<可执行名>_<pid>_<时间戳>.log`（Python 节点为 `python3_<pid>_<时间戳>.log`），launch 另在 `ROS_LOG_DIR/<launch时间戳>/launch.log` 记录 launch 自身输出；启动脚本后台扫描 `ROS_LOG_DIR` 根目录，按可识别名称建立 `fsd_modules/<分类>/<节点>.log` 软链，只做链接，不复制、不二次 tee，不改节点 `output`。
- 分类沿用 FINAL 的 [run_wuta_sim_validation.py](file:///home/ubuntu22/WUTA2026_FINAL/tools/run_wuta_sim_validation.py#L18-L29)：`perception`（`lidar_detection_node`、`detection_fusion_node`）、`localization`（`kiss_icp_node`、`kiss_odom_sanitizer_node`、`ekf_node`、`localization_manager`）、`mapping`（`cone_map_builder`）、`planning`（`boundary_detector_node`、`path_generator_node`）、`control`（`controller_node`）、`system`（`mission_manager_node`、`can_interface_node`）。日志文件名用节点名：`detection_fusion` 的 C++ 节点名是 `detection_fusion_node`，`localization_manager` 的节点名不带 `_node`。
- 不要求子 launch（`vehicle_model`、`can_simulator`、`ins_simulator`、`lidar_simulator`、`localization`）改 `output`：节点日志由 ROS 自身落盘，`output` 只影响终端与 launch 转发；`localization.launch.py` 保持现状。
- SIM 自身进程（`vehicle_model`、`ins_simulator`、`lidar_simulator`、`simulation_bridge`、`simulated_stereo_detections`、`can_simulator`、静态 TF、RViz）的日志在 `ros/` 下以 `python3_*` 或 `static_transform_publisher_*` 命名；`sim_modules/` 只固定 `manager.log`、`gui.log`，RViz 按可执行名 `rviz2` 可链接。
- `ros/` 保留 launch 原始文件，`fsd_modules/` 与 `sim_modules/` 只是入口；删除软链不影响 `ros/` 原始日志。
- 正常跑动只新增环境变量和软链，不新增话题、不加定时器、不改 FSD 节点参数默认值；SIM 节点新增话题与定时器以第 3、5 节为准。

## 7. GUI 精简与 FSD 适配

### 7.1 删除参数页与日志页
- 删除 `wuta_gui/ui/pages/params_page.py` 与 `wuta_gui/ui/pages/log_page.py`。
- [main_window.py](file:///home/ubuntu22/WUTA/wuta_gui/ui/main_window.py)：删除 `ParamsPage`、`LogPage` 导入、实例、`addWidget` 和相关接线；页索引改为构建 0、启动 1，侧栏只保留构建/启动。
- [launch_page.py](file:///home/ubuntu22/WUTA/wuta_gui/ui/pages/launch_page.py)：删除参数文件下拉框、刷新按钮、`params_file` 字段、起点 X/Y/Yaw 输入框与 CAN 勾选。
- [launcher.py](file:///home/ubuntu22/WUTA/wuta_gui/core/launcher.py)：删除 `params_file`、`--params-file`、`--can-mode/--no-can` 与起点参数分支；只保留 `config/*.yaml`，CAN 固定启用。
- [simulator.launch.py](file:///home/ubuntu22/WUTA/WUTA-SIM/simulator_bringup/launch/simulator.launch.py)：不再使用 `WUTA_PARAMS_FILE` 注入；新增 `vehicle_config`/`can_config`/`ins_config`/`lidar_config`/`bringup_config` 五个配置路径参数，由脚本传入合并后的模块 YAML。
- 参数分两层维护：各包 `config/*.yaml` 是独立启动默认值；[simulator_defaults.yaml](file:///home/ubuntu22/WUTA/config/simulator_defaults.yaml) 的 `modules` 段按模块列出全部可调项（含 `channel`、`mission_mode`、`auto_start`、`track_file`、`manual_ready`），`start_simulator.sh` 合并后生成 `<运行目录>/configs/sim/params_*.yaml`。`launch_arguments` 只保留启动编排项（FSD 模式、定位链路、RViz、启动间隔）；脚本从模块值派生 `can_device`、`mission_mode`、`track_file` 等内部 launch 参数。起点由所选赛道 YAML 的 `track.start_pose` 决定。Trackdrive 完成圈数由 FSD [mission_manager.yaml](file:///home/ubuntu22/WUTA/WUTA-FSD/ros2_ws/src/system/mission_manager/config/mission_manager.yaml) 唯一决定，仿真桥只统计真值圈次用于对照。GUI 不写参数文件。

### 7.2 启动页保留的最小选项
- 赛项、赛道、`auto_start`、`launch_rviz`。
- 起点由所选赛道 YAML 的 `track.start_pose` 决定（Skidpad `-15 m`、Acceleration `-0.30 m`、Trackdrive `0 m` 已写在各自文件里），GUI 不显示输入框，也不再有 `start_x: auto` 赛项映射。
- CAN 是唯一控制链路，GUI 不再提供 CAN 开关。
- 保留急停按钮，并新增“传感器失效”按钮（发布 `/sim/can_res_command=18`，模拟 `0x301` 心跳丢失）。
- 启动参数直接映射到 `start_simulator.sh`，不再经过参数页。

### 7.3 编译与启动验收
- 编译：`python3 -m compileall wuta_gui` 无错误。
- 无头 GUI：`QT_QPA_PLATFORM=offscreen python3 -c "from PyQt5.QtWidgets import QApplication; from wuta_gui.ui.main_window import MainWindow; ..."`，2 秒后自动退出，不崩溃。
- 脚本：`bash -n start_simulator.sh` 通过；`./start_simulator.sh --build-only` 通过。
- 10 秒冒烟：`./start_simulator.sh --smoke`，要求无节点崩溃，且 `/localization/pose`、`/perception/lidar/cones`、`/control/command` 有数据；融合专项另用 `--smoke use_detection_fusion:=true` 检查 `/perception/fused/cones`。
- [launcher.py](file:///home/ubuntu22/WUTA/wuta_gui/core/launcher.py) 的 GUI 启动日志写入运行目录的 `sim_modules/gui.log`，不再写根目录 `logs/`：GUI 从 `start_simulator.sh` 输出的 `WUTA_RUN_DIR=` 取目录，取不到就不写 GUI 日志、不影响启动；不用 GUI 启动时该文件不生成。GUI 不提供日志查看页。
- GUI 的构建检查不再要求 `msg_interfaces` overlay，只检查 FSD/SIM install 是否存在。

## 8. 验证清单

1. 构建：不 source 任何外部 overlay，FSD 17 包与 SIM overlay 全部通过。
2. 接口：`ros2 topic list -t` 对照第 3 节；`ros2 run tf2_tools view_frames` 确认 `odom→base_link` 只有一个发布者（正常模式为 EKF，真值模式为 bridge）。
3. 10 秒冒烟：无节点崩溃，关键话题有数据；`run.json`、`sim_modules/manager.log`、`log/launch.log`、`ros/`、`fsd_modules/`、`sim_modules/` 与 `configs/sim|fsd` 均在 `wuta_logs/simulation/<赛项>/<时间戳>/` 下生成。
4. 轨迹：`trajectory/planned.csv`、`driven.csv` 有数据，列顺序与第 6 节一致。
5. 地图：闭环后 `map/cone_map.yaml` 存在且锥桶数量合理。
6. CAN：抓帧确认 `0x210`、`0x301`、`0x501`、`0x211`、`0x1E4` 齐全且 DLC 正确（`0x301` 为 1，其余为 8）；`0x211` 走 6→7→8；GO 只在 5 s 门控后出现一次；`can_interface` 日志显示 `GO gate DISABLED`（或 `ros2 param get /can_interface go_gate.enabled` 为 false）；按 GUI“传感器失效”后出现一次 `0x1E4=0x10`，`/system/emergency=true`。
7. 180 秒循迹：完成一圈，日志目录包含轨迹、地图、参数快照。
8. 日志归档：连续跑两个不同赛项，目录分别落在 `simulation/acceleration` 与 `simulation/trackdrive`，`latest` 指向最后一次；`fsd_modules/` 下能找到 FSD 节点日志，`sim_modules/` 有 `manager.log`，Python SIM 节点日志在 `ros/` 下，`configs/sim`、`configs/fsd` 有参数快照。

## 9. 已知限制与风险

- 真值定位模式只用于排障，正式验证使用 EKF + INS 噪声。
- 融合链路是“模拟相机检测”，没有真实图像，`check_camera` 必须关闭，相机故障检测未被覆盖。
- FSD 已与 `msg_interfaces` 解耦；实车侧 `ChcnavFsdBridge` 必须同步改为发布 `/chcnav/gnss_status`（`UInt8`），否则 `mission_manager` 收不到 GNSS 状态、无法进入 RACE。
- CAN 时序按 100 ms 控制帧模拟，与实车 VCU 的 500 ms 命令超时仍有差异，需要单独台架比对。
- CAN 纵向开度→加速度直接沿用 `vehicle_model` 的 `max_accel=3.0`/`max_decel=7.5`，未按实车标定，闭环增益需台架确认；7.5 用于满足 EBS 10 m 制动和加速赛 20 m 停车。
- CAN 模式 `throttle_brake=0` 按 `a=0` 处理，等效无阻力滑行；实车有滚阻/风阻，低速停车段可能偏乐观。负开度是制动：只在 `v>0` 时减速，`v=0` 截断并保持，不产生倒车加速度（避免起步等待 GO 期间控制器制动把车推成倒车）。`0x210` 超时也按 0 开度，仿真不会自动刹停，台架需确认真实 VCU 的超时策略。
- `cone_map_builder` 未闭环时不落盘地图，属于现有行为，不在本次改动范围内。
- CAN 与 GNSS 心跳不在 FINAL 验证范围：FINAL 不启动 `can_interface`、不发 `/chcnav/gnss_status`，检查项也不断言进入 RACE。这两条只能靠 `candump` 和冒烟单独验证。
- `ins_simulator` 换仓库后必须重新 `submodule sync`，否则旧工作区仍指向旧 URL；换仓本身不带来新功能（已核对内容一致）。
- `/chcnav/gnss_status` 只发 `UInt8=4`，不模拟 CGI 串口过程、卫星数、差分龄期等诊断量（FSD 自 `c236a1a` 起不再读取这些字段）。
- 协议文档要求 `0x301` DLC 8，FSD 实际只发 DLC 1：仿真侧接收按 1~8 兼容，不因 DLC 差异丢帧。
- `fsd_modules/` 的节点日志是 `ros/` 原始文件的软链，`sim_modules/` 只固定 `manager.log`、`gui.log`；Python SIM 节点的日志名为 `python3_<pid>_<时间戳>.log`，在 `ros/` 下直接查看。launch 重启会新建目录，由后台扫描更新软链，不复制日志内容。
- `robot_localization` 必须保持 3.5.4（`8696ee5`）：`ae07e0e` 把它升到 Rolling 3.10.1（`7dfb6aa`）后 Humble 编译失败，且 EKF 变成生命周期节点，原 `localization.launch.py` 不会 configure/activate。不要升级，也不要改其源码。
- GUI 启动日志写入 `sim_modules/gui.log`；不用 GUI 启动时该文件不生成，排障以运行目录为准。
- `can_interface` 对 `/control/command` 没有超时：控制器进程退出后仍按最后一帧持续发 `0x210`，仿真和实车都会保持最后开度。本轮不改 FSD，台架/实车需确认是否加 0.5 s 超时归零。
- 通信延迟瓶颈本轮不优化：lidar 10 Hz、`path_generator` 10 Hz、CAN 接收轮询 20 ms 都保持不变；建议值见第 10 节。
- CAN ID、缩放和周期由 `can_interface.yaml` 与 `can_simulator` 参数各自维护，存在漂移风险；5.7 节是唯一对照基准，改一处必须同步另一处。
- can_simulator 只发一次 GO；若 `can_interface` 晚启动或重启，会错过这次边沿，需要用 `/sim/can_res_command` 手动补发。
- 按第 11 节删除实车入口后，`fusion_hardware.launch.py`、`field_tuning.yaml` 等硬件资产暂时没有调用方；恢复实车能力需从 git 历史取回脚本，并同步恢复文档。

## 10. 通信延迟与可优化链路

以下为静态分析，未加时间戳实测；数值按当前配置的周期和轮询上限估算。

| 链路 | 当前节奏 | 延迟构成 | 可优化项（本轮不改） |
|---|---|---|---|
| 控制：`controller` → `can_interface` → `0x210` → `can_simulator` → `/sim/can_control_command` → `vehicle_model` | controller 50 Hz；`vehicle_model` 50 Hz；`0x210` 收到 `/control/command` 立即发，100 ms 只是保活 | 约 20 ms 控制周期 + CAN 接收轮询（`can_interface` 20 ms，can_simulator 计划 20 ms）+ 20 ms 仿真步长，正常 <50 ms | 两处轮询降到 5 ms；`/sim/can_control_command` 改 best-effort depth 1 |
| 感知：`lidar` → `lidar_detection` → `detection_fusion` → `cone_map_builder` → `path_generator` → `controller` | lidar 10 Hz；`simulated_stereo_detections` 20 Hz；`path_generator` 10 Hz；controller 50 Hz | 100 ms 雷达帧 + 100 ms 路径发布，最坏约 200~300 ms（不含算法耗时） | lidar 提到 20 Hz、`path_generator` 发布提到 20 Hz；CPU 占用会增加 |
| 定位：`kiss_icp` + INS → EKF → `localization_manager` → `controller` | EKF 50 Hz；controller 50 Hz | 与控制同频，无明显额外排队 | 保持 |
| 状态/GO：`0x211` 10 Hz → `can_interface` 轮询 → GO `0x1E4` | 10 Hz / 20 ms 轮询 | GO 最多多等一个轮询周期；`go_gate` 的 5 s 是策略等待，不是通信延迟 | 轮询降到 5 ms |
| ROS QoS | 默认 reliable depth 10 | 高负载时可能排队旧帧，表现为控制/感知滞后 | 高频传感器和执行话题改 SensorDataQoS / best-effort depth 1；需改代码 |

补充：

- `0x210` 的 100 ms 周期不是控制延迟：`sendControlFrame()` 在 `/control/command` 回调里立即发送，100 ms 定时器只保证总线保活。
- `can_interface` 的接收轮询是 `can.poll_interval_sec=0.02`；can_simulator 应使用阻塞读或 ≤5 ms 轮询，避免 `0x210` 在队列里排队。本轮只记录，不改参数。
- 实测建议：`ros2 topic hz` 看频率，`ros2 topic delay`（有 header 的话题）看端到端延迟，`candump -ta vcan0` 看 CAN 侧时间差。
- 控制器的 0.5 s 超时只覆盖位姿/速度输入；控制器进程整体退出时无人兜底，见第 9 节。

## 11. 硬件内容清理（纯仿真阶段）

当前感知全部为仿真，没有实车传感器接入。原则：只保留仿真运行必需内容；FSD 业务代码、`camera_detection` 包、`detection_fusion` 实现不动。删除只涉及主仓入口、文档和离线训练工具。

### 11.1 根目录

| 操作 | 文件 | 说明 |
|---|---|---|
| 删除 | `start_hardware_fusion.sh` | ZED/M1 + YOLO 实车入口，仿真不可用 |
| 删除 | `view_yolo_image.sh` | 只用于实车图像话题；仿真不产生图像 |
| 删除 | `train_1280x760.py` | 离线训练真实 YOLO，与仿真无关 |
| 删除 | `start_fusion_simulator.sh` | 相机节点与 TF 合并进 `simulator.launch.py` 后无独立入口 |
| 修改 | `start_simulator.sh` | 删除 `--hardware` 解析、`USE_HARDWARE` 分支和 usage 行；其余参数不变 |

注意：`start_simulator.sh` 对 `build_ws.sh` 的依赖已在 P0 删除，本次清理只处理 `--hardware` 入口。

### 11.2 融合入口合并

把 `fusion_simulator.launch.py` 的两项移入 `simulator.launch.py`，均以 `use_detection_fusion=true` 为条件：

1. `simulated_stereo_detections` 节点（传 `track_file`）；
2. `base_link→sim_camera_left_optical_frame` 静态 TF（xyz `0 0 0.5`，quat `-0.5 0.5 -0.5 0.5`）。

随后删除：

- `WUTA-SIM/simulator_bringup/launch/fusion_simulator.launch.py`
- `start_fusion_simulator.sh`
- `WUTA-SIM/simulator_bringup/rviz/fusion_simulator.rviz`（确认无其他引用后）

融合专项命令为 `./start_simulator.sh use_detection_fusion:=true`。默认按第 1 节为 `false`，轻量回归不传该参数即可。

删除 launch/RViz 文件后，旧构建目录会保留安装文件清单并导致 `colcon` 复制失败。升级时先删除
`WUTA-SIM/build/simulator_bringup`，以及 `WUTA-SIM/install/simulator_bringup/share/simulator_bringup/`
下的 `fusion_simulator.*` 残留（或直接用 `--clean`）。

### 11.3 模型训练工具

删除根目录 `train_1280x760.py`，以及 `tools/` 下只服务于模型构建/诊断的脚本：

`build_yolo_tensorrt.sh`、`build_yolov8s_int8.py`、`build_lwdetr_engine.py`、`export_lwdetr_onnx.py`、`profile_lwdetr_layers.py`、`inspect_lwdetr_engine.py`、`inspect_yolo_gpu.py`。

保留 `tools/wuta_process_manager.sh`（启动脚本依赖）；本条只删模型训练/构建脚本，`tools/` 其余内容本轮不动。

### 11.4 文档

删除：

- `docs/HARDWARE_FUSION.md`
- `docs/LATE_FUSION.md`
- `docs/INDUSTRIAL_PC_HANDOFF.md`

清理引用（只删失效章节与命令，不重写正文）：`README.md`、`docs/DEVELOPMENT.md`、`docs/DEPLOYMENT.md`、`docs/ARCHITECTURE.md`、`docs/ROS_INTERFACE.md`、`docs/DESIGN.md`、`docs/CONE_COLORS.md`、`WUTA-SIM/simulator_bringup/README.md`。

- 所有 `./start_hardware_fusion.sh ...`、`./start_fusion_simulator.sh ...`、`bash view_yolo_image.sh` 命令删除，或替换为 `./start_simulator.sh`。
- `LATE_FUSION.md` 的链接删除；融合接口描述若仍需保留，收敛到 `docs/ROS_INTERFACE.md` 的简短小节。
- `HARDWARE_FUSION.md` 的历史现场记录不再保留。
- 同步清理 WUTA-SIM 主仓文档中的旧入口与旧话题：`WUTA-SIM/simulator_bringup/README.md`、`WUTA-SIM/simulator_bringup/docs/development.md`；`ins_simulator` 为子模块文档，本轮不动。
- `docs/ROS_INTERFACE.md` 补记 `/chcnav/odometry`、`/chcnav/velocity`、`/chcnav/gnss_status`、`/sim/can_control_command`、`/sim/can_res_command`、CAN 模式的话题来源与 TF 变化。
- 同步清理 FSD 子模块内文档/注释中的失效入口：`perception/config/README.md`、`perception/config/field_tuning.yaml`、`camera_detection`、`detection_fusion`、`cone_map_builder` 的 README；不改 FSD 业务代码。本轮暂缓，留作后续子模块提交。

### 11.5 保留项与理由

- FSD 子模块代码与 `camera_detection` 包：`detection_fusion/package.xml` 有 `exec_depend`，删除会破坏构建边界。
- `detection_fusion` 的 `fusion_hardware.launch.py`、`fusion_modules_hardware.launch.py`、`hardware*.rviz`、`zed_hardware.yaml`、`rsm1_hardware.yaml`、`field_tuning.yaml`：本轮按“根脚本+硬件文档”范围不动，会成为无入口文件；若确定长期不做实车，再单独清理。
- `simulated_stereo_detections`、`detection_fusion`、相机静态 TF：保留，供融合专项。

### 11.6 验收

1. `bash -n start_simulator.sh` 通过，`--help` 不再出现 `--hardware`。
2. `grep -rn "start_hardware_fusion\|start_fusion_simulator\|view_yolo_image\|train_1280x760" .` 不得命中可执行脚本与主文档（本文件除外）。
3. `./start_simulator.sh --build-only` 通过。
4. `./start_simulator.sh --skip-build use_detection_fusion:=true` 启动后 `/perception/camera/cones`、`/perception/fused/cones` 有数据，TF 树含 `sim_camera_left_optical_frame`。
5. 默认启动（不传融合参数）行为不变，`/control/command` 有数据。

2026-12-05 执行结果：

- 构建与脚本：`python3 -m compileall wuta_gui`、`bash -n start_simulator.sh`、
  `./start_simulator.sh --build-only`（FSD 17 包 + SIM 5 包）、无头 GUI（3 页）均通过。
- 默认冒烟：`./start_simulator.sh --skip-build --smoke` 通过，
  `/localization/pose`、`/perception/lidar/cones`、`/control/command` 有数据；
  `run.json`、`fsd_modules/`、`sim_modules/`、`configs/` 均生成，`sim_modules/` 仅
  `manager.log`。
- 融合专项：`--smoke use_detection_fusion:=true` 通过，
  `/perception/camera/cones`、`/perception/fused/cones` 有数据；`static_transform_publisher`
  日志确认发布 `base_link -> sim_camera_left_optical_frame`。
- CAN：`vcan0` 下抓帧确认 `0x210` DLC 8、`0x301` DLC 1、`0x501` DLC 8（1 Hz）、
  `0x211` DLC 8（10 Hz），`0x1E4` GO 在启动后 8.77 s 只发一次；
  `/system/start_command=true`；`can_interface` 日志显示 `CAN interface opened on 'vcan0'`、
  `GO gate DISABLED`、`7->8` 后等待 5.0 s。
- 日志归档：`acceleration` 与 `trackdrive` 各跑一次后目录分别落在
  `simulation/acceleration/<时间戳>`、`simulation/trackdrive/<时间戳>`，`latest` 指向最后一次；
  赛道转换核对：`acceleration` 保持红/蓝各 14，`trackdrive` 由蓝/黄各 191 转为红/蓝各 191。
- GUI 日志：`Launcher` 启动后写入 `<运行目录>/sim_modules/gui.log`。
- 倒车修复：CAN 模式起步等待 GO 时控制器会输出制动；`vehicle_model` 改为只在 `v>0`
  时减速、`v=0` 截断。复测 20 s：`min_x=-0.07 m`、最终 `x=10.3 m`、`max_speed=1.43 m/s`，
  未再反跑。
- 传感器失效：向 `/sim/can_res_command` 注入 `18` 后约 0.5 s，`0x1E4=0x10` 出现一次，
  `mission_manager` 进入 EMERGENCY（`state=7`）；can_simulator 本地强制 `-1` 开度，
  实测车辆由 `1.39 m/s` 降到 `0.01 m/s` 停车。
- 10 秒冒烟只验证接口与落盘骨架；`planned.csv` 仅表头、`map/` 为空属预期，需完整一圈后才有数据。
