# SIM 适配工作

本文只记录“让 WUTA-SIM 对齐当前 WUTA-FSD”的实施口径，不展开 FSD 模块原理。原则：优先改 launch 参数与 SIM 侧适配，不改 FSD 业务逻辑；能复用就不新写。

## 1. 已确认决策

| 项 | 决策 |
|---|---|
| 感知链路 | 一期直接做完整融合：`lidar_detection + simulated_stereo_detections + detection_fusion + cone_map_builder` |
| GNSS 心跳 | 在 `ins_simulator` 内发布 `/chcnav/devpvt`（`Hcinspvatzcb`，`stat[1]=4`），不改 `mission_manager` 安全逻辑 |
| CAN | `can_simulator` 改为严格 VCU 模拟器，走 `vcan0`，与 `can_interface` 对接收发 |
| 档位/发车 | 严格走 CAN：`can_simulator` 发 `0x501` 档位帧和 `0x1E4` GO；`simulation_bridge` 停发 start/mode |
| 日志 | 复用 FSD 已有落盘：`path_generator` 轨迹、`cone_map_builder` 地图；启动脚本只建运行目录和 `run.json` |
| GUI | 删除参数页，只保留构建/启动/日志三页；参数只改 `config/*.yaml` |
| 验收 | `compileall` 通过 + `--build-only` 通过 + 10 秒无头冒烟通过 |
| 消息依赖 | 复用 `WUTA2026_FINAL/WUTA-FSD/ros2_ws/install`（含 `msg_interfaces`）；稳定后迁入主仓单独构建 |
| INS 行为参考 | `humble-chcnav-cgi_ros2pkg` 的 `ChcnavFsdBridge`：`/chcnav/devpvt` → `/chcnav/odometry` + `/chcnav/velocity`，不发布 TF |
| CAN 参考 | `zlgcan_bridge` 的 SocketCAN 收发骨架 + `docs/VCU - 工控机_电机报文 CAN通信协议.md` |
| 默认链路 | 默认 CAN；只有显式 `--no-can` 才走 ROS 直连，`vcan0` 缺失时启动直接失败 |
| 纵向执行 | `vehicle_model` 用 CAN 解出的 `throttle_brake` 积分车速，复用现有 `max_accel=3.0`、`max_decel=5.0` |
| devpvt 字段 | 最小必要：`stat[1]=4`、姿态、速度、协方差、当前 stamp；其余置零 |
| 旧话题 | 删除 `/cg410/odometry` 和 `/localization/velocity`，只保留 `/chcnav/*` |

## 2. 当前阻塞

1. **启动脚本直接失败**：[start_simulator.sh](file:///home/ubuntu22/WUTA/start_simulator.sh#L244-L248) 强制检查 `WUTA-FSD/ros2_ws/build_ws.sh`，当前工作区已无该文件；检查发生在 `--skip-build` 之前，GUI 也无法绕开。改为直接 `colcon build`。
2. **`mission_manager` 依赖缺失**：它依赖 `msg_interfaces`（消息 `Hcinspvatzcb`），WUTA 仓库内没有该包；`humble-chcnav-cgi_ros2pkg` 下也没有 `install/`。可用的是 `WUTA2026_FINAL/WUTA-FSD/ros2_ws/install/setup.bash`（已构建，含该包）。长期做法是把 `humble-chcnav-cgi_ros2pkg/src/msg_interfaces` 复制到主仓固定位置单独编译，避免依赖 FINAL 路径。
3. **GNSS 门控挡住发车**：[mission_manager.cpp](file:///home/ubuntu22/WUTA/WUTA-FSD/ros2_ws/src/system/mission_manager/src/mission_manager.cpp#L135-L147) 要求 `/chcnav/devpvt` 的 `stat[1]==4`。SIM 目前不发布该心跳，除车检外的赛项会停在 READY，无法进入 RACE。

## 3. 接口契约

| 链路 | FSD 期望 | SIM 现状 | 改动 |
|---|---|---|---|
| INS 位姿 | `/chcnav/odometry`，`frame_id=odom`、`child_frame_id=base_link` | `/cg410/odometry`，frame `map` [ins_simulator.py](file:///home/ubuntu22/WUTA/WUTA-SIM/ins_simulator/ins_simulator/ins_simulator.py#L33-L36) | 默认值改 `/chcnav/odometry`、`frame_id=odom`；删除 `/cg410/odometry` |
| INS 心跳 | `/chcnav/devpvt`（`Hcinspvatzcb`），`stat[1]=4` | 无 | `ins_simulator` 新增：`stat[1]=4`、`header.stamp` 用当前时间、yaw/speed 填真值 |
| 车速 | `/chcnav/velocity`（`TwistStamped`，frame `base_link`），数值等于 odometry 的 twist | `/localization/velocity` [can_simulator.py](file:///home/ubuntu22/WUTA/WUTA-SIM/can_simulator/src/can_simulator/can_simulator/can_simulator.py#L31-L41) | 移到 `ins_simulator` 发布；删除 `/localization/velocity`，CAN 节点不再发速度 |
| INS 协方差 | 位置/角度/速度方差必须大于 0，EKF 用马氏门限，0 会让门限失效 | 已有 `_fill_covariance` [ins_simulator.py](file:///home/ubuntu22/WUTA/WUTA-SIM/ins_simulator/ins_simulator/ins_simulator.py#L143-L169) | 加下限：位置 ≥1e-6、角度 ≥1e-8、速度 ≥2.5e-3；噪声参数设 0 时也不能为 0 |
| 雷达检测 | `input_topic=/rslidar_points` | 点云 `/hesai/pandar`，launch 未覆盖 | 覆盖 `input_topic=/hesai/pandar`，并沿用 FINAL 调参：`use_ransac=false`、`ground_z_threshold=-0.95`、`voxel_leaf_size=0.1`、`voxel_before_ground=false` |
| 融合 | `pointcloud_topic=/rslidar_points`、`fixed_frame=odom` | 只用默认 yaml | 覆盖 `pointcloud_topic=/hesai/pandar`、`guided_clustering=false`、`fuse_positions=false`、`publish_unmatched_lidar=false`、`min_color_probability=0.6` |
| 任务机 | `lidar_topic=/rslidar_points`、`check_camera=true` | 无相机图像 | 覆盖 `lidar_topic=/hesai/pandar`、`check_camera=false` |
| 相机 TF | `base_link→sim_camera_left_optical_frame` | 只有 `base_link→lidar` | 增加静态 TF（见 3.1） |
| 车辆几何 | 1.614 m / 28° [controller.yaml](file:///home/ubuntu22/WUTA/WUTA-FSD/ros2_ws/src/control/controller/config/controller.yaml#L6-L7) | 1.53 m / 25° [simulator_defaults.yaml](file:///home/ubuntu22/WUTA/config/simulator_defaults.yaml) | 统一为 controller 值 |
| 控制语义 | 控制器输出 `throttle_brake` PID 开度 | `vehicle_model` 直接用 `Command.speed` [vehicle_model.py](file:///home/ubuntu22/WUTA/WUTA-SIM/vehicle_model/src/vehicle_model/vehicle_model/vehicle_model.py#L121-L150) | 增加 `command_source=can`：读 `/sim/actuation`，`a = throttle_brake>=0 ? throttle_brake*max_accel : throttle_brake*max_decel`，复用现有 3.0/5.0 |
| 赛道颜色 | 左红右蓝 | `trackdrive` 左蓝右黄 | 启动时一次性转成 `configs/track.yaml`，所有节点共用 |
| 默认赛道 | `trackdrive.yaml` 存在 | 配置默认 `track6`，不存在 | 改为 `trackdrive` |

### 3.1 坐标系与 TF 约定

结论：可以对齐，无左右/正负翻转。只改 SIM 侧 5 处，不改 FSD 代码。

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
6. **角度单位**：`start_yaw` 是弧度，GUI/配置不得填角度；`start_x/start_y` 为米。
7. **雷达 frame 名保持 `lidar`**：只通过参数覆盖 `lidar_detection input_topic`、fusion `pointcloud_topic`、mission `lidar_topic` 三处，不在代码里写死 `/rslidar_points`。

验证：`ros2 run tf2_tools view_frames` 应只有一棵树 `map→odom→base_link→{lidar, sim_camera_left_optical_frame}`，`odom→base_link` 只有一个发布者。

来源：第 1、2、4、6、7 条与 [run_wuta_sim_validation.py](file:///home/ubuntu22/WUTA2026_FINAL/tools/run_wuta_sim_validation.py#L86-L103) 的已验证组合一致（`frame_id=odom`、相机 TF 值、`map→odom` 恒等、三处话题覆盖、赛道颜色转换均逐行对应）。第 3 条 FINAL 未启用真值定位（`publish_truth_localization=False`），是推论；CAN 与 `/chcnav/devpvt` 也不在 FINAL 验证范围内（脚本不启动 `can_interface`、不发心跳），需冒烟单独确认。

## 4. 实施顺序

### P0 构建与启动
- `start_simulator.sh`：删除 `build_ws.sh` 依赖，改为构建 FSD 全部 16 包；保留 `--clean/--lightweight/--build-only`；构建前 source `msg_interfaces` overlay。
- 新增 `--can-mode`（默认开）、`--no-can`（旁路 can_interface）、`--can-device`（默认 `vcan0`）、`--smoke`（10 秒无头自检）。
- 启动前预检：`ip link show vcan0`、FSD/SIM install、`msg_interfaces` 可用；失败时给出单行修复命令。
- 每次启动创建运行目录，并把 `record.run_dir`、`map_save_path` 指向该目录（见第 6 节）。

### P1 定位、车辆与感知接线
- `ins_simulator`：按 `ChcnavFsdBridge` 行为改造——`/chcnav/odometry`（frame `odom`、child `base_link`、含协方差下限）、`/chcnav/velocity`（`TwistStamped`，frame `base_link`，数值等于 odom.twist）、`/chcnav/devpvt`（`stat[1]=4`，20 Hz）；不发布任何 TF。
- `simulator.launch.py`：给 `lidar_detection`、`detection_fusion`、`mission_manager`、`cone_map_builder` 增加参数覆盖（沿用 `WUTA2026_FINAL/tools/run_wuta_sim_validation.py` 已验证组合）。
- 按 3.1 增加相机静态 TF；真值模式 `simulation_bridge` 改用 `odom`。
- 融合改用 `detection_fusion_node_cpp`：当前 launch 写的 `detection_fusion_node` 未在包内构建，只有 `_cpp` 存在；`cone_map_builder` remap 到 `/perception/fused/cones`，`assign_colors=false`。
- 赛道颜色：启动时一次性转成 `blue→red`、`yellow→blue`，写入 `configs/track.yaml`，所有节点统一传这个文件（FINAL 做法），不改各节点加载逻辑。
- `vehicle_model` 增加 `command_source:=ros|can`；`can` 时只订阅 `/sim/actuation`，用 `throttle_brake` 积分速度（复用 `max_accel/max_decel`），转向取 `steer_deg`；删除 `/cg410/odometry`。

### P2 can_simulator 严格 VCU
见第 5 节：发送 DLC 8 的 `0x211/0x501/0x1E4`，接收 `0x210/0x301`；`simulation_bridge` 在 CAN 模式下关闭 start/mode 发布。

### P3 GUI 精简
见第 7 节：删除参数页及其全部参数注入链路。

### P4 验收
见第 8 节。

## 5. can_simulator 规格（严格实车）

### 5.1 通道与进程
- 传输：SocketCAN `vcan0`，Python 标准库 `socket.AF_CAN`（`CAN_RAW`），不引入 `python-can`。
- 接口名固定 `vcan0`：`hil_test` 把 `vcan*` 判为仿真，`zlgcan_bridge` 固定用 `can0` 接真实盒子，两者不能混名。
- 同一总线上只允许 `can_interface` 和 `can_simulator` 两个进程；预检发现其它进程占用 `vcan0` 直接退出。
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
- `s2 = (data[2]<<8) | data[3]`；`steer_deg = (32767-s2)/32767`（s2≤32767）或 `/32768`（s2>32767）`* max_steer_angle`，正=左，0=满左。
- `online = data[4]==1`，`finished = data[5]==1`，`data[6..7]` 忽略。
- 0.5 s 未收到 `0x210` 按实车超时逻辑归零（`throttle_brake=0, steer=0`），`online/finished` 一并置 0。
- 解码结果按 `autoware_msgs/Command` 发 `/sim/actuation`：`throttle_brake` 原值、`angle=steer_deg`、`speed=0`；`online=false` 或超时一律按 0 开度。`vehicle_model` 的 CAN 模式只消费这一个话题。

### 5.4 状态机与发车
1. 启动先停 6（无人等高压）；1 s 后进 7（自检中），再过 2 s 进 8（自检完成），从 7→8 起保持 10 Hz。
2. `go_gate.enabled=true`：必须出现 7→8，之后连续 5 s（`wait_sec`）且 `0x211` 间隔不超过 1 s（`stale_sec`）才放行 GO。
3. `auto_start=true` 时门控满足后发一次 `0x1E4=0x13`；否则等 `/sim/res_command`（`std_msgs/UInt8`：16 急停、17 已连接、19 GO）。
4. GO 只发一次，不重放；`0x10` 急停锁存，之后不再发 GO，直到进程重启。
5. 收到 `0x501` 前不改变 `0x211` 的无人分支；档位只体现在 `0x501`，`/system/mission_mode_cmd` 由 `can_interface` 解析后发布，`can_simulator` 不重复发。
6. `mode_cache.enabled=false`：仿真没有桥重启恢复场景，避免 `/run/zlgcan_bridge` 旧快照改变档位（启动脚本用参数覆盖，不改 FSD yaml）。
7. 进程退出前发 `0x211` 状态 0（静默）并停发 `0x501`，FSD 侧 GO 随 stale 关闭。

### 5.5 与 zlgcan_bridge 的复用边界
只复用三件事：`AF_CAN` 原始帧收发、按方向+ID 的文本落盘格式、模式快照语义。不复用 ZLG 设备层（`zlg_side.c`、`libusbcan-4e`），仿真没有硬件。

- 报文日志：沿用 `vcu2fsd/0x501.log`、`fsd2vcu/0x210.log` 的分文件格式，写入 `$WUTA_RUN_DIR/can/`。
- 模式快照：只在需要模拟桥重启恢复时才写 `/run/zlgcan_bridge/vcan0.mode`；默认关闭 `mode_cache`，不写。
- 接口名：仿真固定 `vcan0`，不能学桥用 `can0`，否则会被当成真实 VCU 接口。

### 5.6 与 FSD 的接口与冲突

| 风险 | 处理 |
|---|---|
| `simulation_bridge` 与 `can_interface` 同时发 `/system/start_command` | CAN 模式设置 bridge `publish_start_command=false`、`publish_mission_mode_cmd=false` |
| 两个节点同时发 `/system/mission_mode_cmd` | 同上；档位只由 `0x501` 驱动 |
| `can_simulator` 现在发 `/localization/velocity`，迁移后可能再发 `/chcnav/velocity` 造成双源 | 速度只由 `ins_simulator` 发（`/chcnav/odometry` 的 twist 直接复用）；CAN 节点不参与 |
| `vehicle_model` 仍直接订阅 `/control/command` | 增加 `command_source`，CAN 模式只订阅 `/sim/actuation` |
| `vcan0` 未创建，`can_interface` 静默降级 | 启动预检失败即退出，并打印创建命令 |
| `0x211` 断流导致 GO 被拒 | `can_simulator` 10 Hz 稳定发送，进程退出时停发 |
| 急停重复发布 | 只有 RES 急停路径发 `/system/emergency`；mission_manager 自检故障仍由它自己发 |

### 5.7 可用性检查
- `candump vcan0` 应同时看到 `0x210/0x301` 与 `0x211/0x501/0x1E4`。
- `ros2 topic hz /system/mission_mode_cmd` 应为 1 Hz（can_interface 保活）。
- `ros2 topic echo /system/start_command` 在 GO 后只出现一次 true。
- 断开 `can_simulator` 后，`can_interface` 应超时且不再保持 GO。

## 6. 日志：复用已有落盘

不新增轨迹或锥桶记录节点。FSD 已经有两处现成落盘：

| 内容 | 现成实现 | SIM 需要做的 |
|---|---|---|
| 规划/实际轨迹 | `path_generator` 的 `record.*`，[path_generator.yaml](file:///home/ubuntu22/WUTA/WUTA-FSD/ros2_ws/src/planning/path_generator/config/path_generator.yaml#L12-L23) | 启动时传 `record.run_dir=$WUTA_RUN_DIR`，保持 `record.enabled=true` |
| 锥桶地图 | `cone_map_builder` 的 `map_save_path`，[cone_map_builder.cpp](file:///home/ubuntu22/WUTA/WUTA-FSD/ros2_ws/src/mapping/cone_map_builder/src/cone_map_builder.cpp#L789-L818) | 传 `map_save_path=$WUTA_RUN_DIR/map/cone_map.yaml` |
| 任务/事件 | 各节点 ROS 日志；格式参考 [log_context.py](file:///home/ubuntu22/WUTA2026_FINAL/fsd_startup/log_context.py#L63-L106) | 只建 `run.json` 和 `manager.log`，不复制归档/电台逻辑 |
| 赛道快照 | 原始 track yaml | 启动时复制到 `configs/track.yaml` |

现有轨迹文件格式（不要再自定义）：
- `trajectory/planned.csv`：`index,phase,lap,x,y,yaw,velocity`
- `trajectory/driven.csv`：`t,x,y,z,yaw,speed,cmd_speed,cmd_angle,cmd_throttle[,speed_stamp,cmd_stamp]`

### 6.1 目录
```
wuta_logs/
  latest -> simulation/20261204_213000
  simulation/20261204_213000/
    run.json
    manager.log
    log/launch.log
    configs/simulator_defaults.yaml
    configs/track.yaml
    trajectory/planned.csv
    trajectory/driven.csv
    trajectory/segments/...
    map/cone_map.yaml
```

### 6.2 脚本行为
- 启动时创建唯一目录（`YYYYmmdd_HHMMSS`），导出 `WUTA_RUN_DIR`，更新 `latest` 软链。
- `run.json` 只保留：`run_id/mode/mission/track/can_device/started_at/ended_at/exit_code/args/git_commit/status`。
- `manager.log` 记录脚本阶段、命令、退出码；`log/launch.log` 汇总 launch 输出。
- 退出时写入结束时间与退出码；失败也保留目录；不自动删除历史目录。
- 默认不录 rosbag；需要时用 `--rosbag` 单独追加。
- 已知限制：`cone_map_builder` 只在闭环时保存地图；未闭环时该文件不存在，不额外加兜底写盘代码。

### 6.3 简洁性约束
- 不新增日志节点，不做每节点日志轮转，不复制 `fsd_startup` 的 manager/radio/archive。
- 启动脚本只做三件事：建目录、注入两个路径参数、保存退出信息。

## 7. GUI 精简与 FSD 适配

### 7.1 删除参数页
- 删除 `wuta_gui/ui/pages/params_page.py`。
- [main_window.py](file:///home/ubuntu22/WUTA/wuta_gui/ui/main_window.py#L19-L21)：删除 `ParamsPage` 导入、实例、`addWidget` 和 `feedback` 接线；页索引改为构建 0、启动 1、日志 2。
- [launch_page.py](file:///home/ubuntu22/WUTA/wuta_gui/ui/pages/launch_page.py#L194-L194)：删除参数文件下拉框、刷新按钮和 `params_file` 字段。
- [launcher.py](file:///home/ubuntu22/WUTA/wuta_gui/core/launcher.py#L95-L118)：删除 `params_file` 与 `--params-file` 分支；只保留 `config/*.yaml`。
- 参数统一在 `config/simulator_defaults.yaml` 和各包 yaml 修改，GUI 不再写参数文件。

### 7.2 启动页保留的最小选项
- 赛项、赛道、`start_x/start_y/start_yaw`、`auto_start`、`launch_rviz`、CAN 模式。
- 启动参数直接映射到 `start_simulator.sh`，不再经过参数页。

### 7.3 编译与启动验收
- 编译：`python3 -m compileall wuta_gui` 无错误。
- 无头 GUI：`QT_QPA_PLATFORM=offscreen python3 -c "from PyQt5.QtWidgets import QApplication; from wuta_gui.ui.main_window import MainWindow; ..."`，2 秒后自动退出，不崩溃。
- 脚本：`bash -n start_simulator.sh` 通过；`./start_simulator.sh --build-only` 通过。
- 10 秒冒烟：`./start_simulator.sh --smoke`，要求无节点崩溃，且 `/localization/pose`、`/perception/fused/cones`、`/control/command` 有数据。
- GUI 的构建检查同步加入 `msg_interfaces` overlay，避免“已编译但起不来”。

## 8. 验证清单

1. 构建：`msg_interfaces` overlay source 后，FSD 16 包与 SIM overlay 全部通过。
2. 接口：`ros2 topic list -t` 对照第 3 节；`ros2 run tf2_tools view_frames` 确认 `odom→base_link` 只有 EKF 发布。
3. 10 秒冒烟：无节点崩溃，关键话题有数据，`run.json` 与 `log/launch.log` 已生成。
4. 轨迹：`trajectory/planned.csv`、`driven.csv` 有数据，列顺序与第 6 节一致。
5. 地图：闭环后 `map/cone_map.yaml` 存在且锥桶数量合理。
6. CAN：`candump vcan0` 帧齐全且仿真发出的 DLC 为 8；`0x211` 走 6→7→8；GO 只在门控后出现一次，`0x211` 断流时 GO 关闭。
7. 180 秒循迹：完成一圈，日志目录包含轨迹、地图、参数快照。

## 9. 已知限制与风险

- 真值定位模式只用于排障，正式验证使用 EKF + INS 噪声。
- 融合链路是“模拟相机检测”，没有真实图像，`check_camera` 必须关闭，相机故障检测未被覆盖。
- `msg_interfaces` 依赖 `WUTA2026_FINAL` 的已编译 overlay，路径变更会破坏构建；后续应纳入 WUTA 工作区。
- CAN 时序按 100 ms 控制帧模拟，与实车 VCU 的 500 ms 命令超时仍有差异，需要单独台架比对。
- CAN 纵向开度→加速度直接沿用 `vehicle_model` 的 `max_accel=3.0`/`max_decel=5.0`，未按实车标定，闭环增益需台架确认。
- `cone_map_builder` 未闭环时不落盘地图，属于现有行为，不在本次改动范围内。
- CAN 与 GNSS 心跳不在 FINAL 验证范围：FINAL 不启动 `can_interface`、不发 `/chcnav/devpvt`，检查项也不断言进入 RACE。这两条只能靠 `candump` 和冒烟单独验证。
- `ins_simulator` 换仓库后必须重新 `submodule sync`，否则旧工作区仍指向旧 URL；换仓本身不带来新功能（已核对内容一致）。
- `devpvt` 是构造的合法字段，只保证 `stat[1]`、姿态、速度、协方差；不模拟 CGI 串口过程、卫星数、差分龄期等诊断量。
- 协议文档要求 `0x301` DLC 8，FSD 实际只发 DLC 1：仿真侧接收按 1~8 兼容，不因 DLC 差异丢帧。
