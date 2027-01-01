# simulator_bringup

`simulator_bringup` 编排 WUTA 的 ROS 2 仿真包。当前闭环约定是**真值锥桶地图，不是真值定位**：验证模拟 INS、融合定位、规划、控制、CAN 与车辆模型，不评测感知和建图。各包保留独立配置与启动入口。

## 启动与构建

在 WUTA 根目录运行，使用已有虚拟 CAN（默认 `vcan0`），不要连接实车总线。

```bash
./start_simulator.sh
./start_simulator.sh --rviz track_file:=trackdrive mission_mode:=trackdrive
./start_simulator.sh --rviz track_file:=skidpad mission_mode:=skidpad
./start_simulator.sh --rviz track_file:=acceleration mission_mode:=acceleration
./start_simulator.sh --skip-build launch_fsd:=false
./start_simulator.sh --skip-build fuse_kiss_odometry:=true
./start_simulator.sh auto_start:=false
./start_simulator.sh --config config/simulator_defaults.yaml startup_delay:=1.0
./start_simulator.sh -- track_file:=/path/to/track.yaml
```

| 参数 | 作用 |
|---|---|
| 无参数 | 增量构建 WUTA-FSD 和模拟器 overlay，启动完整闭环 |
| `--clean` | 清理两个工作区后重新构建 |
| `--build-only` | 只构建，可与 `--clean` 组合 |
| `--skip-build` | 使用已有安装空间 |
| `--rviz` | 加载默认 RViz2 配置 |
| `--smoke` | 按 `launch_fsd` 检查完整闭环或基础输入，不等待检测或融合话题 |
| `--config PATH` | 指定脚本默认配置，命令行可覆盖允许的参数 |
| `-h` / `--help` | 显示帮助 |
| `--` | 后续参数传给 ROS launch |

手动构建须先构建并加载 FSD，再构建模拟器 overlay，使 `vehicle_model` 能找到 `autoware_msgs`：

```bash
cd /path/to/WUTA/WUTA-FSD/ros2_ws
./build_ws.sh
source install/setup.bash
cd ../../WUTA-SIM
colcon build --base-paths . --symlink-install --packages-up-to simulator_bringup
source install/setup.bash
```

加载两个工作区后也可直接启动：

```bash
ros2 launch simulator_bringup simulator.launch.py
ros2 launch simulator_bringup simulator.launch.py launch_fsd:=false launch_rviz:=true
ros2 launch simulator_bringup simulator.launch.py fuse_kiss_odometry:=true
ros2 launch simulator_bringup simulator.launch.py track_file:=skidpad mission_mode:=skidpad
```

### 顶层开关与参数来源

| 参数 | 约定 |
| --- | --- |
| `launch_fsd` | 默认 true。false 保留基础仿真、CAN、INS、LiDAR、定位链及静态 TF；关闭任务机、真值地图、规划、控制和 FSD 记录节点，不保证自动发车 |
| `use_track_truth_map` | 脚本和直接 launch 均默认且只接受 true；false 报错，不回退到感知链 |
| `fuse_kiss_odometry` | 默认 false，KISS 仅供诊断；true 时净化器检查增量和 0.25 s INS 对齐窗，仅融合车体系速度及 yaw rate，不融合全局位姿 |
| `auto_start` | CAN 模拟器模块参数。手动发车用 `./start_simulator.sh auto_start:=false`，就绪后经现有 RES GO 通道发车，不在 RViz 点击伪造就绪或直接发布启动话题 |

旧顶层参数 `use_ground_truth_localization`、`launch_ins`、`launch_localization`、`use_simulated_cone_colors`、`use_detection_fusion` 及手动就绪 `manual_ready` 不再使用。脚本在停进程和构建前校验配置与命令行，直接 launch 在创建节点前拒绝显式旧参数。GUI 不透传这些开关。顶层不注入 `map_save_path`，也不合并未启动的感知辅助节点参数。

直接 launch 以各包 `config/*.yaml` 为基础。脚本读取根目录 [`config/simulator_defaults.yaml`](../../config/simulator_defaults.yaml)：`build` 控制构建，`launch_arguments` 控制启动编排，`modules` 覆盖模块默认值。脚本合并命令行模块参数，检查未知键，并将 `<运行目录>/configs/sim/params_*.yaml` 传给 launch。独立配置与系统配置的车辆加减速度可不同。

| 模块 | 默认文件 | 顶层派生或覆盖 |
| --- | --- | --- |
| `vehicle_model` | [vehicle_model.yaml](../vehicle_model/src/vehicle_model/config/vehicle_model.yaml) | 起点取赛道 YAML 的 `track.start_pose`，无需另传 `start_x/start_y/start_yaw` |
| `can_simulator` | [can_simulator.yaml](../can_simulator/src/can_simulator/config/can_simulator.yaml) | 选定赛项；`channel` 同时派生给 `can_interface` |
| `ins_simulator` | [ins_simulator.yaml](../ins_simulator/config/ins_simulator.yaml) | 默认 `use_ground_truth_stamp=true` |
| `lidar_sim` | [lidar_simulator.yaml](../perception_simulation/config/lidar_simulator.yaml) | `track_file`、`use_start_pose_until_odom=false` |
| 辅助节点 | [simulator_nodes.yaml](config/simulator_nodes.yaml) | 赛道和显示参数，不注入定位或发车信号 |

`track_file` 和 `mission_mode` 应匹配。脚本和直接 launch 均将赛项传给 CAN 模拟器，经 `0x501` → `can_interface` → `/system/mission_mode_cmd` 进入任务机，不向任务机注入 `mission_mode`。可执行文件为 `mission_manager_node`，ROS 节点名为 `/mission_manager`，匹配 [mission_manager.yaml](../../WUTA-FSD/ros2_ws/src/system/mission_manager/config/mission_manager.yaml) 的根键。完成圈数和自检周期仅从该文件读取；仿真使用 `/hesai/pandar` 做雷达自检，`check_camera=false`。

## 数据流与职责

1. `vehicle_model` 只执行模拟 VCU 在 `/sim/can_control_command` 发布的带戳 `autoware_msgs/msg/Command`，不直接读 FSD 控制、急停、心跳或状态。默认外层 `dt=0.02 s`（50 Hz），启动时须为有限正数，运行中不可改。每周期分 `N=ceil(dt/0.0005)` 个等长子步（默认 40 步），逐步更新转向、运动学/动力学切换、轮胎力及姿态，速度限非负后积分位移。每个外层周期只发布一次 `/sim/ground_truth`，不靠调整轮胎刚度或 MPC 权重稳定积分。
2. INS 仅对新的有效真值加噪，`/chcnav/odometry` 和 `/chcnav/velocity` 共用采样戳；真值缺失或过期不再宣告 `/chcnav/gnss_status=4`。独立模式选发布时间也不得重用旧样本。LiDAR 等待首帧真值，断流不复发旧扫描。`/hesai/pandar` 用于雷达自检、KISS 和显示，扫描参数仍由 LiDAR YAML 配置。
3. KISS 从点云生成 `/kiss/odometry`。默认 EKF 用 INS 位姿、纵向速度和 yaw rate，独占动态 `odom -> base_link`；`map -> odom` 与 `base_link -> lidar` 为静态 TF。`localization_manager` 同时检查实际 INS 输入和滤波输出，不能只靠预测维持就绪。它独占 `/localization/pose`、`/system/localization_ready`、`/system/localization_confidence` 和正式 `/system/lap_count`，只用合格位姿按采样时间计圈，失效期间不补算过线。
4. 完整闭环仅由 `track_truth_map_publisher` 发布 `/mapping/cone_map`，不启动检测、模拟相机或外参、锥桶上色、融合、`cone_map_builder`。YAML 只供锥桶位置和颜色（蓝左黄右、红起终区、橙起终线），不提供参考轨迹。首圈 `is_closed=false`，收到正式圈数 1 后置 true。`boundary_detector` 生成并验收、冻结中心线，`path_generator` 生成 `/planning/final_waypoints`，Controller 生成 `/control/command`，经 CAN 接口和模拟 VCU 回到车辆。
5. `mission_manager` 唯一发布 `/system/mission_state`。普通驾驶从 `READY` 收到有效 GO 进入 `EXPLORE`，发车及转 `RACE` 都要求新鲜定位 ready 和 GNSS=4。Trackdrive 首圈后通过地图闭环、质量及冻结中心线门槛，经 `MAPPING_DONE` 进入 `RACE`。正式圈数达到任务机下发的 `MissionState.trackdrive_finish_laps`（默认 3）后仍在 `RACE`，规划固定过线投影并沿中心线弧长 25 m 减速至零。到达末点停稳或在有效停车段内提前连续停稳 0.5 s 后，控制器与 Skidpad、Acceleration 共用 `/system/mission_complete` 上报。任务机复核 Trackdrive 圈数后才进入 `FINISH`，此时 CAN 置完成位、轨迹记录结束。正常完赛保留普通制动和完成信号，不因完赛后定位停发升级为急停。

## 时效与普通驾驶保护

动态输入用 ROS 时间检查采样年龄，拒绝非法、零、过期或超前超过 50 ms 的戳，小幅超前按年龄 0。断流、宽限、持续故障和 CAN 超时用单调时钟定期检查，ROS 时间暂停也生效。两个时钟不混算，任一超限即失效；期限从最后有效输入计，不叠加宽限。重复、倒序和坏帧不续期，无 Header 的 Bool/UInt8 分记最后接收与最后有效值。时间跳变后重建定位、进度和授权，不清急停锁存。急停和显式撤权优先处理。

| 输入 | 默认期限与处理 |
| --- | --- |
| 真值、位姿、速度、任务状态、有效控制 | 各 0.5 s；异常立即禁正驱动，驾驶必需输入持续失效到期上报 |
| 定位 ready | false 立即禁正驱动，持续 false 或断流 0.5 s 锁存 |
| GNSS、启用的传感器 | 非 4 立即禁正驱动；持续非 4 或传感器断流按 `sensor_timeout_sec=2.0 s`，重复非 4 不续期 |
| 必需最终路径 | `mpc.reference.path_timeout=0.5 s`，首条等待期间无驱动；空、无效、重放不续期。在线路径沿用源戳，旧路径不改戳续期 |
| 静态地图、冻结全局线、固定路径几何、圈次事件 | 不按连续流超时；生成新局部参考仍要求任务、定位和进度有效 |
| MPC 无有效解 | 单次失败纵向中位，短时保持最近有效限幅转角，无历史归中；连续 0.5 s 上报，仅成功求解重置 |

任务机启动宽限 4 s、自检周期 1 s，运行时由输入回调及 100 ms 状态周期检查，跨 `EXPLORE/MAPPING_DONE/RACE` 不重置计时。状态周期及判定变化时发布 `/system/emergency`（`std_msgs/Bool`，reliable、volatile、深度 1）。Controller 和 CAN 接口各自要求新鲜 true 才能正驱动，许可不代替路径检查。缺失、失效或 false 立即禁正开度；流中断 0.5 s 按状态失联处理，持续收到 false 不另启急停倒计时。短时异常恢复须有新有效控制，不重放旧油门。

## CAN、急停与日志判读

| 信号 | 正常与故障边界 |
| --- | --- |
| `0x301` | 标准帧 DLC=1，每 50 ms，值仅 0/1。首次 1 前的 0 表示尚未上线，不准 GO 或驱动；上线后收到 0 或有效心跳中断 0.5 s 即锁存 |
| `0x1E4` | RES GO 为 `0x13`，自动和手动都需新鲜正常心跳、模拟自检及等待门控。仿真仅模拟 VCU 等待 5 s，不重复等待；实车 GO 门控保持独立。RES `0x10` 急停始终有效 |
| `0x210` | 标准帧 DLC=8，沿用原字节序、定标、S3 在线位、S4 完成位；S3 不替代心跳。GO 前不缓存正开度；首个 GO 起计首帧，之后从最后有效在线控制帧计，0.5 s 超时锁存。离线帧不放行、不续期 |
| `/sim/can_control_command` | 首次有效命令前车辆静止；之后只取有限、顺序正确且新鲜的最新值。断流 `actuation_timeout_sec=0.5` 时车辆独立锁存满制动直到重启。正常制动单帧 `-1` 不等于永久急停 |

非法帧不续期，迟到报文不解除超时。排查时分别检查以下各段，不假定 DDS 跨话题有序：

1. 故障源仅首次上报本地 `/system/emergency`（reliable、transient_local、深度 1），收到事件不转发。任务机锁存 `EMERGENCY`，撤销 GO 和许可，只发一次自检失败，不再报成功。
2. Controller 清 PID/MPC 请求，不经 PID 发一次带当前戳的全零指令后停发。CAN 接口独立清缓存、立即发 `0x301=0`，仅在控制发送门已开时发一次中位离线 `0x210`（`7F FF 7F FF 00 00 00 00`），随后停发控制帧，每 50 ms 继续异常心跳。首次自检通过之前不开门；中位帧发送失败也不恢复旧控制。**中位不是紧急制动，FSD 不发急停满刹。**
3. 模拟 VCU 因上述心跳或控制故障、GUI RES 16 或断流注入 18（非新增 CAN 码）急停时，立即向车辆发 `throttle_brake=-1.0`、`angle=0`，单次回送 `0x1E4=0x10`，之后每 0.1 s 维持制动，不依赖新控制帧。锁存后中位、恢复心跳或再次 GO 均不能解锁。应结合执行器请求和真值速度确认停车，不能仅凭 FSD 全零判断。

保留 `receive_only` 零发送、手动记录不发车、车检不加路径和定位门槛、制动台架专用联锁与中位保护，直发电机保持停用。仿真停车不是实车制动认证；实车需由 VCU 侧核对异常心跳、心跳丢失、控制停发与 RES 制动锁存。

## RViz、圈时和延迟

`simulation_bridge` 只做真值计时、正式圈次对照和延迟观测，不发布定位、TF、就绪、模式、启动或急停，不参与门控。普通驾驶中 `/system/lap_time`（秒）按真值采样戳计算：Acceleration 从 `x=0` 到 `75 m`，Skidpad 同向跨 `x=0`，Trackdrive 跨橙锥起终线。`/system/simulator_latency` 是控制戳减最近有效点云戳（秒），不是感知处理耗时；陈旧或倒序样本不参与统计。

`--rviz` 或 `launch_rviz:=true` 加载 [默认配置](rviz/wuta_simulator.rviz)。Fixed Frame 为 `map`，点云使用 Best Effort。若提示 `No transform from [lidar] to [map]`，检查完整静态及动态 TF 链。

| 话题 | 显示内容 |
| --- | --- |
| `/system/status_viz` | 状态、速度、位置、圈时及延迟，仅供显示 |
| `/sim/ground_truth`、`/hesai/pandar` | 真值里程计与雷达点云 |
| `/sim/lidar/visible_cones`、`/sim/lidar/track_cones` | 可见及全量赛道锥桶，仅供显示 |
| `/mapping/cone_map_viz` | 规划实际接收的真值锥桶地图 |
| `/planning/centerline_viz`、`/control/target_viz` | 中心线、最终路径及 MPC 预测与匹配点 |

完整闭环中地图、定位位姿、正式圈次应分别只有一个发布者。基础模式不等待地图、任务、规划或控制话题。

```bash
ros2 topic hz /hesai/pandar
ros2 topic info /localization/pose -v
ros2 topic info /system/lap_count -v
ros2 topic info /mapping/cone_map -v
ros2 param get /mission_manager trackdrive_finish_laps
ros2 topic echo /system/lap_time
ros2 topic echo /system/simulator_latency
ros2 run tf2_tools view_frames
```
