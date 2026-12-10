# SIM面向LMPC适配方案

# 背景

LMPC 要用历史圈数据做两件事：**拟合模型**（需要完整状态标签 \+ 时间对齐的输入输出）和**构造安全集与值函数**（需要圈号 \+ 赛道弧长坐标）。对照检查现有代码：日志链本身是通的，`path_generator` 默认写 planned/driven 两份 CSV，CAN 帧与参数快照都在 `wuta_logs/`；缺的是标签完整性、时间精度和迭代基础设施。

当前 FSD 控制器已是 LTV-MPC（`controller.yaml` 五维状态 $[X, Y, \psi, v_y, v_x]$），SIM 的模型、几何和限幅需要先与它对上，否则辨识出的模型和闭环行为会错位。

下文按模块展开，每条改动固定三段：**现状 → 改法 → 原因**。行号基于 FSD `57d9979`；`path_generator` 关键行号与 `33eb31c` 基本一致，控制器已在该区间内换成 LTV-MPC，相关对齐项见下文。

# vehicle\_model：把物理算对、把状态发全

## 发布横向速度　`vehicle_model.py:203`

- **现状**：`twist.linear.y` 写死 0，而 β 在 173 行已经算出。

- **改法**：发 $v\cdot\beta$，符号随 β。只改 1 行。

- **原因**：横向标签在源头就丢了——INS 只透传、记录端只存合速度，下游加多少列都补不回来。模型拟合需要 $(v_x, v_y, r)$ 三元组。此外当前 MPC 已把实测 $v_y$ 当作横向常值扰动（`MPC.cpp:279`：`measured[3] - h·v·tanδ`）；$v_y$ 恒 0 会让该扰动在弯道恒为负并撞到 `max_lateral_correction=1.0 m/s` 的饱和，直接污染现有控制。因此这不仅影响后续拟合，也影响当前闭环，**这是全部改动里最优先的一条**。

## 换积分器　172\~182 行

- **现状**：前向欧拉 `dt=0.02`；β 通道时间常数在 5 m/s 时约 3 ms，步长是它的 6 倍。实测 β 持续抖动几十 mrad，被 `clamp(±1.0)` 掩盖成"振荡不发散"。

- **改法**：RK4 \+ 内部子步 0\.005 s，对外仍 50 Hz。

- **原因**：不修的话，拟合学到的"动力学"其实是数值噪声。

## 补纵向物理　137\~143 行

- **现状**：`accel = throttle × max_accel`，与速度无关，10 m/s 和 1 m/s 加速能力一样。

- **改法**：加滚阻、气阻和功率上限。

- **原因**：高速段加速能力虚高，学出来的速度策略上实车必然不成立。

## 对齐控制器模型参数（新增）

- **现状**：控制器已切到 LTV-MPC，五维状态 $(X, Y, \psi, v_y, v_x)$，模型参数在 `controller.yaml`；SIM 的 `lf=0.77` 与控制器 `rear_length=0.807`（同一 `wheel_base=1.614`）不一致，质心差 3.7 cm；SIM 纵向能力 `max_accel=3.0 / max_decel=7.5`，MPC 的 $a_x$ 限幅是 $[-2.0, +5.0]$。

- **改法**：先统一 `lf/rear_length`，再把 SIM 纵向能力与 MPC 限幅列成对照表，明确哪些区间是仿真能力不足、哪些是 MPC 约束。

- **原因**：LMPC 辨识的模型要和控制器内部模型同坐标、同参考点；质心位置不一致会把横向残差误判成模型误差。纵向能力不覆盖 MPC 请求区间时，学到的 throttle→$a_x$ 映射在高速段外推不可信。

## 补载荷转移　165\~166 行

- **现状**：前后轴 $F_z$ 静态分配。

- **改法**：加 $\Delta F_z = m a_x h / L$。

- **原因**：制动和出弯时轮胎附着上限算错，极限工况行为失真——而 LMPC 恰恰要在极限附近迭代。

## 截断转向速率　转向更新处

- **现状**：只有一阶惯性 $\tau=0.1$，28° 阶跃初速约 280°/s；FSD 控制器当前 `control.max_steering_rate_deg_s=180`（`controller.yaml`），SIM 没有对应的速率上限。

- **改法**：增量按 **180°/s** 截断，与控制器输出上限一致；该值做成参数，实车实测若为 120°/s 时再同步下调控制器与 SIM。

- **原因**：若 SIM 截到 120°/s 而控制器仍按 180°/s 下发，SIM 会系统性跟不上指令，闭环表现和实车错位；两边必须同口径。

# can\_simulator：时间戳、延迟、激励

## 日志时间戳加毫秒　150 行

- **现状**：`strftime` 只到秒。控制帧 0x210 为 10 Hz（100 ms）、心跳 0x301 为 20 Hz（50 ms）、状态帧 0x211 为 10 Hz，一秒内的多帧全部挤在同一时间戳。

- **改法**：`time.time()` 保留 6 位小数（或 `time.time_ns()`）。1 行。

- **原因**：要辨识的执行延迟是 0\.1\~0\.5 s，比时间戳分辨率还小——这份日志目前对延迟建模没有用。

## 补执行器延迟链　185\~206 行之后

- **现状**：控制帧 100 ms、心跳 50 ms 的 CAN 周期，指令解码后立即生效。

- **改法**：解码后插 0\.1\~0\.2 s 环形缓冲，驱动/制动各加一阶惯性。

- **原因**：实车 VCU \+ 执行器总延迟约 0\.4\~0\.5 s，仿真只有 0\.1\~0\.2 s。延迟是控制参数敏感度排第一的量，仿真偏乐观会让调好的参数上车就振荡。

## 加激励注入开关　节点新增

- **现状**：车辆只接收闭环指令，没有开环或扰动入口。

- **改法**：参数开关，对转角叠加 ±2°、纵向 ±5% 的 1\~3 Hz 带限随机信号。

- **原因**：闭环数据集中在"当前控制器认为该去"的区域，辨识出的模型只在老轨迹附近可信。LMPC 每圈都在向外扩边界，没有激励数据，扩出去的部分模型就是瞎猜。

- **注意**：激励若加在 can\_simulator 解码后，logger 记录的 `/control/command` 不含激励，拟合输入与车辆响应会对不上；要么在 logger 端复现同一激励，要么让 logger 记录 `/sim/can_control_command`（激励后的实际指令）。

# ins\_simulator：基本不动

## 速度输出不改

- **现状**：只透传上游 twist（`ins_simulator.py:158~178`）。

- **结论**：vehicle\_model 修好 $v_y$ 后这里自动生效，列出来说明为什么不用改。

## 拆噪声 profile

- **现状**：噪声标准差、`seed` 与 `use_ground_truth_stamp`（时间戳开关）混在同一组参数里；没有 truth / noisy 预设，训练和验收只能手改 YAML。

- **改法**：拆成 truth / noisy 两套预设（`use_ground_truth_stamp` 保留为独立开关，不参与噪声档位）。

- **原因**：训练要排除定位噪声，验收要检验鲁棒性，两套场景不应共用一组参数来回手改。

# simulator\_bringup：让"跑几十圈"成为可能

## 统一仿真时钟

- **现状**：SIM 启动链没有 `/clock` 发布者，也没有 `use_sim_time`；`vehicle_model` 按固定 `dt` 逐步积分，`can_simulator` 用 `time.monotonic()` 做状态机与超时，controller / can_interface / mission_manager 又用 `create_wall_timer`。同参数两次跑圈速不同。

- **改法**：新增单一 `/clock` 源（独立 clock 节点或 `vehicle_model` 内发布），全链路 `use_sim_time=true`；同时把 controller、can_interface、mission_manager、cone_map_builder、localization_manager 等节点的 `create_wall_timer` 改为跟随节点时钟的 `create_timer`，并把 `can_simulator` 的 `time.monotonic()` 全部换成 ROS 时钟。

- **原因**：只设 `use_sim_time` 不会让 wall timer 跟随 `/clock`，超实时也跑不起来；训练比较的是"换参数前后指标差"，时钟不固定时这个差里混着调度抖动，无法归因。

## 加 headless 超实时模式

- **现状**：已有 `--no-rviz` 和 `--smoke`（无渲染 10 s 自检），但所有节点仍按真实时钟运行，没有超实时快进。

- **改法**：在统一 `/clock` 的基础上按算力上限推进仿真时钟；`--smoke` 只作为启动自检，不复用为训练模式。

- **原因**：LMPC 逐圈迭代，参考实现（BARC 实车）29 圈收敛；实时跑一圈几十秒，几十圈就是小时级，迭代转不起来。

## 加 reset 入口

- **现状**：复位只能重启进程。

- **改法**：服务或话题一键复位车辆状态与位姿，并同步清 EKF/KISS-ICP、mission_manager 状态、计圈与 cone_map；至少先串起 vehicle_model + simulation_bridge + localization 的复位。

- **原因**：批量跑圈需要圈间秒级复位，重启一次链路要十几秒还容易起不齐。

## run\.json 记录位姿源

- **现状**：`run.json` 已记 `run_id/mode/mission/track/can_device/started_at/ended_at/args/status/git_commit/exit_code`，但没有定位模式、实际频率，也只记顶层 commit（FSD/SIM 是 submodule）。

- **改法**：加 `/system/localization_mode`（已存在，latched）、`/localization/pose` 实测频率，以及 FSD/SIM 子模块 SHA。

- **原因**：SIM 默认是 KISS-ICP + EKF，`/localization/pose` 为 50 Hz；真值定位同为 50 Hz；NDT 当前不在 SIM 启动链内（`prefer_ndt_in_race: false`）。不要把"5 倍采样差"当成既有事实，离线分析仍应按每次运行的实际 Δt 处理。

# path\_generator：补记录字段（在 FSD 侧，不在 SIM）

以下字段改动随 wuta\_logger 迁移一并落地（见下一节），不再单独在 path\_generator 上打补丁。

## planned\.csv 加帧时间戳　1055 行附近

- **现状**：七列没有时间，`index` 每帧从 0 重来，多次规划叠在同一文件里分不清哪一刻规划了什么。

- **改法**：加 `t_sec` 和单调递增的规划帧号 `frame_id`（不是 `header.frame_id` 的坐标系字符串）。

- **原因**：没有时间就没法和 driven\.csv 对齐，"规划—实际"偏差分析无从做起。

- **注意**：`t_sec` 不能统一取 `lane.header.stamp`——skidpad / acceleration / ebs 的固定路径在 `writePlannedRecord` 时还没有可靠 header stamp，应取写入时刻的 `now()`，或由调用方显式传入时间。

**局部 horizon 与全局中心线**：trackdrive 每帧发布的是约 `trackdrive_global_horizon_distance` 的局部滑窗，不是全局中心线。planned 每帧记录后，离线做弧长投影必须区分全局参考与局部 horizon（加 `kind=reference/local`，或单独存一份 centerline），不能把每帧局部行直接拼成一条中心线。

## lap 列写真值　921\~930 行

- **现状**：`plannedRowsFromLane` 写死 0；`lap_count_` 在 382 行由 `/system/lap_count` 正常更新，只是没被用上。driven\.csv 连 lap 列都没有。

- **改法**：planned 写 `lap_count_`，driven 补一列。

- **原因**：LMPC 的安全集和值函数按圈累积，切不出圈整套方法就无从下手。

## driven\.csv 直出速度分量　1172 行

- **现状**：`hypot(vx, vy)` 把两个分量压成一个合速度。

- **改法**：分别写 `vx`、`vy`、`yaw_rate`。约 10 行。

- **原因**：数据源 `/chcnav/velocity` 本来就带这些量，是记录时主动丢掉的；拟合需要分量而不是模长。

## 保留两个现成设计

- `attach_stamps`：车速/指令各带原始时间戳，是延迟辨识的对齐素材（用于对齐时间轴，不是直接把两个 stamp 相减）。

- 50 MB 自动分卷：长圈日志不会撑爆。

- 这两处说明记录框架已经考虑过对齐问题，**不要动**。

# wuta\_logger：FSD 日志独立成包（system 下新增）

**动机**：driven\.csv 的三个数据源（定位位姿、惯导速度、控制指令）没有一个属于 planning，path\_generator 为记录专门多订阅了两条话题；地图落盘又散在 cone\_map\_builder 里，文件 I/O 分散在两个业务节点。更关键的是：现有 planned\.csv 只在 4 个一次性时刻写入（三个赛项固定路径生成时、trackdrive 全局参考线就绪时），**trackdrive 每帧发布的局部轨迹根本没被记录**。把记录职责收进 system 下的独立节点，顺手补上这个盲区。

## 包结构与订阅

```text
system/wuta_logger/
├── CMakeLists.txt / package.xml
├── config/wuta_logger.yaml
├── include/wuta_logger/wuta_logger_node.hpp
└── src/wuta_logger_node.cpp
```

|话题|类型|用途|相比现状|
|---|---|---|---|
|`/planning/final_waypoints`|`autoware_msgs/Lane`|planned\.csv，每帧记录（跳过空 Lane）|现在只记 4 个一次性事件，局部轨迹漏记|
|`/localization/pose`|`PoseStamped`|driven\.csv 行触发|原逻辑照搬|
|`/chcnav/velocity`|`TwistStamped`|缓存 vx/vy/yaw\_rate|原来 hypot 压成合速度，搬时拆开|
|`/control/command`|`autoware_msgs/Command`|缓存指令 \+ 原始 stamp|照搬，attach\_stamps 保留|
|`/system/mission_state`|`MissionState`|按赛项切文件|照搬 ensureRecordFiles|
|`/system/lap_count`|`UInt32`|lap 列写真值|修掉写死 0|
|`/system/localization_mode`|`UInt8`|记录位姿源|已有话题（latched），直接订阅，不必自己推导|
|`/planning/centerline`|`autoware_msgs/Lane`|全局参考线，写 `phase=reference`|补上 path\_generator 内部参考线不再暴露的缺口|
|`/planning/global_centerline_ready`|`Bool`|判断中心线是否冻结|latched|
|`/mapping/cone_map`|`wuta_msgs/ConeMap`|写 `map/cone_map.yaml`|从 builder 搬出文件 I/O；真值模式由 `track_truth_map_publisher` 发布，已 transient_local|

**目录与文件名不变**：`trajectory/planned.csv`、`driven.csv`、`map/cone_map.yaml`；按表头读取的下游脚本零改动，按列号硬编码的脚本需同步新增列。planned 表头加 `t_sec`（取写入时刻 `now()` 或调用方传入，见上）与 `frame_id`，driven 加 `vx/vy/yaw_rate/lap`——上一节的字段改动趁搬家一起做。

## run\_dir 获取

- 优先读 `WUTA_RUN_DIR` 环境变量：`start_simulator.sh:465` 已 export，can\_simulator 用的同一机制。

- 参数 `record.dir` 作实车 / 独立启动的兜底。

- 好处：仿真侧 launch 注入链几乎不用改。

## 地图话题 QoS（builder 随之调整）

**本批未迁移地图，以下为后续方案；builder 保持现状保存地图。**

- **现状**：`map_pub_` 是默认 volatile（`cone_map_builder.cpp:82`），但 builder 每 200 ms 重发一次，晚启动的 logger 最多等 200 ms，并非收不到；真值地图发布器（`track_truth_map_publisher.py`）本身已是 `transient_local` + 5 Hz。

- **改法**：builder 也改 `transient_local`（latched）；builder 删掉 `saveMapToYaml` 与 `map_save_path` 参数，落盘移交 logger。

- **原因**：logger 随时上线都能立刻拿到最新地图，不必等下一个 200 ms 周期；按内容变化触发写盘，yaml 格式不变。注意保留"闭环后才写最终地图"的语义，避免把中间地图当成最终结果。

## phase 列的取舍

- phase（"run"/"reference"）原先是 path\_generator 生成路径时打的内部标签，外部订阅拿不到。

- 现在由 logger 推导：全局中心线（`/planning/centerline` 且 ready）写 `reference`，局部 horizon 与固定路径写 `run`；旧 skidpad 的 entry/right\_circle/left\_circle 等细分相位不再保留。

## 订阅 depth

- **现状**：节点内写文件零丢帧；跨节点订阅在高负载下可能丢，发布端 history depth 多为 10（`/chcnav/velocity` 为 20，`/sim/ground_truth` 为 50）。

- **改法**：logger 订阅统一 reliable；必要时同时抬发布端 depth，或对关键话题使用 `KEEP_ALL`。只把订阅端 depth 调到 200 不能覆盖发布端队列。

- **原因**：这几条话题最高 50 Hz，正常负载丢不了，但这个 tradeoff 要写明。

## 迁移与删除

- path\_generator：删约 250 行记录代码（921\~1186 行段 \+ 头文件成员 \+ 8 个 `record.*` 参数 \+ 两条仅为记录的订阅）。

- cone\_map\_builder：删文件 I/O 段。

- launch：`record_run_dir` / `map_save_path` 两个注入改为启动 logger 节点。

## TODO 预留（只留接口，不做实现）

- **相机 / 激光雷达**：点云和图像不适合 CSV，走 rosbag2 C\+\+ API 按话题白名单录制（`/zed/.../image_rect_color`、`/hesai/pandar`）。配置留 `bag.enabled: false` \+ `bag.topics: []`，输出到 `run_dir/bag/`。SIM 目前只有 `/hesai/pandar` 与 `simulated_stereo_detections`（直接发检测结果），没有相机图像源；相机白名单等相机仿真接入后再开。

- **信息录制**：实车侧 CAN 帧（现在只有仿真侧 can\_simulator 在记）、系统状态话题，同样进 bag 白名单。

## 实施顺序与工作量

先让 wuta\_logger 与旧记录**并行跑一次，diff 两份 CSV 确认一致（除新增列），再删旧代码**——符合"一次一项、附基线"的约束。工作量：新包约 400 行（大半从 path\_generator 搬），删 250 行，builder 与 launch 各改几行。

## 实施备注（2026-12-10）

- planned/driven 已迁入 wuta\_logger；path\_generator 的 `record.*` 参数、记录订阅、`PlannedRow` / `rows` 与记录函数已删除。
- 全局参考线改由 logger 订阅 `/planning/centerline` + `/planning/global_centerline_ready`，写 `phase=reference`；局部 horizon 与固定路径写 `phase=run`。
- 固定赛项重复发布同一 Lane 时按内容去重；trackdrive 局部 horizon 内容变化才写。
- logger 收到 `/system/mission_state` 且状态离开 IDLE/READY 后才建文件，避免启动阶段按默认 trackdrive 生成空文件。
- `lap` 取 `/system/lap_count`；skidpad 不计圈，故为 0，旧 planned.csv 的 1–4 分段 lap 不再保留。
- 地图落盘本批未迁移：`/mapping/cone_map` 的 `Cone` 只有 `confidence`，没有 builder 的 `hit_count`，迁过去无法保持 YAML 格式；仍由 `cone_map_builder` 保存。

# 离线分析脚本：新增，不进 ROS

## 赛道坐标投影

- **现状**：全仓无弧长 $s$、无横向误差，规划器只累加过一个标量总长。

- **改法**：离线脚本对 planned 中心线做弧长参数化，把 driven 每个位姿投影上去，产出 $(s, e_{lat}, e_\psi)$。约 150 行。

- **原因**：安全集和值函数都建立在 $(s, e_{lat})$ 坐标上。放离线做，是因为规划器跑 20\~50 Hz，不该为训练分析背实时开销。

## 延迟辨识

- **现状**：`speed_t_sec`、`cmd_t_sec` 已落盘但无人消费；现有 `/system/simulator_latency` 只测"雷达 stamp → 指令 stamp"的感知链路延迟（`simulation_bridge.py`），不是执行链延迟。

- **改法**：把指令序列（`cmd_angle_deg`、`cmd_throttle_brake`）与响应序列（`yaw_rate`、`ax` 或 `vx` 差分）按共同时间轴重采样后做互相关/阶跃响应拟合，取峰值滞后作为执行链 $\tau$；不要用 `speed_t_sec` 与 `cmd_t_sec` 的差值。

- **原因**：两个源时间戳的差值只是两条缓存消息的新旧差，与执行器滞后无关；互相关才能从时序里量出真实的指令→响应滞后。这个数是 can\_simulator 延迟链参数的标定依据——先测再填，不拍脑袋。

# 约束与最小可行集

## 两条约束

- **仿真车辆模型与 MPC 内部模型分文件实现，禁止互相 import**：同构会让残差恒为零，模型辨识变成循环论证。

- **一次只改一项，每项附一次基线指标**：否则无法判断收益来自哪处改动。

## 最小可行集（做完即可开始闭环）

1. $v_y$ 输出修正

2. planned 加 `t_sec` 与真实 lap

3. driven 补 `vx/vy/yaw_rate`

4. CAN 时间戳加毫秒

其余改动不影响"能不能跑"，只影响"结果能不能信、迭代快不快"。

开始正式采数据前，先完成几何参数对齐（`lf` 与控制器 `rear_length`）——否则现有 MPC 的横向扰动估计和后续拟合都会带系统偏差。

## 验收（跑一圈后检查）

- driven 的 `vy` 不全为 0，且弯道处与 $r\cdot v$ 同号。

- 弯道处 MPC 的横向扰动估计不长期贴着 `max_lateral_correction` 的 ±1.0 m/s 饱和。

- planned 的 `frame_id` 单调、lap 与 `/system/lap_count` 一致。

- 行数 ≈ 圈时 × 实际频率，偏差超 10% 说明丢帧。

- CAN 日志同一秒内能分辨 50 ms 间隔的相邻帧（0x301 20 Hz、0x210 10 Hz）。

> （注：部分内容由豆包工作 AI 生成）
