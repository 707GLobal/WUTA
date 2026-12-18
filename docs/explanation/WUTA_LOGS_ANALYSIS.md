# WUTA 跑动日志分析指南

本文解决一个问题：拿到 `wuta_logs/` 里的某次运行，如何在不读完整日志的前提下，快速判断"跑成没跑成、卡在哪一层、为什么"。适用于全部赛项：trackdrive、skidpad、acceleration、inspection、ebs_test。

日志由 [start_simulator.sh](../../start_simulator.sh) 在每次启动时创建，目录结构固定。节点语义见 [ARCHITECTURE.md](ARCHITECTURE.md)，本文只讲**怎么读日志**。

## 0. 三个原则

1. **先结论，后证据。** 先用 `run.json` 和一条时间轴 grep 判断结果，再决定要不要深入某个节点。
2. **按信号链倒推，不按目录顺序读。** 执行 ← 控制 ← 规划 ← 感知/建图 ← 定位 ← CAN/VCU，哪一层最早出现异常，问题就在哪一层。
3. **只挖有证据的分支。** 每次只回答一个问题；对照一次同赛项、已知成功的运行，差异比绝对值更有信息量。

## 1. 三分钟首轮判读

```bash
cd /home/ubuntu22/WUTA
RUN=$(readlink -f wuta_logs/latest)     # 最近一次启动的运行，不保证成功
cat "$RUN/run.json"
```

`run.json` 的关键字段：

| 字段 | 用途 |
| --- | --- |
| `mission` | 赛项目录名（`trackdrive` / `skidpad` / `acceleration` …），决定后续看哪套时间轴 |
| `status` | `finished` / `failed` / `running`。**只代表进程退出方式，不代表任务成绩** |
| `exit_code` | `143` = SIGTERM（GUI 正常停止），`137` = SIGKILL，`0` = launch 自行退出 |
| `track` | 本次使用的赛道文件 |
| `git_commit` | 代码版本；与 `configs/` 及仓库内 yaml 一起决定可复现性 |
| `args` | launch 参数，重点看 `use_track_truth_map`、`use_detection_fusion`、`use_ground_truth_localization`、`mission_mode` |
| `started_at` / `ended_at` | 本地时间；日志内时间戳是 epoch 秒 |

`status=failed` 最常见的原因是"没到 FINISH 就被手动停止"，不等于崩溃。**任务成绩看状态机是否到 FINISH**，一条命令拉出全赛项通用的跨节点时间轴：

```bash
grep -nE "Mission mode set to|RES start command accepted|State: |Fixed [a-z_]+ path|Lap timer|Lap complete|Cone map closed|Race gates|Trackdrive finish|Mission complete|Inspection|EMERGENCY|MPC stopped" \
  "$RUN/log/launch.log"
```

`launch.log` 汇总了所有节点的 stdout，这一条通常已经足够定位到秒级。各赛项的预期顺序见第 3 节。

再看异常面，避免逐文件翻。**先剔除已知噪声再截断**，否则排名会被噪声占满：

```bash
grep -E "\[(WARN|ERROR)\]" "$RUN/log/launch.log" \
  | grep -vE "Cannot change mission mode|incompatible QoS|negative simulator latency" \
  | sed -E 's/^\[[^]]+\] \[(WARN|ERROR)\] \[[0-9.]+\] /[\1] /' \
  | cut -c1-80 | sort | uniq -c | sort -rn | head -20
```

出现次数最多的那条通常就是主线问题；只有 1~2 次的 ERROR 可能是瞬时抖动，需回到时间轴确认它是否正好发生在失败时刻。

## 2. 运行目录地图

```text
wuta_logs/
├── latest -> simulation/<mission>/<run_id>
└── simulation/<mission>/<run_id>/
    ├── run.json                  # 运行元数据与退出状态
    ├── log/launch.log            # 全节点 stdout 汇总（首选入口）
    ├── ros/                      # ROS 2 原始日志，每节点一个文件
    │   └── <session>/launch.log  # launch 会话日志：只有进程启停
    ├── fsd_modules/<模块>/<node>.log   # 指向 ros/ 的分类软链接
    ├── sim_modules/              # manager.log / gui.log（以及 rviz2.log）
    ├── can/vcu2fsd/0x*.log       # VCU -> FSD 原始帧
    ├── can/fsd2vcu/0x*.log       # FSD -> VCU 原始帧
    ├── trajectory/               # planned / driven / centerline CSV
    ├── map/                      # cone_map.yaml（仅建图落盘时有）
    └── configs/                  # 仿真参数快照 + 尽力拷贝的模块参数
```

各入口的定位：

| 路径 | 内容 | 什么时候用 |
| --- | --- | --- |
| `log/launch.log` | 所有节点日志按时间交织 | 建时间轴、找首次异常 |
| `ros/<node>_<pid>_<stamp>.log` | 单节点完整日志 | 需要看某节点上下文 |
| `fsd_modules/<模块>/<node>.log` | 软链接，节省记忆成本 | 按功能模块找节点 |
| `sim_modules/manager.log` | 启动参数、退出码、状态 | 确认启动配置与停止方式 |
| `sim_modules/gui.log` | GUI 控制台完整输出 | GUI 启动失败、看不到终端时 |
| `can/vcu2fsd/*.log` | `0x211` 车辆状态、`0x501` 模式、`0x1E4` RES | 车不动、不启动、急停 |
| `can/fsd2vcu/*.log` | `0x210` 控制帧、`0x301` 心跳 | 控制指令是否真的发出 |
| `trajectory/driven.csv` | 定位位姿 + 最近一次速度/指令 | 速度、轨迹、指令滞后、停车位置 |
| `trajectory/planned.csv` | 规划路径帧 | trackdrive 看更新/抖动；其他赛项正常 1 帧（0 帧说明路径未生成） |
| `trajectory/centerline.csv` | 中心线帧 | trackdrive 建图质量；acceleration 的方向锥桶线 |
| `configs/` | 仿真参数快照；`configs/fsd/` 可能不完整 | 复现、对比两次运行参数 |

`fsd_modules/` 是 `start_simulator.sh` 每 3 秒扫描 `ros/` 建立的软链接。运行时间过短、节点名不匹配时可能为空，直接看 `ros/` 即可，不代表节点没启动。

## 3. 赛项差异：谁判定 FINISH

状态机只有一套（见 5.1），但**各赛项到达 FINISH 的路径不同**，这是读日志前必须先分清的事：

| 赛项 | `mission_mode` | FINISH 由谁触发 | 预期状态序列 | 参与的规划/建图节点 |
| --- | --- | --- | --- | --- |
| trackdrive | 0 | `mission_manager` 收到 `/system/lap_count` ≥ 3 | `IDLE → READY → EXPLORE → MAPPING_DONE → RACE → FINISH` | 建图、boundary_detector、path_generator 全程 |
| skidpad | 1 | `controller` 到达固定路径终点并停稳 → `/system/mission_complete` | `IDLE → READY → EXPLORE → FINISH` | 仅 path_generator 生成固定八字路径 |
| acceleration | 2 | 同上 | `IDLE → READY → EXPLORE → FINISH` | path_generator 固定直线；boundary_detector 提供锥桶方向 |
| ebs_test | 4 | 同上 | `IDLE → READY → EXPLORE → FINISH` | path_generator 固定直线（0.3 → 25 → 35 m） |
| inspection | 3 | `controller` 正弦转向计时结束 → `Inspection complete` | `IDLE → INSPECTION → FINISH`（GO 早于自检完成时直接从 IDLE 进入，否则经 READY；不经过 EXPLORE） | 无规划，不要求雷达和定位 |

`mission_mode` 可在三处印证：`RES start command accepted (mission_mode=N)`（mission_manager）、`Mission complete: mode=N`（controller）、`VCU mission mode N -> mission mode '<name>'`（can_interface，N 为 VCU 0x501 编码：1 操控性、2 直线加速、3 高速循迹、4 八字、5 EBS、6 车检）。注意 `Mission Manager initialized. mode=0` 里的 0 是默认值；且 mission_manager 只在模式**发生变化**时才打 `Mission mode set to: <name>`，因此 **trackdrive 全程不会出现这一行**（默认已是 0，`RES start command accepted (mission_mode=0)` 和 `VCU mission mode 3 -> mission mode 'trackdrive'` 才是它的模式证据）。

目前 `wuta_logs/simulation/` 里只有 trackdrive / skidpad / acceleration 三类样本，ebs_test 和 inspection 没有历史运行，看完流程后按同一套方法读即可。

要点：

- **skidpad / acceleration / ebs 没有 MAPPING_DONE 和 RACE**，日志里看不到 `Cone map closed`、`Race gates` 是正常的。它们在 EXPLORE 里跑完全程。
- 这三个赛项的 FINISH 条件在 `controller`：参考到达路径末端、车辆距路径末点 ≤ `finish.position_tolerance`、车速 ≤ `finish.speed_threshold`（参数在各赛项 yaml 的 `finish` 下：acceleration 0.5 m / 0.2 m/s，skidpad 1.0 m / 0.1 m/s，ebs 0.75 m / 0.2 m/s）。**车停了但没停进容差，就不会 FINISH**，见 6.2。
- trackdrive 会忽略外部完成信号：`Ignoring external Trackdrive completion; /system/lap_count owns the finish.`
- 仿真侧的 `simulation_bridge` 自己有一套计时线，与 FSD 的 FINISH 判定无关，但它给出了 skidpad / acceleration 唯一的"成绩"：
  - acceleration：`Lap timer started at x=0.000 m` → `Lap complete: 4.780 s (start x=0.000 m, finish x=75.000 m)`，只触发一次。
  - skidpad：`Lap timer armed at shared x=0.000 m line`，之后每绕过一圈打一条 `Lap complete: 7.540 s (start x=0.000 m, finish x=0.000 m)`，**4 条 = 4 圈绕环完成**。
  - trackdrive：`Lap complete: 47.880 s (start x=0.000 m, finish x=0.000 m, laps=1)`，带 `laps=N`。

## 4. 标准流程

### Step 1：确认结果与环境

```bash
RUN=$(readlink -f wuta_logs/latest)
grep -E "mission|status|exit_code|track|git_commit" "$RUN/run.json"
grep "launch args" "$RUN/sim_modules/manager.log" | head -2
```

先回答：哪个赛项、什么赛道、truth map 还是检测、是否开了 ground truth 定位。**同一现象在不同配置下结论完全不同**，例如 truth map 模式下 `map/` 为空是正常的。

### Step 2：拉状态机时间轴

用第 1 节的时间轴 grep，对照第 3 节的预期序列。缺失的第一步就是分析的分叉点：

| 缺失 | 含义 | 下一步看 |
| --- | --- | --- |
| `IDLE → READY` | 自检未通过（雷达/IMU/相机离线、GNSS 未就绪、定位未就绪） | `mission_manager_node.log`、`waitingReasons` 字段（见 5.1） |
| `Mission mode set to`（非 trackdrive） | VCU 模式帧未到或名称未知 | `can_interface_node.log`、`can/vcu2fsd/0x501.log` |
| `READY → EXPLORE` | RES 起步信号未到或门控未开 | `can_interface_node.log` 的 GO gate、`0x1E4` |
| `Fixed <mission> path anchored` | 定位未就绪，固定路径无法锚定 | `path_generator_node.log` 的 `Waiting for fresh valid map localization` |
| `MAPPING_DONE`（trackdrive） | 建图未闭环或质量不通过 | `cone_map_builder` 日志 |
| `RACE`（trackdrive） | 四项 gate 缺一 | `Race gates` 相关字段 |
| `FINISH` | 圈数不够 / 没停进容差 / 完成信号未发出 | 6.2 |

### Step 3：看轨迹，而不是先看代码

```bash
# 圈次切换时刻（仅 trackdrive 有意义；其他赛项 lap 列恒为 0）
awk -F, 'NR>1 && $13!=p {printf "lap=%s t=%.2f x=%.2f y=%.2f\n", $13, $1, $2, $3; p=$13}' \
  "$RUN/trajectory/driven.csv"

# 规模与速度上限
awk -F, 'NR>1{n++; if($6>v)v=$6} END{printf "rows=%d max_speed=%.2f m/s\n", n, v}' \
  "$RUN/trajectory/driven.csv"

# 规划帧数（planned.csv 只在路径变化时写，按 frame_id 分组）
awk -F, 'NR>1{f[$8]=1} END{print "planned frames=" length(f)}' "$RUN/trajectory/planned.csv"
```

经验判据（按赛项区分）：

- `driven.csv` 跟随定位输出，约 20 Hz。行数骤降说明中途停车或定位中断。
- **trackdrive**：`planned.csv` 正常约 1.5 帧/s（完整 3 圈约 2 分钟对应 150~200 帧，单圈约 60 帧，见 `trackdrive/20261217_172442` 183 帧 / 110.7 s）。**同长度的运行明显高于这个量级（例如翻几倍）说明规划在频繁重发/抖动**。
- **skidpad / acceleration / ebs**：路径是进入 EXPLORE 时一次性生成的固定路径，`planned.csv` **正常恒为 1 帧**（skidpad 约 329 行、acceleration 约 268 行）。帧数为 0 说明路径根本没生成，回到 Step 2 的 `Fixed <mission> path anchored`。
- **acceleration** 的 `centerline.csv` 只有 1 帧、2 个路点（文件连表头共 3 行，是 boundary_detector 输出的方向点对）；**skidpad** 的 `centerline.csv` 只有表头（0 行数据）。两者都正常。
- `driven.csv` 最后一行是车最后被记录的位置；FINISH 后 `wuta_logger` 立即停写。

### Step 4：按信号链定位

从症状出发，按"最早出现异常"的层定位。下表中的日志行均为真实输出格式：

| 层 | 首选证据 | 正常表现 | 断了的表现 |
| --- | --- | --- | --- |
| CAN / VCU | `fsd_modules/system/can_interface_node.log`、`can/` | `VCU vehicle state 8.`、`GO gate opens in 5.0s.`、`0x210` 有帧 | 一直停在 state 6/7、`GO gate DISABLED`、`0x210` 无帧 |
| 定位 | `ekf_node.log`、`kiss_icp_node.log`、`driven.csv` | 位姿连续；trackdrive 下 `Trackdrive lap line armed.` | 位姿跳变、`Ignoring localization jump`、driven 无行 |
| 感知 / 建图（trackdrive） | `fsd_modules/perception/`、`cone_map_builder`、`track_truth_map_publisher` | `Cone map closed. blue=.. yellow=.. quality=PASS` | `Not enough cones`、`quality=FAIL`、无闭环 |
| 方向拟合（acceleration） | `boundary_detector_node.log` | `Acceleration lines: heading=.. width=.. confidence=..` | `Acceleration: waiting for stable bilateral cone direction`、`Acceleration direction rejected` |
| 规划 | `path_generator_node.log`、`planned.csv` | trackdrive：`Frozen global centerline ready: N waypoints`；其他：`Fixed <mission> path anchored` | `Rejected short Trackdrive centerline`、`Waiting for fresh valid map localization before anchoring <mission> path` |
| 控制 | `controller_node.log` | `MPC s=.. delta=.. ax=.. target=.. opening=.. horizon=..` | 只有 `state=(..)` 零指令行、`MPC stopped: ..` |
| 执行 | `can/fsd2vcu/0x210.log`、`sim_modules/gui.log` | `0x210` 帧随指令变化 | 帧值不变、`0x1E4=0x10` 急停、车辆模型报错 |

### Step 5：交叉验证

定位到层后，用三样东西确认结论，而不是靠猜：

1. **同层原始数据**：CAN 看 `can/`，控制看 `driven.csv` 的 `cmd_*` 列，规划看 `planned.csv`。
2. **配置快照**：`configs/sim/*.yaml` 是运行当时的完整仿真参数；`configs/fsd/` 是尽力而为的拷贝，symlink-install 下往往只有 localization，控制/规划参数要回到仓库 `src/**/config/`，按 `git_commit` 取对应版本。
3. **首次异常时间**：慢层（感知、规划）的 WARN 往往早于症状几十秒，用 `grep -n` 拿到行号后 `sed -n 'A,Bp'` 看上下文，不要整文件通读。

## 5. 日志语义速查

### 5.1 任务状态机

`wuta_msgs/msg/MissionState.msg`：

| 值 | 名称 | 含义 |
| --- | --- | --- |
| 0 | IDLE | 启动，等待自检与模式 |
| 1 | READY | 一切就绪，等待 RES 起步 |
| 2 | INSPECTION | 车检测试 |
| 3 | EXPLORE | trackdrive 第一圈建图；其他赛项的整个行驶阶段 |
| 4 | MAPPING_DONE | 锥桶地图闭环且质量通过（仅 trackdrive） |
| 5 | RACE | 正式竞速（仅 trackdrive） |
| 6 | FINISH | 任务完成 |
| 7 | EMERGENCY | 急停或设备故障 |

`mission_manager` 每条 `State: A → B` 都是一次真实跳变；卡在 READY 时，`MissionState.description` 里的 `wait=` 字段列出未满足项（`gnss,lidar,localization,mode,go` 或 trackdrive 的 `map_closed,map_quality,centerline,lap`），可用 `ros2 topic echo /system/mission_state` 直接看。

关键日志：

- `Mission Manager initialized. mode=0 state=IDLE`（mode=0 是默认值）
- `Mission mode set to: skidpad`（仅非 trackdrive，模式未变时不打印）/ `RES start command accepted (mission_mode=1).`
- `Cone map closed. blue=75 yellow=71 quality=PASS`（仅 trackdrive）
- `Race gates passed: map_closed=true map_quality=true localization=true global_centerline=true first_lap=true.`（仅 trackdrive）
- `Trackdrive finish: 3 laps reached.`（仅 trackdrive）
- `Mission complete: mode=1 progress=269.26/328 pose=(25.609, 0.131) speed=0.064 m/s`（controller，skidpad / acceleration / ebs 的完赛标志）
- `Sensor self-check FAILED. EMERGENCY.`：雷达/IMU/相机超时，随后 `Devices inspection published: ok=0`，VCU 会切 EMERGENCY。
- `Cannot change mission mode in state 3` / `in state 6`：上层每 5 s 重发一次模式，在 IDLE/READY 之外的任何状态都会打这条，属于正常噪声。

### 5.2 控制日志

闭环正常时，`controller_node` 每 0.5 s 一行：

```text
MPC s=12.34 delta=-3.21 deg ax=0.152 m/s2 target=4.00 m/s opening=0.28 horizon=10/10
```

| 字段 | 含义 | 异常信号 |
| --- | --- | --- |
| `s` | 沿路径进度（m），最大为路径总长 | 长时间不增长 = 车没动或匹配错段；固定路径赛项中顶在上限 = 已到路径末端 |
| `delta` | 前轮转角（°） | 顶到限幅说明曲率需求过大 |
| `ax` | 纵向加速度指令 | 与 `target` 变化趋势矛盾说明 PID/限幅异常 |
| `opening` | 驱动/制动开度 | 负值持续 = 在制动 |
| `horizon` | 已用/总预测步数 | 已用步数长期小于总步数 = 参考被截断 |

只有 `state=(x,y) yaw=.. v=.. | waypoints=.. | raw(..) | cmd(..)` 而没有 `MPC` 行，说明控制器**从未真正进入闭环**。行尾 tag 直接给出原因：

| tag | 含义 |
| --- | --- |
| `[inactive state]` | 任务状态不在 EXPLORE / MAPPING_DONE / RACE |
| `[inactive/missing/stale input]` | 状态不活跃，或位姿/路径缺失或超时 |
| `[MPC stale input]` | 速度反馈超过 0.5 s 或路径超过 `mpc_path_timeout` |
| `[EMERGENCY zero hold]` | `/system/emergency` 为真 |

`MPC stopped: <reason>` 表示该周期求解失败并输出制动指令，常见 reason：

- `reference unavailable: path match failed: heading, distance or progress gate`：定位与路径不匹配，先查起点偏差、路径方向、yaw 误差。
- `reference unavailable: reference shorter than minimum horizon: curvature exceeds steering limit`：路径曲率超过转向能力，查 `centerline.csv` 的 `kappa_1pm` 峰值。
- `QP did not converge within budget`：求解超时，常见于低速趋停阶段，通常只影响个别周期。

其他与控制相关的行：

- `车速反馈未就绪、无效或超时，纵向开度归零（不代表主动急停）。`：起步前速度反馈还没到，出现 1~2 次正常；行驶中持续出现说明 `/chcnav/velocity` 断流。
- `Mission complete: mode=N progress=../.. pose=(..) speed=..`：固定路径赛项的完赛判定已通过。

### 5.3 CAN 与起步门控

`can_interface` 的日志顺序就是起步检查表，对所有赛项一致：

```text
CAN interface opened on 'vcan0'.
GO gate DISABLED: requires 0x211[0] 7->8 then 5.0s (stale 1.0s).
VCU mission mode 4 -> mission mode 'skidpad'.
VCU vehicle state 6.                 # 无人 · 等高压
VCU vehicle state 7.                 # 无人 · 自检中
First devices inspection verdict received (ok=1); 0x210 transmission enabled.
VCU self-check complete (7->8); GO gate opens in 5.0s.   # 8 = 无人 · 自检完成
VCU vehicle state 8.
RES start button pressed -> start command.
```

判读要点：

- `0x210`（控制帧）只有在收到 `/system/devices_inspection` 后才允许发送；`GO gate` 还要求 `0x211[0]` 出现 7→8 后等待 5 s。**门控未开时控制器日志可能完全正常，但车不动**，所以"车不动"第一步永远先查 `can_interface_node.log` 与 `can/fsd2vcu/0x210.log`。
- `Devices inspection published: ok=1` 由 mission_manager 每 1 s 重发一次，是心跳，不是事件。
- `0x301` 心跳从启动即发送，不受门控，可用来判断进程是否活着。
- `0x1E4` 是 RES 结果帧；仿真侧在 `0x301` 超时后会回 `0x1E4=0x10` 触发急停，可用它反查是 FSD 先停还是 VCU 先超时。
- `0x501` 的 Byte1 是 VCU 侧赛项编码，与 `mission_mode` 不是同一套数字，对照第 3 节的表。
- FINISH 后 `0x210` 的 Byte6 会置 1（无人任务已完成）；若日志已到 FINISH 但该字节仍为 0，说明 `can_interface` 没收到状态更新，VCU 侧不会判定完赛。
- 帧文件格式：`<epoch> <direction> <id> [dlc] <bytes...>`，可直接 `awk` 统计频率。

### 5.4 轨迹 CSV 口径

`wuta_logger` 的写入规则决定了"行数"不能直接当"帧数"：

- 只在任务状态离开 IDLE/READY 后开始写；切赛项或文件名已存在时写入 `trajectory/segments/<mission>/<stamp>_N/`；到 FINISH 立即关闭文件，**最后一行不是终点位置**。
- `planned.csv`：`/planning/final_waypoints` 内容变化时才写一帧，`frame_id` 递增。列：`index,lap,x_m,y_m,yaw_rad,target_speed_mps,t_sec,frame_id`。固定路径赛项的 `target_speed_mps` 在路径末段递减到 0，这是刹车点。
- `centerline.csv`：中心线变化时才写一帧。`closed` 表示全局中心线已就绪，`s_m` 为累计弧长，`kappa_1pm` 为曲率（1/m）。只有 trackdrive 和 acceleration 有内容。
- `driven.csv`：每个定位位姿一行。`speed_mps` 来自 `/chcnav/velocity`（INS），不是定位差分速度；`cmd_*` 是**最后一次收到的**控制量，可能过期，用 `cmd_t_sec` 与 `t_sec` 的差值判断新鲜度。`lap` 列仅 trackdrive 会递增。

因此：

- `planned.csv` 行数少不代表规划丢帧，可能路径一直没变。
- `driven.csv` 中 `cmd_*` 在同一值上重复很多行是正常的：控制回路 50 Hz、日志跟随定位频率（约 20 Hz），相邻行的指令变化可能小于 6 位小数。
- `speed_t_sec` / `cmd_t_sec` 明显落后 `t_sec`（>0.2 s）说明该路数据源断流，或时间戳来源不一致。

## 6. 常见故障速查

### 6.1 按症状查

| 症状 | 首查 | 典型证据 | 常见根因 |
| --- | --- | --- | --- |
| 车完全不动，状态已 EXPLORE | `controller_node.log` | 全是 `[inactive/missing/stale input]`，`waypoints=0` | 规划未发布路径；定位未就绪或位姿超时 |
| 车不动，但控制日志有 MPC 行 | `can_interface_node.log` | `GO gate DISABLED`、`0x210` 无帧 | devices inspection 未通过、VCU 未到 state 8 |
| 一直停在 READY | `mission_manager_node.log` | 无 `READY → EXPLORE` | `wait=` 列出的项：gnss / lidar / localization / mode / go |
| 固定路径赛项无路径 | `path_generator_node.log` | `Waiting for fresh valid map localization before anchoring skidpad path.` | 定位未就绪或位姿超过 0.5 s |
| acceleration 方向被拒 | `path_generator_node.log`、`boundary_detector_node.log` | `Acceleration direction rejected: heading delta=..`、`waiting for stable bilateral cone direction` | 锥桶方向与定位朝向偏差 > 0.6 rad，或横向偏移 > 1 m |
| 起步后立即停 | `controller_node.log` | `MPC stopped: path match failed` | 起点与路径不匹配、路径方向相反 |
| 转弯处频繁停 | `controller_node.log`、`centerline.csv` | `curvature exceeds steering limit`、`kappa` 峰值大 | 锥桶配对错误、路径曲率超限 |
| 不闭环、一直 EXPLORE（trackdrive） | `mission_manager_node.log`、建图日志 | 无 `Cone map closed`；`Not enough cones` | 检测缺失、地图质量 FAIL |
| 规划持续抖动（trackdrive） | `planned.csv`、`boundary_detector_node.log` | `planned` 帧数远超同长度运行的 1.5 帧/s 量级；`Using local-frame cone pairing` | 配对不稳、局部/全局中心线来回切换 |
| 到点不 FINISH | 见 6.2 | | |
| 运行记录不完整 | `wuta_logger_node.log` | `Recording ... to ...` 后无更多写入 | 未离开 IDLE/READY（本来就不写）；FINISH 后关闭；SIGKILL 截断 |
| `run.json` 为 failed 但表现正常 | `log/launch.log` | 有 `→ FINISH` | 手动停止晚于 FINISH，状态判定噪声 |

### 6.2 车停了但没 FINISH

这是 skidpad / acceleration 最常见的"失败"，实际是**停车位置超出了 `finish.position_tolerance`**，不是状态机坏了。验证只需比较路径末点与车辆最后位置：

```bash
paste -d' ' <(tail -1 "$RUN/trajectory/planned.csv") <(tail -1 "$RUN/trajectory/driven.csv") \
  | awk -F'[ ,]' '{printf "path_end=(%.2f,%.2f) car=(%.2f,%.2f) dist=%.2f m\n", $3,$4,$10,$11, sqrt(($10-$3)^2+($11-$4)^2)}'
```

把 `dist` 与该赛项 yaml 里的 `finish.position_tolerance` 比较。日志中的三个真实样本：

| 运行 | `dist` | 容差 | 结果 |
| --- | --- | --- | --- |
| `skidpad/20261217_215136` | 0.64 m | 1.0 m | `Mission complete` → FINISH |
| `skidpad/20261217_220145` | 1.40 m | 1.0 m | 车速已为 0，`MPC s=269.26` 顶在路径末端，无 FINISH |
| `acceleration/20261218_171946` | 2.42 m | 0.5 m | 同上，`MPC s=159.70` 顶在末端，无 FINISH |

此时的日志特征是 `MPC s=` 不再增长、`target` 接近 0、`opening=0.000`，且没有 `Mission complete` 行。若 `dist` 在容差内却仍未 FINISH，再查 `speed` 是否高于 `finish.speed_threshold`，以及 `reference.terminal` 是否满足（`horizon` 长期小于总步数）。

### 6.3 trackdrive 到点不计圈

`lap_count` 由 `localization_manager` 基于 x=0 起终线发布，只在 trackdrive 下工作。日志里应有 `Trackdrive lap line armed.`；没有则查 `localization_manager_node.log` 与起终线附近的位姿。仿真侧 `simulation_bridge` 的 `Lap complete ... laps=N` 是独立计时，只能作为对照，不驱动 FINISH。

## 7. 对比两次运行

回归定位的核心是"只变一个东西"，且**只在同一赛项内比较**：

```bash
A=wuta_logs/simulation/trackdrive/20261217_172442
B=wuta_logs/simulation/trackdrive/20261218_172714

diff <(python3 -m json.tool "$A/run.json") <(python3 -m json.tool "$B/run.json")
diff -r "$A/configs" "$B/configs"
```

然后对两次运行跑同一组指标：

```bash
for R in "$A" "$B"; do
  echo "== $R"
  awk -F, 'NR>1{n++; if($6>v)v=$6} END{printf "rows=%d max_speed=%.2f\n", n, v}' \
    "$R/trajectory/driven.csv"
  awk -F, 'NR>1{f[$8]=1} END{print "planned_frames=" length(f)}' "$R/trajectory/planned.csv"
  grep -c "MPC stopped" "$R/log/launch.log" || true
  grep -h "Lap complete" "$R/log/launch.log" | sed -E 's/.*Lap complete: ([0-9.]+ s).*/  sim_lap=\1/'
done
```

对照顺序：`git_commit` → `args` → `configs` → 圈速/速度指标 → 日志差异。固定路径赛项再加一项 6.2 的停车距离。如果代码和参数都相同，问题大概率在感知/建图的随机性（检测噪声、起终线位置），而不是控制。

## 8. 分析记录模板

结论要能被人复核，建议按下面五行留档（提交信息或 issue，不写进本目录）：

```text
运行：<mission>/<run_id>（track=<name>, commit=<sha>）
结果：FINISH / 停在 <state>，<圈数或停车距离>，全程 <T> s
现象：<一句话>，首次出现于 <t>（日志行号）
证据：<节点日志关键行> + <CSV 指标>
结论：<层级> 层的 <具体原因>；复现条件 <配置/参数>
```

## 9. 陷阱清单

- **`latest` 会漂移**：它指向最后启动的运行；分析期间有新运行启动就会换目标。进入分析先固定 `RUN=$(readlink -f wuta_logs/latest)`，或直接写死 run_id。
- **软链接**：`fsd_modules/` 全是符号链接，`find -type f` 找不到；复制日志时用 `cp -L` 或直接取 `ros/`。
- **时间基准**：ROS 日志与 CSV 用 epoch 秒，`run.json` 用本地 ISO 时间。换算：`date -d @1797586035`。
- **截断**：GUI 停止时会在约 2 s 后 SIGKILL，日志尾部可能缺最后几行；`exit_code=143` 是正常停止。
- **status 语义**：`finished` 只说明进程正常退出或日志中出现过 `→ FINISH`；`failed` 多数是未完成即停止。成绩以状态机和圈次为准。
- **map 为空**：truth map 模式下建图结果由 `track_truth_map_publisher` 发布，不一定落盘 `map/cone_map.yaml`；skidpad / acceleration 本来就不建图。
- **configs 不完整**：`configs/fsd/` 用 `find -type f` 抓取 install 里的 yaml，symlink-install 下大部分配置是符号链接，不会被复制，通常只有 localization 有文件。控制/规划参数以仓库 `src/**/config/` + `git_commit` 为准。
- **噪声日志**：`Cannot change mission mode in state N`、`Devices inspection published: ok=1`（1 Hz 心跳）、启动期的 QoS 兼容性提示、`Ignoring negative simulator latency`、起步前一两次 `车速反馈未就绪` 都不影响跑动，不要当根因。
- **日志级别**：`MPC s=...` 与部分 WARN 是节流输出（0.5~2 s），日志时间不等于事件精确时刻；需要精确时间用 `driven.csv`。
- **短运行**：节点链接每 3 s 建立一次，运行不足 3 s 时 `fsd_modules/` 可能为空，且 `trajectory/` 可能没有文件。
- **赛项编码不同**：`mission_mode`（0~4）与 VCU `0x501`（1~6）是两套数字，不要混用。

## 维护约定

出现以下变化时更新本文，而不是在别处补充：

- 运行目录新增文件或子目录（改 `start_simulator.sh` 的目录创建与日志重定向）。
- 节点关键日志行、状态机枚举、CSV 列或写入规则变化（改对应节点源码）。
- 任一赛项的 FINISH 判定、状态序列或固定路径参数变化（`mission_manager`、`controller`、`path_generator`）。
- `simulation_bridge` 计时线或日志格式变化。
