# MPC算法适配方案

# 背景

控制层已经把三个跑动赛项（TRACKDRIVE / SKIDPAD / ACCELERATION）与 EBS 统一到同一个五维 LTV-MPC，但周边仍停留在 Pure Pursuit 时代：

- `pure_pursuit.cpp` 仍被编译、实例化，`PurePursuit::Config` 仍挂在 `MissionConfig` 上，yaml 里仍有四组 `pure_pursuit.*` 参数。这些参数**已经不影响任何输出**，但会误导调参。
- 控制器内部仍留着一整套 PP 专用状态与逻辑：动态前视滤波（`trackdriveLookahead()`，约 60 行）、曲率分位/峰值、目标丢失保持的残留参数（已无读取点）、`progressIndex()` 日志。
- 可视化仍按 PP 语义发布：`/control/target_viz` 里是 `pp_target` 球 + `pp_lookahead` 圆柱（半径 = PP 前视距离），而 MPC 没有"前视点"这个对象。
- 规划层输出仍是"给 PP 跟踪的引导折线"：点距 1 m 且**丢失源顶点**、折线不平滑、速度只有逐点曲率限速、速度剖面的计算范围只有 40 m 地平线。这些在 PP 下靠"看远一点"被抹平，在 MPC 下会直接变成参考曲率阶跃。

本方案把上面四类问题一次收口：**PP 彻底移除、每赛项独立 MPC 参数、规划按 MPC 契约改造、可视化按 MPC 语义重建**，目标是 FSD 与 SIM 连起来能直接跑通整车流程。

# 结论摘要

| 决策 | 内容 |
| --- | --- |
| 唯一控制器 | 三个跑动赛项 + EBS 全部走 MPC；INSPECTION 保持开环正弦，不引入控制器 |
| PP 处置 | 源文件、成员、参数、日志、注释、文档全部删除，不留兼容层 |
| 参数组织 | 顶层 `mpc:` 为基线，`<赛项>.mpc:` 只写差异；`pid`、`finish` 仍按赛项独立 |
| 规划改造 | A 方案：补端点、单点平滑、长窗 120 m、迟滞重切、κ 透传（3.6）；可达性 pass 归 MPC，规划不加；限幅同源关系见 2.5，数值待实测 |
| 目标速度归属 | 只由 `path_generator` 产出（写入 `/planning/final_waypoints`）；`boundary_detector` 删除 `desired_velocity`、不再写速度；`planned.csv` 只有 `phase=run` 记录目标速度，`phase=reference` 写 `nan` |
| 可视化 | `/control/target_viz` 话题名与消息类型不变，内容重构为最终路径箭头（`TRIANGLE_LIST`、按 MPC 处理后速度着色）+ 预测 + 匹配点 + 文本；`/planning/final_waypoints_viz` 删除 |
| 不改 | MPC 的状态、模型、代价、QP、`test_mpc.cpp` 的断言（κ 透传仅动 `MpcPathPoint` 与 `setPath()` 的曲率来源，可视化仅加只读访问器）；`Lane.msg` 定义；`mission_manager` |

# 一、控制层：移除 PP

## 1.1 删除文件

| 文件 | 动作 |
| --- | --- |
| `ros2_ws/src/control/controller/src/pure_pursuit.cpp` | 整文件删除 |
| `ros2_ws/src/control/controller/include/controller/pure_pursuit.hpp` | 整文件删除 |
| `CMakeLists.txt:17` | 从 `add_library` 源列表移除 `src/pure_pursuit.cpp` |

## 1.2 清空数据结构

`include/controller/controller_node.hpp`：

| 行 | 现状 | 处置 |
| --- | --- | --- |
| 15 | `#include "controller/pure_pursuit.hpp"` | 删除 |
| 31 | `PurePursuit::Config pp;`（`MissionConfig` 成员） | 改为 `MpcConfig mpc;` |
| 76 | `std::unique_ptr<PurePursuit> pure_pursuit_;` | 删除 |
| 96 | `double skidpad_lookahead_{2.5};` | 删除 |
| 98-109 | `trackdrive_dynamic_lookahead_`、`trackdrive_lookahead_`、`trackdrive_min_lookahead_`、`trackdrive_curvature_preview_distance_`、`trackdrive_straight_curvature_`、`trackdrive_corner_curvature_`、`trackdrive_lookahead_rate_limit_`、`curvature_percentile_`、`curvature_peak_factor_`、`filtered_trackdrive_lookahead_`、`last_trackdrive_lookahead_time_`、`trackdrive_target_loss_hold_time_` | 全部删除 |

> `trackdrive_target_loss_hold_time_` 在 `controller_node.cpp:273-274` 声明后，全仓已无读取路径，属于死配置，直接删除。`last_valid_trackdrive_cmd_*`（`controller_node.hpp:147-149`）也已确认只在 `controller_node.cpp:330` 被置位、无读取点，一并删除。

## 1.3 清空实现

`src/controller_node.cpp`：

| 行 | 现状 | 处置 |
| --- | --- | --- |
| 115 | `pure_pursuit_ = std::make_unique<PurePursuit>(vp, accel_cfg_.pp);` | 删除 |
| 174-183 | `load_pp_common` lambda | 删除 |
| 221-275 | 四组 `*.pure_pursuit.*` 的 `declare_parameter`，以及 `trackdrive_lookahead_*`、`curvature_*`、`skidpad_lookahead_`、`target_loss_hold_time` | 删除，替换为每赛项 `mpc` 参数加载（见第二节） |
| 276-289 | `cfg->pp.min_lookahead` 等校验 | 删除，MPC 参数校验由 `MpcConfig::validate()` 负责（构造 `MPC`/`MpcReferenceBuilder` 时自动调用）；`path_timeout`、`max_solve_time < 控制周期` 等非 `MpcConfig` 校验保留 |
| 306 | `pure_pursuit_->setConfig(cfg.pp);` | 删除；由 `applyMissionConfig()` 按 `cfg.mpc` 重建 `mpc_config_`/`mpc_`/`mpc_reference_`（见 2.3） |
| 447 | `pure_pursuit_->reset();` | 删除；`isSamePath` 只保留用于重置 `mission_complete_` |
| 714-773 | `trackdriveLookahead()` 整个函数（含曲率分位、峰值、斜率限幅） | 整段删除 |
| 840 | 完赛日志里的 `pure_pursuit_->progressIndex()` | 删除。注意 `publishMissionComplete()` 在 829 行先调用 `resetControlPipeline()`，会清零 `MpcReferenceBuilder` 的 `progress_`，不能在重置后再读；需在 `runMpc()` 成功拍缓存进度（或把日志移到重置前） |
| 844-878 | `publishVisualization(target_x, target_y)`：`pp_target` 球 + `pp_lookahead` 圆柱 | 整体重写，见第四节 |
| 905-911 | `controlLine()` 打印 `target/prog/ld` | 删除 PP 三项，只保留 `state/yaw/v/waypoints/raw/cmd` |

`controlLine()` 只被 `publishZeroCommand()` 调用（该路径没有 MPC 解和参考），不必扩成 MPC 日志格式；`runMpc()` 现有的 `MPC s=... delta=... ax=... target=... opening=... horizon=...`（`controller_node.cpp:622-625`）保留，如需横向偏差可在该行追加 `Δn`（由 `reference.states[0]` 与实测位姿计算，替代原 `ld`）。失败日志仍为 `MPC stopped: <reason>`。

## 1.4 保持不动的部分

- 速度 PID 与 `computeThrottleBrake()`：纵向执行链不变。
- `twist_filter`：目前仅 INSPECTION 使用，保留。
- `runInspection()`（INSPECTION 开环正弦）：保留。
- `brake_bench` 台架时序：保留，属于 ACCELERATION 的执行器测试模式。
- `isSamePath()`：保留，仅用于"路径变化时清除完赛锁存"。

# 二、控制层：每赛项独立 MPC 参数

## 2.1 设计原则

1. **一套算法、四份参数**。算法不分叉，`runMpc()` 只有一条路径；赛项差异全部落在 `MpcConfig` 的数值上。
2. **基线 + 差异覆盖**。顶层 `mpc:` 写公共值（车辆几何、求解器、步长），`<赛项>.mpc:` 只写与基线不同的键。ROS 2 的 `declare_parameter(name, default)` 天然支持这种写法：yaml 有该键就覆盖，没有就用代码里传入的基线值。
3. **每个键必须被声明，并显式拒绝未知键**。ROS 2 默认不会因为 yaml 里多出未声明的键而报错（`automatically_declare_parameters_from_overrides` 默认 false，多余 override 会被静默忽略；现有 `pid.output_limit` 的显式检查就是为此）。因此 `loadMissionConfig()` 加载后要扫描 `get_node_parameters_interface()->get_parameter_overrides()`：凡以 `mpc.`、`<赛项>.mpc.` 开头或含 `pure_pursuit` 的键，若不属于本次声明的键集合就抛异常，避免键名写错或 PP 残留参数悄悄不生效。

## 2.2 代码结构

```cpp
// controller_node.hpp
struct MissionConfig {
  MpcConfig mpc;      // 新增：每赛项独立，默认值来自顶层 mpc.*
  // 以下字段保持现状，不重构成 PidConfig：pid_*、throttle_max_opening、
  // brake_max_opening、has_finish、finish_position_tolerance、finish_speed_threshold
};
```

加载顺序（构造函数里先读 `vehicle`/`control` 与顶层基线，再 `loadMissionConfig(base)`，最后 `applyMissionConfig(configFor(mission_mode_))` 创建 `mpc_`/`mpc_reference_`；删除 `controller_node.cpp:83-84` 的提前构造）：

```cpp
MpcConfig base = loadMpcConfig("mpc");               // 顶层基线，替换 controller_node.cpp:46-74 的直接声明
for (auto &[name, cfg] : missions)                   // 四个赛项
  cfg.mpc = loadMpcConfig(name + ".mpc", base);      // 以 base 为默认值
```

`loadMpcConfig(prefix, base)` 内部对每个字段调用 `declare_parameter(prefix + ".prediction.horizon", base.horizon)`，并在返回前填入由 `vehicle`/`control` 派生的 `wheel_base`、`max_steer`、`max_steer_rate`，返回合并后的 `MpcConfig`。

`MpcConfig` 不包含 `velocity_in_map_frame`、`actuation.speed_error_limit`、`reference.path_timeout`（它们由 `controller_node.cpp:75-77` 直接声明为 `ControllerNode` 成员）。这三个键继续放在顶层 `mpc` 全局加载一次、四赛项共用，不进入 `<赛项>.mpc` 的合并。

## 2.3 切换赛项时的重建

`MPC` 与 `MpcReferenceBuilder` 都在构造函数里持有 `MpcConfig`（`MPC.hpp:35、57` 的构造函数，`cfg_` 在 `MPC.hpp:41、66`，值语义、无 setter），没有 `setConfig`。因此 `applyMissionConfig()` 需要：

```cpp
void ControllerNode::applyMissionConfig(const MissionConfig &cfg) {
  mpc_config_ = cfg.mpc;   // runMpc() 的速度限幅/轴距换算也读这个成员（controller_node.cpp:606-610）
  mpc_ = std::make_unique<MPC>(cfg.mpc);                    // 构造函数内部已 validate
  mpc_reference_ = std::make_unique<MpcReferenceBuilder>(cfg.mpc);
  ...                      // PID 与开度字段照旧
}
```

`runMpc()` 目前每拍都无条件调用 `mpc_reference_->setPath(path, mission.has_finish)`（`controller_node.cpp:571`），重建后下一拍就会用当前 `waypoints_` 重新建参考，无需新增 `path_dirty_` 或路径变化检测。

> 重建只会发生在构造时与赛项切换时（`mission_mode_` 变化，`controller_node.cpp:494-498`），不会每周期发生；`progress` 归零的代价可接受。

## 2.4 yaml 结构

保持现有 `controller_node` → 赛项分组的层级，把 `pure_pursuit` 换成 `mpc`。参数文件仍由 `WUTA-SIM/simulator_bringup/launch/simulator.launch.py:446-450` 以同一份 `controller.yaml` 传入，结构变化**不需要改 launch**：

```yaml
controller_node:
  ros__parameters:
    vehicle: {...}          # 不变
    control: {...}          # 不变
    mpc: {...}              # 基线：沿用 controller.yaml:19-48 的现值，不在本次改动里动数

    acceleration:
      mpc: {}               # 预留差异位；当前全部继承基线
      pid: {...}            # 沿用现值
      finish: {...}

    ebs:
      mpc: {}
      pid: {...}
      finish: {...}

    skidpad:
      mpc: {}
      pid: {...}
      finish: {...}

    trackdrive:
      mpc: {}
      pid: {...}            # 不写 finish：trackdrive 无停车点
```

说明：

- 赛项块只写差异键，未出现的键由 `loadMpcConfig(prefix, base)` 传入的基线值填充（`declare_parameter(name, default)` 的语义）；写错键名不会自动报错，依赖 2.1 的 override 键集合校验兜底。`velocity_in_map_frame`、`actuation.speed_error_limit`、`reference.path_timeout` 只保留在顶层 `mpc` 块，不写进赛项块。
- 现有实现本来就是分组键（`mpc.prediction.*`、`mpc.limits.*`、`mpc.reference.*`、`mpc.solver.*`、`mpc.weights.*`、`mpc.actuation.*`，见 `controller_node.cpp:46-77`），本方案不改键名，只把 `MpcConfig` 内的键从"全局一份"扩成"每赛项一份"。`controller.yaml:19` 已有全局 `mpc:` 块，正是基线所在，不需要新增层级。
- 本次所有数值**保持现状**：上面四个 `mpc: {}` 都留空，任何赛项都不提前写限幅值。哪些参数将来要按测量结果一起改，见 2.5。
- `trackdrive` 没有 `finish` 块，保持现状：该赛项由 `lap_count` 完赛，不依赖 `reference.terminal`。
- 各赛项的 `throttle.max_opening` / `brake.max_opening` 块保持现状，本方案不动；上面只示意 `mpc` / `pid` / `finish` 的变化。

## 2.5 待实测同步的参数清单

本节不预设任何车辆相关数值，实施阶段一律维持现值。这里只记录"测量完成后需要一起改哪些参数"，避免只改控制侧、不改规划侧。

| 控制侧参数 | 现值位置 | 依赖的实测量 | 必须同步的规划侧参数 |
| --- | --- | --- | --- |
| `mpc.limits.max_speed` | `controller.yaml:19-48` 全局 `mpc` 块 | 各赛项目标车速 | `trackdrive.speed.explore.max_velocity` / `trackdrive.speed.race.lap2_max_velocity` / `lap3_max_velocity`；`skidpad.speed.velocity`、`acceleration.speed.velocity`、`ebs.speed.velocity` |
| `mpc.limits.max_accel` | 同上 | 最大纵向加速度 | 无（可达性 pass 只在 MPC 一份，规划不做） |
| `mpc.limits.min_accel` | 同上 | 最大减速度（含制动系统） | 固定几何赛项的停车段长度 |
| `mpc.limits.max_jerk` | 同上 | 执行器响应 | 无 |
| `mpc.actuation.speed_error_limit` | 同上（顶层全局，非 `MpcConfig`） | 速度环带宽 | 无（与各赛项 `pid` 一起标定） |
| `mpc.reference.curvature_window` | 同上 | 重采样点距 / fallback 差分半窗口 | 参数保留作 fallback；3.6 κ 透传落地后仅缺失 κ 的路径使用，本行不再要求与 `resample_spacing` 对齐 |
| `<赛项>.pid.*` | 各赛项 `pid` 块 | 动力与制动响应 | 无 |

两条约束：

1. 控制侧 `min_accel` / `max_accel` / `max_speed` 与规划侧的限速、加减速必须**同源**。只改一侧会让 MPC 把规划给出的速度剖面重新改写（或反过来排不进去）。
2. 每个赛项的 `mpc` 块默认留空、全部继承基线；只有测量确认某赛项确实需要不同限幅时，才在该块里写差异键。

`max_steer` / `max_steer_rate` 不在 `mpc` 块里：它们由 `vehicle.max_steer_angle` 与 `control.max_steering_rate_deg_s` 换算得到（`controller_node.cpp:61-62`），每赛项共用，不要在 yaml 里重复声明。

`visualization.speed_color.max` 只影响配色、不影响控制，但应不低于各赛项 `mpc.limits.max_speed` 的最大值（4.2；当前只有基线 15.0）。

> 现状核对：`acceleration.speed.velocity=25.0` 高于 `mpc.limits.max_speed=15.0`，实际会在 `MpcReferenceBuilder::setPath()`（`MPC.cpp:102`）被截断到 15.0 m/s；后续实测调整任一侧时按上表同步。

## 2.6 失效策略

`runMpc()` 现有的失败路径保持：`MPC stopped: <reason>` → 直接下发全制动开度（`controller_node.cpp:584-595`），不重放上一拍正驱动。PP 遗留的目标丢失保持参数本来就是死配置（`controller_node.cpp:273-274` 无读取点），`PurePursuit::compute()` 当前也未在控制器里调用；删除后运行期失效策略只剩 MPC 这一条，不会有两套策略互相覆盖。

# 三、planning：按 MPC 契约改造（A 方案）

> 规划侧是主要改动面，唯一的例外是 3.6 的 κ 透传（只动曲率来源）。原则：**每个量只算一次，定单一归属**。

## 3.0 单一归属

| 量 | 归属 | 另一边 |
| --- | --- | --- |
| 几何 + 平滑 | `path_generator`，在 resample 之后做一次 | `boundary_detector` 不再各自平滑 |
| 曲率 κ | `path_generator` 计算并随路径发出（3.6） | MPC 读取；缺失时回退到差分 |
| 目标速度 | `path_generator`（写入 `/planning/final_waypoints`，唯一来源） | `boundary_detector` 删除 `desired_velocity`、不写速度；`wuta_logger` 只记录 `final_waypoints` 的目标速度（3.7） |
| 曲率限速包络 | `path_generator` | — |
| 速度可达性（前/后向 pass） | MPC（现状，全仓唯一一份） | `path_generator` 不做 pass |
| 进度 s | MPC 局部投影（需要连续 s 采样） | `path_generator` 的索引只用于切片，加迟滞（3.4） |

## 3.1 重采样补端点

`path_generator_node.cpp:782-787`：

```cpp
// 现状：0..segments-1，且 step==0 被跳过 → 每段端点永不输出
for (int step = 0; step < segments; ++step) {
  if (!output.waypoints.empty() && step == 0) continue;
  ...
}
// 改为：0..segments
for (int step = 0; step <= segments; ++step) {
  if (!output.waypoints.empty() && step == 0) continue;
  ...
}
```

同时删除 `path_generator_node.cpp:789-795` 补末点的代码，避免重复点。

修复后：源顶点（锥桶配对点）一定在输出路径上，相邻点距 = `段长/ceil(段长/spacing) ≤ spacing`，不再出现"顶点被弦切 0.5 m、点距 1.414 m"的现象。

## 3.2 发布前统一平滑

`resampleTrackdriveLane()` 之后插入三点平滑（3 遍，端点固定）：

```cpp
for (int pass = 0; pass < 3; ++pass)
  for (size_t i = 1; i + 1 < pts.size(); ++i)
    pts[i] = 0.25 * pts[i-1] + 0.5 * pts[i] + 0.25 * pts[i+1];
```

- **只在这一处平滑**。`boundary_detector_node.cpp:1096-1104` 对全局冻结中心线已有的那一遍**删除**，否则同一段几何会被平滑两遍、发卡弯内缩叠加到约 0.4 m。
- `computePairedCenterline()` / `computeLocalFrameCenterline()` 出口**不加**平滑；它们的输出同样会经过 `path_generator` 的 resample + 平滑。
- 固定几何路径（`generateSkidpadPath()`、`appendSegment()` 等直接生成的点）是解析圆弧/直线，**不经过 resample，也不平滑**，避免把 9.125 m 圆缩小。
- 平滑对象是 `path_generator` 重采样后的开折线（局部中心线或冻结环线切出的地平线），首尾端点固定、不跨环；删除 `boundary_detector_node.cpp:1096-1104` 的环形平滑后，全局闭环也不再单独按环邻域平滑（每次切出的地平线是开折线，跨环平滑会在切片边界造成不一致）。

## 3.3 长窗口发布

`publishGlobalTrackdriveHorizon()` 现在取 40 m，弯道在 40 m 之外时参考里没有预减速。改为：

| 参数 | 现值 | 新值 |
| --- | --- | --- |
| `trackdrive.global.horizon_distance`（`path_generator.yaml:111`） | 40.0 | **120.0** |

不新增 `profile_window_distance`，不做"算 120 截 40"——直接发布 120 m。

为什么这样就够：MPC 的 `setPath()` 本来就有前后向可达性传播（`MPC.cpp:107-113`），窗口够长它自己会在弯前把速度压下来。QP 只按 `prediction.horizon = 10`、`dt = 0.1 s` 沿 s 采样 1 s，路径变长不影响 QP 规模。

副作用与校核：

- 点距 0.5 m 时 120 m 约 240 点，10 Hz 发布、每点约 150 B 量级，带宽 < 500 KB/s，可接受；RViz 中路径显示变长。
- `distance_cap` 用 `path_length / full_speed_forward_distance`，饱和到 1，不受影响；`confidence_cap` 逐点独立，不受影响。

## 3.4 迟滞重切地平线

**问题**：`extractGlobalTrackdriveHorizon()`（`path_generator_node.cpp:572-645`，打分在 586-627）每周期按最新位姿重选 `best_index`。全局中心线的点距是锥桶配对中点间距（trackdrive.yaml 约 2.5 m），9 m/s 时 `global_progress_index_` 约每秒前进 3~4 点，10 Hz 发布下每 2~3 拍 `best_index` 就会前移 → 输出几何变化 → MPC 的 `same_geometry_`（`MPC.cpp:50-56`）判 false → `reset()` 清空 `matched_` / `progress_` → 下一拍放弃窗口、全量重搜并重过 `heading_gate`。进度跟踪因此每隔约 0.3 s 归零一次，并反复暴露"发卡弯平行分支误匹配"。

**改法**：

- 新增参数 `trackdrive.global.reslice_remaining_distance`，初值 **15.0 m**。
- 把 `extractGlobalTrackdriveHorizon()` 拆成两步：先按现有局部窗口打分推进 `global_progress_index_`（成本可忽略），再计算"当前匹配点到已缓存地平线末端沿全局中心线的剩余距离"；`publishGlobalTrackdriveHorizon()` 持有上一次切出的原始地平线 `last_published_horizon_`：
  - 剩余 **≥ 阈值** → 复用 `last_published_horizon_`，只刷新 `header.stamp`，仍交给 `publishTrackdriveLane()` 重新重采样/算速度剖面（几何逐点完全相同，速度 cap 可刷新）；
  - 剩余 **< 阈值** → 重新切片并替换缓存。
- 全局中心线重新冻结（地图更新 / 质量门限变化）时清空缓存，强制重切。

**收益**：配合 120 m 窗口，重切间隔约 105 m（9 m/s 约 11.7 s），其余周期 `same_geometry_` 保持 true，MPC 的 `progress_` 连续，全窗重搜和 heading gate 风险消失。速度 cap（置信度等）每周期仍可变化——`same_geometry_` 只比较 x、y（`MPC.cpp:48-56`），速度刷新不会触发 `reset()`。

**边界**：转发期间剩余长度从 120 m 降到 15 m；MPC 至少需要 `min_horizon`（0.5 s × 9 m/s ≈ 4.5 m），15 m 留有余量。

## 3.5 固定几何赛项

`appendSegment()` 生成的速度是"段内匀速 + 减速段 `v²` 线性插值（匀减速）"，本身可行，且解析几何不需要平滑。本节只做一件事：**不对末端补零速点**——`controller_node.cpp:576-582` 用 `|path.back() − 实测|` 判停，补点会破坏停点判定（`setPath()` 会合并同位置重复点，但延伸出的新点会改变 `path.back()`）。

可达性 pass 不在这里做（3.0：归 MPC）。

## 3.6 κ 透传

### 传输路径

**采用：`Waypoint.twist.twist.angular.z` = 有符号曲率 κ**。

现状核验：planning/control 里所有对 waypoint 的写入（13 处）都只写 `twist.linear.x`（目标速度）；`angular.x/y/z`、`linear.y/z` 从未被赋值，恒为默认 `0.0`，不存在覆盖已有数据的问题。

为什么是 `angular.z`：

- 绕 z 轴转动是平面内唯一的旋转自由度，曲率是其最直接表述；与 `linear.x = v` 凑成一对运动学量。
- `Waypoint.twist` 是 `TwistStamped`，字段现成，`Lane.msg` 不用改。
- 与 waypoint 同一消息、同一时间戳、下标一一对应，不存在另开话题的同步、丢帧、引用错位问题。
- **写入处必须加注释：这里的 `angular.z` 是曲率 κ（1/m），不是横摆角速度 ω（rad/s）**。两者关系 ω = v·κ；若发 ω，车速为 0 时会退化（发车/停点），而 MPC 前馈 `δ = atan(Lκ/cosβ)` 在零速也需要 κ，因此发 κ。

`pose.orientation` 不可用作载体：各发布者写法不一致——`boundary_detector_node.cpp:473/701/1354` 写的是单位四元数 `w = 1.0`（yaw = 0），只有 `285-286/1114-1115` 与 `path_generator_node.cpp:757-760` 的 resample 才写真实 yaw；且朝向里没有 κ，仍需再差分一次。

`linear.y/z` 同样为空，但“横向/垂向速度”表达曲率语义错误；`angular.x/y` 对应横滚/俯仰，平面不适用。

备选（不推荐）：

| 方案 | 问题 |
| --- | --- |
| `Lane.msg` 新增 `float64[] curvatures` | 要改消息定义并重编 `autoware_msgs`，所有发布者都要填 |
| 另开 `/planning/curvature` 话题 | 多一路消息，需要按时间/点位对齐，迟滞重发时也要同步维护 |

### 写入端

- **必须写有符号值**：左转为正，与 MPC 的 `(heading[b] − heading[a]) / Δs`（`MPC.cpp:99`）同号。有符号 Menger 公式：`κ = 2·((p_i − p_{i-1}) × (p_{i+1} − p_i)) / (a·b·c)`（二维叉积，逆时针/左转为正）。
- TRACKDRIVE：`applyTrackdriveSpeedProfile()` 里已经算了 Menger 曲率，去掉 `std::abs` 得到有符号值写入 `angular.z`（限速仍用绝对值），不增加计算量；首尾点退化时写 0 走 fallback。
- 固定几何：skidpad 圆 r=9.125 m 对应 κ=±1/9.125（左右圆符号相反），直线段 0；或生成后统一调用一次 `assignCurvature(lane)`（用同一有符号公式）。

### MPC 侧与 fallback

| 位置 | 改动 |
| --- | --- |
| `MPC.hpp` `MpcPathPoint` | 增加 `double kappa{0.0};`（默认 0 视作"未提供"） |
| `MPC.cpp` `setPath()` | 若 `|p.kappa| > 1e-6` → `curvature_[i] = p.kappa`；否则走现有 `curvature_window` 差分。`path_.push_back(p)` 会连同 `kappa` 一起拷贝；合并重复点时同步处理 `kappa`（取非零值或两者一致） |
| `MPC.cpp` `sample()` / `build()` | **不动**：只读写 `curvature_` 数组，来源切换对它们透明 |
| `controller_node.cpp:569` | 构造 `MpcPathPoint` 时多填 `wp.twist.twist.angular.z` |
| `curvature_window` 参数 | 保留，但语义变为"仅 fallback 时使用" |

为什么用"0 即未知"而不是 NaN / 标志位：

- 所有现有发布者（固定几何、外部脚本、历史测试）未填 `angular.z` 时默认就是 0.0。若把 0 当"直线"，skidpad 圆弧会被当成直道、前馈归零；按"0 视为缺失、回退差分"处理，直线场景回退差分结果也是 ~0，语义一致且无副作用。
- 不需要额外字段、不改消息定义。

风险：符号写反会让前馈反向，属于强反馈错误；单测必须覆盖"左弯 κ>0、右弯 κ<0、0 回退差分"三条。

## 3.7 yaml、日志与注释

| 文件 | 参数 | 现值 | 新值 |
| --- | --- | --- | --- |
| `path_generator.yaml` | `trackdrive.path.resample_spacing` | 1.0 | 0.5 |
| `path_generator.yaml` | `trackdrive.global.horizon_distance` | 40.0 | 120.0 |
| `path_generator.yaml` | `trackdrive.global.reslice_remaining_distance` | — | 15.0（新增） |
| `boundary_detector.yaml` | `desired_velocity` | 7.0 | **删除**：同步删掉 `boundary_detector_node.hpp:70` 成员、`boundary_detector_node.cpp:77` 声明与 `474/702/1116/1355` 四处写入；直接删干净，不保留占位赋值，也不新增解释性注释 |
| `boundary_detector.yaml` | `lookahead_distance` | 15.0 | 值不动，**注释**从"大于 PP 14 m 前视"改为"覆盖 MPC 8 m 匹配窗与本车当前速度下约 0.5 s 的路径，且不能跨过发卡弯对侧锥桶" |

`boundary_detector.yaml` 的 `global_max_segment_length` 保持 10.0 不动：它是候选点排序允许的最大相邻间距，不做插值细分；改小既不加密点，又可能在锥桶间距 3~5 m 的稀疏赛段断开全局闭环。

### wuta_logger 日志口径

`planned.csv` 的目标速度只保留 `phase=run` 一个来源，不再依赖 `boundary_detector`：

- `phase=run`：来自 `/planning/final_waypoints` 的 `waypoint.twist.twist.linear.x`，即 `path_generator` 的规划目标速度，保持不变。
- `phase=reference`：只保留几何（x/y/yaw/时间戳）用于与全局中心线对照，`target_speed_mps` 固定写 `nan`；`writePlannedFrame()`（`wuta_logger_node.cpp:241-248`，当前直接输出 `linear.x`）按 `phase` 分支输出，沿用 `driven.csv` 已有的非有限值 `nan` 方式，不依赖 `/planning/centerline` 的 `twist.linear.x`。
- `planned.csv` 表头与列数不变；分析目标速度时按 `phase=="run"` 过滤。
- `boundary_detector` 删除 `desired_velocity` 后，`/planning/centerline` 的 `twist.linear.x` 为消息默认值 0，`wuta_logger` 不再读取它作为日志速度。

## 3.8 明确不做

- 不在 `path_generator` 加前后向 pass（可达性归 MPC）。
- 不改固定几何路径生成、停点判据。
- 不改 `Lane.msg`。
- 不改 MPC 的状态、模型、代价、QP；κ 透传（3.6）只动 `MpcPathPoint`、`setPath()` 的曲率来源和 `controller_node.cpp:569` 的字段填写；可视化（4.2）只给 `MpcReferenceBuilder` 加只读访问器。

# 四、可视化重构

## 4.1 现状问题

| 位置 | 内容 | 问题 |
| --- | --- | --- |
| `controller_node.cpp:844-878` | `pp_target` 球（位置取 `reference.states[1]`）+ `pp_lookahead` 圆柱（半径取 `pure_pursuit_->lookaheadDistance()`） | 圆柱是纯跟踪的对象，MPC 里不存在；球只有 1 个点，看不出参考/预测差异 |
| `controller_node.cpp:905-911` | 日志打印 PP 的 `targetIndex/progressIndex/lookaheadDistance` | 与 MPC 无关，删 PP 后无法编译 |
| `path_generator` 的 `publishVisualization(lane, r,g,b)` 与 controller 的 `/control/target_viz` | 同一段规划路径画了两遍（`/planning/final_waypoints_viz` 单色折线 + 控制侧前视点） | 规划与控制协作出的是同一条最终路径，两路画同一几何既重复又难分辨；且都看不出 MPC 加工后的真实速度 |
| RViz | `WUTA-SIM/simulator_bringup/rviz/wuta_simulator.rviz` 同时挂 `/planning/final_waypoints_viz` 与 `/control/target_viz` | 两路合并为一路 |

## 4.2 最终路径由 control 统一发布（沿用 `/control/target_viz`）

设计决定：最终路径只在控制侧画一次。话题名与消息类型不变（`visualization_msgs/MarkerArray`，`frame_id = map`）；`/planning/final_waypoints_viz` 删除（见 4.3）。

### 内容

| 命名空间 | 类型 | 内容 | 作用 |
| --- | --- | --- | --- |
| `path` | `TRIANGLE_LIST` | 沿 MPC 加工后的参考路径发布的贴地小箭头（chevron），按 **MPC 处理后的速度**着色 | 一条路径同时表达几何与“真正被跟踪的速度”：已过 `max_speed` 截断与前后向可行性 pass，是规划与 MPC 合作的最终结果 |
| `prediction` | `LINE_STRIP` | `result.prediction`（橙） | MPC 按解出的 (δ, ax) 推演出的未来 1 s；与 `path` 的偏离就是跟踪误差来源 |
| `matched` | `SPHERE` | `reference.states[0]`（绿） | 当前匹配点（进度 s 的位置）；一旦跳变基本可判定路径匹配异常 |
| `info` | `TEXT_VIEW_FACING` | `s`、`Δn`、`δ`、`ax`、`v_ref`（白） | 把 `MPC s=` 日志里的关键量搬到画面上 |

原方案中的 `reference` LINE_STRIP 取消——全程箭头已覆盖它；`pp_target` / `pp_lookahead` 直接消失。

### 箭头画法

- 单个 `TRIANGLE_LIST` marker（`ns = path`、`id = 0`、`action = ADD`、`frame_id = map`、`pose` 单位、`scale = (1,1,1)`，点为 map 绝对坐标）；用 `points` + `colors` 逐顶点填色。**`colors` 长度必须与 `points` 一致**，否则 RViz 整条按单色渲染。
- 采样起点 = `reference.progress`（每拍随车滑动，像 AR 投影贴合当前参考）；沿 arc 每 `spacing` 取一点，到 `progress + max_distance` 或路径末端为止。注意 `MpcReferenceBuilder::build()` 失败（如 `path match failed`）时提前返回，`MpcReference.progress` 保持默认 0，不能拿失败结果重绘；控制循环只在成功解时才调用 `publishVisualization()`，失败分支不重发 `path`，RViz 中保留上一帧箭头/匹配点，箭头停住本身就是故障信号。
- 每个箭头 2 个三角形、6 个顶点（chevron 形）：

```text
tip   = p + (L/2)·d
left  = p − (L/2)·d + (W/2)·n
right = p − (L/2)·d − (W/2)·n
notch = p − (L/4)·d
tri1  = (tip, left, notch)   tri2 = (tip, notch, right)
d = (cos yaw, sin yaw), n = (−sin yaw, cos yaw), z = arrow.z
```

- 颜色：速度在 `[speed_color.min, speed_color.max]` 线性插值到 蓝 → 青 → 绿 → 黄 → 红；同一箭头的 6 个顶点同色。

### yaml（顶层 `visualization:`，四赛项共用）

```yaml
controller_node:
  ros__parameters:
    visualization:
      enabled: true
      publish_rate_hz: 10.0      # 节流：原来每拍 50 Hz 判断订阅数，箭头变多后不必跟 50 Hz
      arrow:
        spacing: 2.0             # m，箭头间距（密度）
        max_distance: 60.0       # m，从当前匹配点向前的覆盖范围
        length: 0.70             # m
        width: 0.36              # m
        z: 0.05                  # m，离地高度，避免与地面 z-fight
      speed_color:
        min: 0.0                 # m/s，→ 蓝
        max: 15.0                # m/s，→ 红
      prediction:
        color: [1.0, 0.45, 0.0]
      matched:
        radius: 0.15
```

`controller_node.cpp` 新增 `loadVisualizationConfig()`（与现有参数声明同区域），`enabled = false` 时 `publishVisualization()` 直接返回。`speed_color.max` 只影响配色、不影响控制，但应不低于各赛项 `mpc.limits.max_speed` 的最大值，见 2.5。

### 代码改动

| 位置 | 改动 |
| --- | --- |
| `MPC.hpp` `MpcReferenceBuilder` | 新增只读访问器，暴露 `setPath()` 已算好的 `path_`（x,y）、`arc_`、`heading_`、`speed_`（`finalPath()` 返回只读结构，或几个 `const&` getter）。**只加读接口，不改任何计算** |
| `controller_node.hpp:74`、`controller_node.cpp:844-878` | 重写 `publishVisualization()`：入参由 `(double target_x, double target_y)` 改为 `(const MpcReferenceBuilder &, const MpcReference &, const MpcResult &)`；删 `pp_target` / `pp_lookahead` |
| `controller_node.cpp:626-627` | 调用点改传新入参，并按 `publish_rate_hz` 节流；无订阅者仍直接返回 |
| `controller_node.cpp` 失败分支（`!result.success` 早退） | 对 `prediction` 命名空间发 `DELETEALL`，不残留上一帧预测线 |

要点：

- `prediction` 只在 `result.success == true` 时发布；失败时 `DELETEALL`——判断 QP 失败最直接的手段。
- `matched` 与 `path` 起点重合，不需要另外画车。
- `finalPath` 为空（未建立参考）时对 `path` 发 `DELETEALL`；匹配/QP 失败时只删 `prediction`，保留上一帧 `path`/`matched` 以便看出停在哪一段。

## 4.3 规划侧可视化

| 话题 | 改动 |
| --- | --- |
| `/planning/final_waypoints_viz` | **删除**：发布者（`path_generator_node.cpp:214-215`）、实现 `publishVisualization()`（`:1105-1132`）、5 处调用（`:398/442/455/555/569`）、声明与成员（`.hpp:72、182`）。最终路径统一由 4.2 的 control 侧箭头表达 |
| `/planning/centerline_viz` | 不变（未平滑的原始配对中心线，属另一层级调试信息） |
| `/planning/driven_trajectory_viz` | 不变（实际行驶轨迹） |
| 新增速度剖面话题 | 不需要；速度着色在 4.2 的箭头上 |

## 4.4 RViz 配置

`WUTA-SIM/simulator_bringup/rviz/wuta_simulator.rviz`：

1. 删除 `Final Waypoints` 显示项（218-229 行，话题 `/planning/final_waypoints_viz`）；
2. 保留 `Control Target`（206-217 行，话题 `/control/target_viz`），`Namespaces` 保持空以显示四组；名称可改为 `MPC Path / Target`；
3. `TRIANGLE_LIST` 的逐顶点颜色由 `colors` 决定，`MarkerArray` 显示项不需要改 `Color Transformer`。

FSD 仓库内目前没有 RViz 配置（`find . -name "*.rviz"` 只命中感知调试配置），因此只需要看 SIM 这一处。

# 五、文档与注释清理

| 文件 | 位置 | 处置 |
| --- | --- | --- |
| `WUTA-FSD/README.md` | 39、75 行附近 | 把"Pure Pursuit / 前视"描述改为"MPC 循迹" |
| `WUTA-FSD/ros2_ws/docs/节点话题速查表.md` | controller/path_generator 段、数据流 ASCII（101 行） | 101 行“Pure Pursuit 前视 + 纵向 PID”改为 MPC；`/control/target_viz` 话题名不变，补充 `path`/`prediction`/`matched`/`info` 四组说明；该表未列 `/planning/final_waypoints_viz`，无需删除（`path_generator` 行可保持只列 `final_waypoints`） |
| `WUTA-FSD/docs/FSD系统-模块详解与通信链路.md` | §1.1 职责表（24 行）、§2.9 boundary 说明（306 行）、§2.10 Trackdrive 速度表（330、336、344 行）、§2.11 控制器算法（369、374 行）、§五 排障速查 | §2.10 速度改为 6.0/7.0/9.0；§2.11 整节重写为 LTV-MPC（模型、ADMM、约束、失败策略）；删 `/planning/final_waypoints_viz` 与 `lookahead_distance` 的 PP 前视注释；`/control/target_viz` 描述改为 MPC 可视化；排查表里"前视距离"相关行删除 |
| `docs/explanation/ARCHITECTURE.md` | 11、26、102、103、150、156、309、310、311 行 | 控制层描述改为 MPC；102/309 的 40 m 与参数说明同步为 120 m/新参数；150 删 `/planning/final_waypoints_viz`；156/311 的 `target_viz` 与 PP 参数项改为 MPC；310 行 `wuta_logger` 说明补上 `planned.csv` 的 `target_speed` 仅 `phase=run` 有效、`phase=reference` 为 `nan` |
| `ros2_ws/src/control/controller/README.md` | 3、54、116 行 | 主体已是 MPC 描述，只需删掉“已移除 MPC / Pure Pursuit 切换”这类历史提及，不必重写 |
| `controller.yaml` 各赛项 | 59-66、90-97、115-120、138-151、163 行 | 整块替换为 `mpc`；删除 163 行 `target_loss_hold_time`；删除"前视"注释；新增顶层 `visualization:` 块（4.2） |
| `path_generator.yaml` | 5 行注释 | 注释里去掉 `/planning/final_waypoints_viz`，只保留 `/planning/driven_trajectory_viz` |
| `WUTA-SIM/simulator_bringup/README.md` | 341-342 行及下方说明段 | 删 `/planning/final_waypoints_viz`；`/control/target_viz` 改为“最终路径 + MPC 预测”；同步删/改下文“Final Waypoints 显示 path_generator 的当前目标路径”一句 |
| `WUTA-SIM/simulator_bringup/docs/development.md` | 22-25 行 | 删 `Final Waypoints` 一行 |
| 根目录 `README.md`、`docs/how-to/DEVELOPMENT.md` | `README.md:193-194`、`DEVELOPMENT.md:224` | 删 `Final Waypoints`；路径调试改看 `/control/target_viz` 与 `/planning/driven_trajectory_viz` |

# 六、测试与验收

## 6.1 构建与单测

```bash
colcon build --packages-select controller path_generator boundary_detector wuta_logger
colcon test --packages-select controller && colcon test-result --verbose
```

- `test_mpc.cpp` 的断言不得修改，必须全部通过；3.6 κ 透传需为 `MpcPathPoint::kappa` 补默认值与新用例（左弯 κ>0、右弯 κ<0、κ=0 回退差分）。
- 验证 2.1 的未知键校验：yaml 残留 `*.pure_pursuit.*` 或把 `mpc.limits.max_speed` 拼错时节点启动应抛异常，而不是静默使用默认值；正常配置下启动日志打印的各赛项 `max_speed`/`min_accel` 摘要与预期一致。
- 验证 `desired_velocity` 清理：`grep -rn "desired_velocity"` 在 FSD/SIM 源码与配置中无命中；`planned.csv` 中 `phase=run` 行 `target_speed_mps` 为正常数值，`phase=reference` 行为 `nan`。

## 6.2 端到端

| 脚本 | 用途 | 关注点 |
| --- | --- | --- |
| `test/ros_mpc_smoke.py` | 单节点直线参考 | 启动不再因 `pure_pursuit` 参数缺失而报错 |
| `test/ros_mpc_sim_smoke.py` | SIM 联跑 | `MPC s=` 日志正常、无 `MPC stopped` |
| `simulator.launch.py` | 整车 | 四个赛项分别跑一轮，`/control/target_viz` 四组命名空间在 RViz 正常显示；箭头按速度渐变、无 `final_waypoints_viz` 残留 |

## 6.3 赛项级验收

| 赛项 | 指标 | 判据 |
| --- | --- | --- |
| TRACKDRIVE | 无匹配失败 | 日志不出现 `path match failed` / `reference shorter than minimum horizon` |
| TRACKDRIVE | 转向平滑 | `delta` 相邻拍变化量在弯道不出现连续饱和 |
| SKIDPAD | 横向精度 | 圆上横向偏差 < 0.15 m，交叉点后不振荡 |
| ACCELERATION | 速度达标 | 75 m 处达到 `mpc.limits.max_speed`（现状 15.0 m/s；规划目标 25.0 当前被其截断） |
| EBS | 过线速度 | 25 m 线处 ≥ 11.11 m/s（40 km/h） |
| 全部 | 停点 | 固定路径停点误差 ≤ `finish.position_tolerance` |

# 七、实施顺序

| 步骤 | 内容 | 可独立验证 |
| --- | --- | --- |
| 1 | 删 PP：文件、成员、参数、日志、CMake | `colcon build` 通过，单测通过，MPC 行为不变 |
| 2 | 每赛项 `mpc` 参数：结构、加载、重建、yaml、未知键校验 | 启动后打印各赛项 `MpcConfig` 摘要与 yaml 一致；残留 PP 键/拼错键会抛异常 |
| 3 | planning 3.1 + 3.2 + 3.7（补端点、平滑、删 `desired_velocity`、`wuta_logger` reference 速度写 `nan`） | 相邻点距无 2× 尖峰；路径穿过源顶点；`planned.csv` 仅 `phase=run` 有目标速度，`phase=reference` 为 `nan` |
| 4 | planning 3.3 + 3.4（长窗 120 m、迟滞重切） | 参考速度序列单调可导、无 `ax` 贴边；`MPC s=` 中 progress 连续，重切间隔约 11 s |
| 5 | κ 透传（3.6）：planning 写入 `angular.z`、MPC `MpcPathPoint`+`setPath` 读取/fallback、单测 | 同一条路径下 MPC 的 `curvature_` 与规划输出一致；删掉 `angular.z` 后回退差分，行为与步骤 4 一致 |
| 6 | 可视化：删 `final_waypoints_viz`、重写 `/control/target_viz`（`TRIANGLE_LIST` 箭头 + MPC 速度着色 + 预测/匹配/文本）、RViz 配置 | RViz 四组命名空间正常；箭头按 MPC 处理后的速度渐变；无 `pp_target` / `pp_lookahead` / `Final Waypoints` 残留 |
| 7 | 文档与注释 | 全仓 `grep -rn "pure_pursuit\|Pure Pursuit\|前视距离\|动态前视\|预瞄\|desired_velocity"` 仅命中历史提交说明（“全局前视段”这类地平线描述可保留或统一改称“局部地平线”） |

步骤 1、2 可以合为一个提交（控制层去 PP + 参数化），步骤 3、4 合为规划提交，步骤 5 单独一个提交（回滚后自动回退差分），步骤 6、7 分开。

# 八、风险与回滚

| 风险 | 影响 | 应对 |
| --- | --- | --- |
| 每赛项重建 `MPC` 导致 `progress` 归零 | 赛项切换后第一拍重新匹配 | 只在构造与 `mission_mode_` 变化时触发；`runMpc()` 每拍无条件 `setPath()`，重建后下一拍即恢复参考 |
| 限幅数值尚未实测 | 参考速度与车辆实际能力可能脱节 | 按 2.5 清单在测量完成后统一同步控制侧与规划侧，不在实施阶段填数 |
| 点距 1.0→0.5 m + 窗口 40→120 | 地平线约 240 点、单帧约 30–40 KB | 10 Hz 下带宽 < 500 KB/s，可接受；RViz 路径显示变长 |
| 迟滞重切转发期间剩余前瞻缩短到 15 m | 接近 `min_horizon` 时报 `reference shorter than minimum horizon` | 15 m ≫ 4.5 m（9 m/s × 0.5 s），余量充足 |
| κ 透传符号写反 | 转向前馈反向 | 单测覆盖左/右/0 三场景；fallback 在字段缺失时自动生效 |
| 平滑使路径内缩 0.2 m | 极限弯余量减少 | 相对 1.5 m 半宽安全；若实测擦锥，可把遍数降到 2 |
| 删 `final_waypoints_viz`、重构 `target_viz` | 旧 RViz 配置留下一个空显示项 | 同步删 `wuta_simulator.rviz` 的 `Final Waypoints` 项；`target_viz` 话题名不变，`Marker Namespace` 留空 |
| `TRIANGLE_LIST` 逐顶点着色依赖 `colors` 与 `points` 等长 | 着色失效或整条单色 | 构造时保证等长；RViz 实测确认，必要时填 `marker.color` 兜底 |
| 箭头起点跟 `reference.progress` | 匹配/QP 失败时 `reference.progress` 可能为 0，不能拿失败结果重绘 | 失败分支不重发 `path`，RViz 保留上一帧箭头/匹配点；箭头停住本身就是匹配异常的直观信号 |
| 删除 `desired_velocity` 后 reference 行 `target_speed_mps` 变为 `nan` | 外部脚本若把该列强转数值/按行混合分析可能失败或误判 | 与 `driven.csv` 的 `nan` 约定一致；目标速度分析按 `phase=="run"` 过滤；列数/列名不变 |

回滚点：步骤 1 与 2 是纯控制层改动，可单独 revert 而不影响规划；步骤 3、4 也可独立回滚（规划仍能输出合法 `Lane`，只是质量退化）；步骤 5 回滚后规划不再写 `angular.z`，MPC 因 fallback 自动回到差分曲率。

# 九、不在本次范围

- MPC 模型升级（曲向坐标、MPCC、终端速度约束）。
- `Lane.msg` 新增曲率字段（κ 走 `Waypoint.twist.angular.z`，见 3.6）。
- `mission_manager` 的状态机与定位逻辑。
- SIM 侧控制器或车辆模型改动（仅 RViz 配置随可视化调整）。
- INSPECTION / brake bench 的行为调整。
