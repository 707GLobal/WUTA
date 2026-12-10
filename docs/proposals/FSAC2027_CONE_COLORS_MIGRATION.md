# FSAC 2027 锥桶颜色方案改造指南（FSD + SIM）

本文给出 2027 赛季动态项目锥桶颜色方案的改造清单。**本方案采用仿真真值捷径**：
赛道 YAML 的坐标和颜色直接发布到 `/mapping/cone_map`，`boundary_detector` 按新语义
生成中心线；相机、融合、建图、颜色注入等感知相关章节只作保留说明，暂时跳过。
当前仓库仍按 2026 方案运行（红左、蓝右、黄/橙为独立标记），升级后语义变为
**蓝左、黄右、红起终区、橙起终线**。

- 适用范围：`WUTA-FSD/`、`WUTA-SIM/`、`docs/`
- 相关文档：[系统架构与接口](../explanation/ARCHITECTURE.md)、
  [开发与运行指南](../how-to/DEVELOPMENT.md)
- 建议分支：`feature/fsac2027-cone-colors`

---

## 0. TL;DR

1. **枚举数值不变**：`RED=0, YELLOW=1, BLUE=2, ORANGE=3, UNKNOWN=4` 保持原样，
   但**语义和左右角色全部改变**。不要改 `Cone.msg` 的常量值。
2. **本方案走仿真真值捷径**：`use_track_truth_map:=true`，绕过 `lidar_detection` /
   `cone_map_builder`，把赛道 YAML 的坐标和颜色直接发布到 `/mapping/cone_map`。
   默认启动参数同步改为该模式；相机、后融合、模拟颜色注入在本方案中不启用。
3. FSD 侧本方案只需要改颜色语义的消费端：
   - `boundary_detector`：`blue=左 / yellow=右`，red/orange 不参与中心线；
   - `mission_manager`：闭环日志改为 blue/yellow，质量直接消费真值地图写出的 PASS。
4. SIM 侧：
   - 赛道 YAML 只做颜色键迁移，**坐标完全不变**；
   - `track_truth_map_publisher` 在闭环时补写 `quality_ok=true`；
   - 删除 `start_simulator.sh` 里 2026 的颜色转换。
5. 感知相关改动（相机四类重训、LW-DETR、`detection_fusion`、`cone_map_builder`
   质量门槛与 y 符号兜底、`simulated_cone_colorizer`）**本方案暂时跳过**，
   文档保留对应章节，等恢复真实感知/实车时再做。

---

## 0.1 当前实现现状（2026-12-10）

迁移尚未开始，运行时仍是 2026 方案：红=左、蓝=右，黄/橙为独立标记。

**本方案范围**

- 只做“仿真绕感 + 颜色迁移”：`use_track_truth_map:=true`，YAML 坐标/颜色直发
  `/mapping/cone_map`，`lidar_detection`、`cone_map_builder`、相机、融合、
  `simulated_cone_colorizer` 都不启动；
- 感知相关章节（§2.2/§2.3/§2.4、§3.3.3/§3.3.5、§4）标注为“暂时跳过”，
  保留给恢复真实感知或实车时使用；
- 赛道坐标一律不动。

**FSD 代码**

| 模块 | 现状 |
| --- | --- |
| `wuta_msgs` | 枚举 `RED=0/YELLOW=1/BLUE=2/ORANGE=3/UNKNOWN=4`，注释仍按 2026 语义（red=左边界、blue=右边界、yellow/orange=标记） |
| `boundary_detector` | `red_cones=左`、`blue_cones=右` 配对；黄/橙不参与中心线 |
| `cone_map_builder` | 质量门槛为 `min_red_cones` / `min_blue_cones` / `min_map_color_balance`，结果写入 `ConeMap.quality_ok`；`assign_colors` 按传感器系 `y>=0→RED`、`y<0→BLUE` 兜底 |
| `mission_manager` | 只消费 `ConeMap.quality_ok`，不做颜色数量判断 |
| `localization_manager` | 负责定位门槛与 `/system/lap_count`，与颜色语义无关 |
| `camera_detection` | `COLOR_NAMES=(red, yellow, blue, orange, unknown)`；默认 `model_path` 为 `yolov8sp2-int8.engine`，类别为 `0:red, 1:yellow, 2:blue`，无 orange 类；`yolo.py` 的 Python LW-DETR 后端与 `lwdetr_tensorrt_node.cpp` 的 C++ LW-DETR 后端都硬编码 3 类，橙色概率恒为 0 |

**仿真赛道**（`WUTA-SIM/perception_simulation/tracks/`）

| 文件 | 当前颜色分组 |
| --- | --- |
| `trackdrive.yaml` | `blue_cones=191`、`yellow_cones=191`、`orange_cones=2`（SIM 旧约定：蓝左/黄右） |
| `external_fsd_dataset_track_1..9.yaml` | `blue_cones` + `yellow_cones` 两组，例如 track6 为 75/74 |
| `skidpad.yaml` | `red_cones=29`、`blue_cones=29`、`yellow_low_cones=4`、`yellow_high_cones=4` |
| `acceleration.yaml` | `red_cones=14`、`blue_cones=14`、`yellow_low_cones=42`、`yellow_high_cones=0` |

**颜色进入 FSD 的路径**

- `start_simulator.sh` 只对含 `yellow_cones` 的赛道做一次性转换 `blue→red`、`yellow→blue`，写入 `configs/sim/track.yaml`；`skidpad` / `acceleration` 使用 `yellow_low_cones` / `yellow_high_cones`，不触发该转换。
- 默认链路不消费 YAML 颜色：`lidar_detection` 全部输出 `COLOR_UNKNOWN`，建图按传感器系 y 符号猜红/蓝；YAML 颜色只用于 RViz 真值 marker、`track_truth_map_publisher`（`use_track_truth_map=true`）和 `simulated_cone_colorizer`（`use_simulated_cone_colors=true`）。
- SIM 加载器与真值/颜色节点已支持 `yellow_cones`、`yellow_low_cones`、`yellow_high_cones`、`orange_cones` 键，迁移时无需改加载逻辑，只需改文件内容与语义。
- 计圈线与颜色解耦：`simulation_bridge._timing_spec()` 硬编码 acceleration `0→75 m`、skidpad 与 trackdrive `x=0`（trackdrive 半宽 1.75 m），不读取锥桶颜色。本次不改赛道坐标，这些线保持不变；以后若调整赛道几何（例如新增起终线橙锥），必须同步更新。
- 真值捷径现状：`use_track_truth_map` 默认 `false`。开启后 `track_truth_map_publisher`
  按 `mapping_laps` 把 `is_closed` 置 true，但**从不写 `quality_ok`**；而
  `mission_manager` 的 RACE 门控要求 `map_closed && map_quality_ok`，所以当前真值模式
  会停在 MAPPING_DONE。本方案必须让真值地图在闭环时直接写 `quality_ok=true`。

**尚未完成**

- 赛道 YAML 未改成 2027 四色角色；
- `boundary_detector` 仍是红左/蓝右配对；
- `track_truth_map_publisher` 闭环时不写 `quality_ok`；
- 默认 `use_track_truth_map` 仍为 false，尚未切到真值模式；
- `start_simulator.sh` 的旧颜色转换逻辑仍在，迁移后必须删除或重写；
- 相机四类模型、LW-DETR、`cone_map_builder` 门槛、颜色注入等感知项本方案跳过。

---

## 1. 新规则与颜色语义

### 1.1 物理规范

| 用途 | 颜色 | 尺寸（底×底×高） | 反光/条纹 | 位置 |
| --- | --- | --- | --- | --- |
| 发车线与收车线 | 橙色 | 约 0.35 × 0.35 × 0.70 m | 双反光条 | 起终线横跨赛道 |
| 起点与终点区域 | 红色 | 约 0.20 × 0.20 × 0.30 m | 单反光条 | 起终线前后区域 |
| 赛道左边界 | 蓝色 | 约 0.20 × 0.20 × 0.30 m | 单反光条 | 沿行驶方向左侧 |
| 赛道右边界 | 黄色 | 约 0.20 × 0.20 × 0.30 m | 黑色条纹 | 沿行驶方向右侧 |

> “左/右”始终按**车辆局部行驶方向**判断，闭环赛道不能按 map 的 y 正负统一分组。

### 1.2 代码与消息中的语义

| 用途 | 2026 旧方案 | 2027 新方案 | `Cone` 常量 | `ConeMap` 分组 |
| --- | --- | --- | --- | --- |
| 左边界 | 红色 | **蓝色** | `COLOR_BLUE = 2` | `blue_cones` |
| 右边界 | 蓝色 | **黄色** | `COLOR_YELLOW = 1` | `yellow_cones` |
| 起点/终点区域 | 无专用，黄色标记 | **红色** | `COLOR_RED = 0` | `red_cones` |
| 起终线 | 橙色标记 | **橙色（大号双条）** | `COLOR_ORANGE = 3` | `orange_cones` |
| 未确认 | 未知 | 未知 | `COLOR_UNKNOWN = 4` | `unknown_cones` |

**关键提醒**

- `COLOR_RED` 仍然是 0，但**不再表示左边界**；任何“红左”的代码都必须改。
- `COLOR_YELLOW` 仍然是 1，但**从独立标记变成右边界**；不能再在边界配对中忽略。
- `COLOR_ORANGE` 仍然是 3，但**从普通标记变成起终线大锥**；仍不参与边界配对。
- 颜色概率数组顺序不变：`[RED, YELLOW, BLUE, ORANGE, UNKNOWN]`。

> 本方案直接一次性切换到 2027 语义，不保留 2026/2027 双版本开关。旧 rosbag、旧
> `cone_map.yaml` 和旧赛道 YAML 无法区分新旧语义，必须重新录制/重建，不能直接复用。

---

## 2. FSD 改造清单

### 2.1 消息层 `wuta_msgs`

文件：
- [`Cone.msg`](../../WUTA-FSD/ros2_ws/src/common/wuta_msgs/msg/Cone.msg)
- [`ConeMap.msg`](../../WUTA-FSD/ros2_ws/src/common/wuta_msgs/msg/ConeMap.msg)

只改注释，不改常量值：

```text
# ConeMap.msg（FSAC 2027，保持字段顺序不变，只改注释）
Cone[] red_cones     # 起终点区域小锥（单反光条，不是边界）
Cone[] blue_cones    # 左边界
Cone[] yellow_cones  # 右边界
Cone[] orange_cones  # 起终线大锥（双反光条，不是边界）
```

修改消息注释后必须重建 `wuta_msgs` 以及所有依赖包。

### 2.2 相机检测 `camera_detection`【本方案暂时跳过】

> 仿真改用真值地图直发，不启动相机和 `detection_fusion`；本节保留，等实车/真实感知
> 恢复时再做。本方案不改任何相机代码或 engine。

文件：
- [`yolo.py`](../../WUTA-FSD/ros2_ws/src/perception/camera_detection/camera_detection/yolo.py)
- [`lwdetr_tensorrt_node.cpp`](../../WUTA-FSD/ros2_ws/src/perception/camera_detection/src/lwdetr_tensorrt_node.cpp)

现状：
- `COLOR_NAMES = ('red', 'yellow', 'blue', 'orange', 'unknown')`（L15）；
- `validate_class_names()` 接受 3 类或 4 类，4 类必须是 `0:red, 1:yellow, 2:blue, 3:orange`
  （L19-L25）；
- YOLO/ONNX/TensorRT 后端已有四类能力；默认 `model_path` 是
  `yolov8sp2-int8.engine`，不走 LW-DETR；
- **Python LW-DETR 后端硬编码 3 类**：`reshape(-1, 3)`（L382）、
  `chosen // 3, chosen % 3`（L387），无法输出 orange；
- **C++ LW-DETR 节点同样硬编码 3 类**：要求 logits 为 `300 * 3`（L142-L145），
  并按“输出最后一维 4 = boxes、3 = logits”识别两个输出（L120-L128）。
  四类后 logits 最后一维也变成 4、元素数也变成 `300 * 4`，与 boxes 完全无法按形状区分，
  因此扩展它不是改常量，而要改输出识别方式和重新导出 engine。

需要做：
1. 重新训练 YOLOv8 模型，类别顺序固定为 `0:red, 1:yellow, 2:blue, 3:orange`；
2. 更新 `yolov8sp2-int8.engine`（或新 engine）及模型元数据；
3. **LW-DETR 不在本次范围**：两套后端保持 3 类实现不动，也不能把四类 engine 配给
   LW-DETR（launch 会按文件名 `lwdetr*` 自动选择 C++ 后端）。将来若要恢复，
   Python/C++ 需同步扩类，并改掉 C++ 的形状判别逻辑；
4. 训练/标注要求见第 4 节；
5. 实车验收时检查 `/camera/yolo/cones` 的 `color_probabilities`：
   红=下标 0、黄=1、蓝=2、橙=3、未知=4。

> 注意：新方案中红/橙是**起终区/起终线**，不是边界。模型不要把橙锥误判成红锥，
> 也不要把红色区域锥当成左边界参与后续规划。

### 2.3 后融合 `detection_fusion`【本方案暂时跳过】

> 真值模式不启动融合节点；本节保留给实车恢复感知时使用。

文件：[`detection_fusion_node_cpp.cpp`](../../WUTA-FSD/ros2_ws/src/perception/detection_fusion/src/detection_fusion_node_cpp.cpp)

颜色编号和概率数组顺序不变，因此**不需要改枚举逻辑**。需要做：

1. 确认新模型输出四类概率后，`min_color_probability` 对 orange 同样生效。
   注意代码默认值是 0.8（L523），而 `config/fusion.yaml` L17 与硬件 launch 默认是 0.6，
   迁移后要明确用哪一个；
2. 现有调试话题 `/perception/debug/red_*`、`/perception/debug/orange_*` 继续保留，
   分别筛选 `RED=0` 和 `ORANGE=3`，两者互斥（同时为 true 会抛异常）；
3. 建议新增 blue/yellow 的调试筛选或至少更新文档说明：
   `red` 现在是起终区、`orange` 是起终线，不再是“边界红/标记橙”的旧关系；
4. 若训练数据里橙/红样本不平衡，优先保证 orange 的召回率（起终线漏检会影响
   起终线识别，虽然当前任务完成主要仍依赖既有任务逻辑）。

### 2.4 建图 `cone_map_builder`【本方案暂时跳过】

> 真值模式不启动 `cone_map_builder`，质量由真值地图直接写 PASS；本节（质量门槛、
> `assign_colors` y 符号兜底）保留给恢复真实感知时使用。

文件：
- [`cone_map_builder.cpp`](../../WUTA-FSD/ros2_ws/src/mapping/cone_map_builder/src/cone_map_builder.cpp)
- [`cone_map_builder.hpp`](../../WUTA-FSD/ros2_ws/src/mapping/cone_map_builder/include/cone_map_builder/cone_map_builder.hpp)
- [`cone_map_builder.yaml`](../../WUTA-FSD/ros2_ws/src/mapping/cone_map_builder/config/cone_map_builder.yaml)

#### 2.4.1 分组逻辑

`publishMap()` 的 `switch`（L639-L643）不需要改：颜色 → 对应数组。新语义下
`yellow_cones` 自然成为右边界数组，`red_cones` 自然成为起终区数组。

#### 2.4.2 闭环质量门槛

当前（L670-L680）：

```cpp
if (map.red_cones.size() < min_red_cones_ ||
    map.blue_cones.size() < min_blue_cones_) return false;
const double larger_side = std::max(map.red_cones.size(), map.blue_cones.size());
const double smaller_side = std::min(map.red_cones.size(), map.blue_cones.size());
```

改为 `blue/yellow`：

```cpp
if (map.blue_cones.size() < min_blue_cones_ ||
    map.yellow_cones.size() < min_yellow_cones_) return false;
const double larger_side = std::max(map.blue_cones.size(), map.yellow_cones.size());
const double smaller_side = std::min(map.blue_cones.size(), map.yellow_cones.size());
```

平均置信度累加（L690-L691）也改为 `blue/yellow`：

```cpp
accumulate(map.blue_cones);
accumulate(map.yellow_cones);
```

对应修改：
- 头文件默认值（L104-L105）：`min_red_cones_{12}` → `min_blue_cones_{12}`、
  `min_blue_cones_{12}` → `min_yellow_cones_{12}`；
- 参数声明（L24-L25）：`min_red_cones` / `min_blue_cones` → `min_blue_cones` / `min_yellow_cones`；
- YAML L16-L19：`min_red_cones` / `min_blue_cones` → `min_blue_cones` / `min_yellow_cones`，
  “红蓝平均置信度/平衡度”注释同步改为“蓝黄”；
- YAML L23：`assign_colors` 注释“UNKNOWN 锥按红左蓝右分配颜色”改为“按蓝左黄右分配”；
- `publishMap()` 闭环日志（L653、L658）同步打印 blue/yellow。

#### 2.4.3 `assign_colors` 的 y 符号兜底

当前（L336-L349）：

```cpp
return cone.position.y >= 0.0 ? COLOR_RED : COLOR_BLUE;
```

这是为“沿 +X、中心线在 y=0”的直线赛项设计的临时兜底。新方案改为：

```cpp
return cone.position.y >= 0.0 ? COLOR_BLUE : COLOR_YELLOW;  // 仅直线赛项
```

并强烈建议：
- 只在 acceleration 这类直线赛项启用 `assign_colors`；
- trackdrive/skidpad 等闭环赛道必须依赖真实颜色（相机/融合）或模拟颜色，
  不要用 y 符号猜色，否则会再次出现“半圈全蓝/全红”的建图错误；
  之前的 trackdrive“跑到对面”问题里，这个兜底就是诱因之一（闭环上 y 正负与左右无关）。
- 如果继续保留兜底，在参数注释中明确“仅适用于车辆初始朝向 +X 的直线赛道”。
- 这里的 `cone.position.y` 是**传感器系**坐标（`integrateDetections` 在 TF 变换前调用
  `updateColorEstimate`），不是 map 系。

#### 2.4.4 颜色投票与可视化

`addColorVote` / `majorityColor`（L375-L424）与颜色角色无关，不需要改。注意
`majorityColor` 在票数相同时按 RED → BLUE → YELLOW → ORANGE 顺序返回，红/橙混淆会偏向
RED，而 RED 不参与边界，属于安全侧。

`publishVisualization` 的颜色映射（L712-L715）本身不用改：
红=红、蓝=蓝、黄=黄、橙=橙。只是语义变化，RViz 显示仍正确。

### 2.5 边界检测 `boundary_detector`（本方案必做）

> 真值模式虽然绕过了感知，但中心线仍由 `boundary_detector` 消费 `/mapping/cone_map`
> 生成，所以红/蓝→蓝/黄的配对改动**必须做**，否则新颜色地图会生成错误中心线。

文件：
- [`boundary_detector_node.cpp`](../../WUTA-FSD/ros2_ws/src/planning/boundary_detector/src/boundary_detector_node.cpp)
- [`boundary_detector.yaml`](../../WUTA-FSD/ros2_ws/src/planning/boundary_detector/config/boundary_detector.yaml)

原则：**blue=左、yellow=右；red/orange 不参与中心线配对。**

需要逐处替换 `red_cones` / `blue_cones` 的语义。建议先把局部变量改名为
`left_cones/right_cones`，避免“变量叫 red 实际是 blue”的二次错误。

| 位置 | 当前 | 改为 |
| --- | --- | --- |
| `processAccelerationMap` L249 | `collect(map.red_cones), collect(map.blue_cones)` 做直线拟合 | `blue` 为左、`yellow` 为右 |
| `onConeMap` L363 日志 | `red=%zu blue=%zu` | `blue=%zu yellow=%zu` |
| `coneMapToPoints` L422-L424 | `red→COLOR_RED`、`blue→COLOR_BLUE`、`unknown` | `blue→COLOR_BLUE`、`yellow→COLOR_YELLOW`、`unknown`；**不加入 red/orange** |
| `computeLocalFrameCenterline` L535-L536 | `add_cones(red); add_cones(blue)` | `add_cones(blue); add_cones(yellow)` |
| `computeGlobalCenterline` L714 | `red.empty() || blue.empty()` 直接返回 | `blue.empty() || yellow.empty()` |
| `computeGlobalCenterline` L772-L776 | `red↔blue` 最近邻配对 | `blue↔yellow` 配对，变量改名为 left/right |
| `computeGlobalCenterline` L937 | `min(red, blue)` 作为覆盖基准 | `min(blue, yellow)` |
| L954、L960-L961 | 预分配/拼点使用 red/blue | 使用 blue/yellow（red/orange 不参与几何兜底） |
| L1129-L1130 | 置信度累加 red/blue | 累加 blue/yellow |
| `hasSevereColorImbalance` L1144-L1153 | 统计 red/blue | 统计 blue/yellow |
| `computePairedCenterline` L1156 起 | 入口要求 red/blue，循环 red×blue | 入口要求 blue/yellow，循环 blue×yellow |
| `computePairedCenterline` L1189-L1280 | `red_lateral - blue_lateral`、`used_red/used_blue` | 改为 `left_lateral - right_lateral`、`used_left/used_right` |

关键逻辑示意：

```cpp
// 入口
if (!pose_ready_ || map.blue_cones.empty() || map.yellow_cones.empty()) {
  return lane;
}

// 局部配对：只允许蓝色和黄色
add_cones(map.blue_cones);    // left
add_cones(map.yellow_cones);  // right
add_cones(map.unknown_cones); // 弱证据

// 全局配对
append_nearest_pairs(raw, map.blue_cones,   map.yellow_cones, false); // blue = left
append_nearest_pairs(raw, map.yellow_cones, map.blue_cones,   true);
```

注意：
- `computeLocalFrameCenterline`（L510-L537）按 lateral 正负分左右、**完全不看颜色**。
  所以必须真的把 `add_cones(map.red_cones)` 换成 blue/yellow 并删除 red/orange，
  否则起终区红锥会被当作左右边界参与配对。
- `computePairedCenterline` 里的 `lateral_span = left_lateral - right_lateral`，
  隐含“左锥 lateral 更大”，改数组后仍要保证 blue 在左、yellow 在右；
- 变量名 `red/blue` 必须一起改，否则后续维护极易再错；
- acceleration 拟合 `fitAccelerationLines(first, second, ...)`
  （`acceleration_lines.hpp` L83-L124）把**第一个参数当左侧、第二个当右侧**，
  并要求 `width = left - right` 落在 `[min_width, max_width]`，confidence 分母也用
  两个实参的 size。因此调用处必须传 `blue` 在前、`yellow` 在后：
  `fitAccelerationLines(blue, yellow, heading, config_)`；
- `coneMapToPoints` 里的 `Point2d.color` 实际没有被任何算法读取
  （`IsNeededPoint()` 无调用），设成 `COLOR_BLUE` / `COLOR_YELLOW` 只影响日志与可读性；
  真正要保证的是不要把 red/orange 放进待配对点集；
- `delaunay_min_waypoints`、`lookahead_distance` 等参数不需要因颜色变化而调整，
  但它们对发夹弯的影响仍需单独评估（见迁移后的回归）；
- `boundary_detector.yaml` L26 的注释“red=left / blue=right”以及 L8
  “If one color is nearly missing”的说明同步改为 blue/yellow。

### 2.6 任务管理 `mission_manager`

文件：[`mission_manager.cpp`](../../WUTA-FSD/ros2_ws/src/system/mission_manager/src/mission_manager.cpp)

- L306 日志 `red=%zu blue=%zu` → `blue=%zu yellow=%zu`；
- 地图质量仍由 `ConeMap.quality_ok` 决定，任务机不重复做颜色数量判断；
- 本方案真值模式下 `quality_ok` 由 `track_truth_map_publisher` 直接写 PASS，
  `mission_manager` 逻辑不需要改；恢复真实建图时再处理
  `min_red_cones` / `min_blue_cones` → `min_blue_cones` / `min_yellow_cones`。

### 2.7 规划 `path_generator`

文件：[`path_generator_node.cpp`](../../WUTA-FSD/ros2_ws/src/planning/path_generator/src/path_generator_node.cpp)

- 不直接读取锥桶颜色，只消费 `/planning/centerline`；
- 因此颜色改造完成后，`path_generator` 不需要改逻辑；
- 但需要确认 `boundary_detector` 输出的中心线方向仍与行驶方向一致，
  特别是加速度赛项的直线拟合（由 `boundary_detector` 提供）。

### 2.8 测试 `WUTA-FSD/ros2_ws/test`

文件：[`test_cone_colors_ros.py`](../../WUTA-FSD/ros2_ws/test/test_cone_colors_ros.py)

需要更新/新增的用例：

> 本方案只跑“真值地图 → boundary_detector → 规划”的链路，建图/相机/融合相关用例
> 暂时跳过，等恢复真实感知时再改。

1. 【跳过】`test_map_confirms_red_blue_and_keeps_orange_separate`（L201）与
   `test_unknown_observations_use_red_left_blue_right_only_when_enabled`（L236）：
   属于 `cone_map_builder` 用例，真值模式不启动建图，等恢复真实感知再改。
2. 【必做】`test_boundary_pairs_red_left_and_blue_right`（L256 起）：
   改为 `test_boundary_pairs_blue_left_and_yellow_right`。注意该用例的**合成锥桶**现在
   把 yellow 和 orange 都放在 `y=5`（同一侧），迁移后 yellow 会被当成第二条左边界；
   需要把 yellow 放到右侧（如 `y=-2`）。这是测试数据调整，不影响赛道 YAML 的坐标。
3. 【必做】`test_closed_red_blue_map_produces_counterclockwise_global_centerline`
   （L323 起）：改为 blue 外圈/yellow 内圈的闭环用例，断言中心线方向。
4. 【保留】`test_mission_consumes_cone_map_quality`（L361 起）：实际测的是任务机消费
   `quality_ok`，真值模式仍依赖这个门控，用例不需要改；但它不覆盖颜色门槛。
5. 【跳过】`test_cone_map_builder_reports_quality`（L526 起）：真值模式不启动建图。
6. 【不需要改】`test_load_track_yaml_directly`（L169 起）：断言 acceleration 共 70 个锥、
   首锥 blue；本次只换颜色、不增减锥桶，这两个断言仍成立。

建议新增：
- 橙色大锥与红色小锥同时在起终区时，中心线不受影响；
- 黄色边界在闭环中始终位于右侧；
- 旧赛道 YAML（`yellow_low_cones/yellow_high_cones`）在加载时给出弃用警告。

---

## 3. SIM 改造清单

### 3.1 统一赛道 YAML 规范

新文件统一使用以下四个键（坐标只是键名示意，迁移时沿用各赛道现有坐标）：

```yaml
track:
  blue_cones:             # 左边界，小号蓝锥（单反光条）
    - [0.0, 1.75, 0.0]
  yellow_cones:           # 右边界，小号黄锥（黑色条纹）
    - [0.0, -1.75, 0.0]
  red_cones:              # 起终区，小号红锥（单反光条）
    - [-1.5, 1.75, 0.0]
    - [-1.5, -1.75, 0.0]
  orange_cones:           # 起终线，大号橙锥（双反光条）
    - [0.0, 1.75, 0.0]
    - [0.0, -1.75, 0.0]
```

要求：
- **本次迁移只改颜色，不改坐标**：不新增、不删除、不移动任何锥桶，所有位置沿用现有
  赛道 YAML；
- 不再在新文件中使用 `yellow_low_cones` / `yellow_high_cones`；
- 旧字段可以继续被加载器读取，但应输出弃用警告（见 3.3）；
- `red_cones` / `orange_cones` 只用于起终区/线，不参与边界；
- 左右按局部行驶方向判断，闭环赛道逐段检查。

> 现有赛道里已经存在橙锥与边界锥距离很近的情况（例如 trackdrive 的橙锥与最近边界锥
> 只有 0.27~0.33 m，小于 `merge_distance: 0.5`）。这是位置问题、不是颜色问题，
> 本次不处理；若以后要调整赛道几何，再单独按 0.6 m 间距评估。

### 3.2 各赛道文件迁移

#### 3.2.1 `acceleration.yaml`

现状：`blue` 在 y=-1.60（右）x=5~70，`red` 在 y=+1.60（左）x=5~70，
`yellow_low` 是 x=75~175 的收车区（双侧各 21 个），`yellow_high` 为空。
`simulation_bridge` 的计时线固定为 x=0 → x=75，迁移后必须保持不变。

新方案（只改颜色，坐标完全不变）：

| 旧键/位置 | 新键 | 说明 |
| --- | --- | --- |
| `red_cones`（y=+1.60，x=5~70） | `blue_cones` | 左边界改为蓝色 |
| `blue_cones`（y=-1.60，x=5~70） | `yellow_cones` | 右边界改为黄色 |
| `yellow_low_cones` y=+1.60（x=75~175） | `blue_cones` | 左边界延伸到收车区 |
| `yellow_low_cones` y=-1.60（x=75~175） | `yellow_cones` | 右边界延伸到收车区 |
| `yellow_high_cones: []` | 删除 | 新方案不再使用大号黄锥 |

锥桶总数仍为 70，`red_cones` / `orange_cones` 本赛道保持为空：本次不新增起终区红锥和
起终线橙锥（那属于赛道几何改动）。如果以后要补，再单独调整坐标。

#### 3.2.2 `skidpad.yaml`

现状：`blue` / `red` 是两条边界，`yellow_low` 是入口/出口门，`yellow_high` 是交叉点大锥。
按行驶方向推导：

- 下方圆顺时针：内圈在右、外圈在左；
- 上方圆逆时针：内圈在左、外圈在右。

因此：

| 旧键 | 新键 | 说明 |
| --- | --- | --- |
| `blue_cones`（下内圈 + 上外圈） | `yellow_cones` | 旧蓝在下方圆是右侧、上方圆是右侧 → 新黄色右边界 |
| `red_cones`（上内圈 + 下外圈） | `blue_cones` | 旧红在下方圆是左侧、上方圆是左侧 → 新蓝色左边界 |
| `yellow_low_cones`（入口/出口门） | `red_cones` | 起终区小号红锥 |
| `yellow_high_cones`（交叉点大锥） | `orange_cones` | 起终线大号橙锥 |

即：**旧 blue → 新 yellow，旧 red → 新 blue，旧 yellow_low → 新 red，旧 yellow_high → 新 orange。**

这与 `simulation_bridge` 一致：skidpad 的计圈线固定为 `x=0`（位于旧 `yellow_high` 之间），
迁移后由新 `orange_cones` 表示，不需要改计圈线。

迁移脚本示例（在 `WUTA-SIM/perception_simulation/tracks/` 下执行，先备份）：

```python
import yaml
from pathlib import Path

src = Path("skidpad.yaml")
dst = src.with_name("skidpad_fsac2027.yaml")
data = yaml.safe_load(src.read_text(encoding="utf-8"))
t = data["track"]

t["yellow_cones"] = t.pop("blue_cones", [])
t["blue_cones"] = t.pop("red_cones", [])
t["red_cones"] = t.pop("yellow_low_cones", [])
t["orange_cones"] = t.pop("yellow_high_cones", [])

dst.write_text(yaml.safe_dump(data, sort_keys=False, allow_unicode=True),
               encoding="utf-8")
```

> 注意 `cone_models` / 注释中的“蓝色行径锥桶/红色行径锥桶”也要同步改写；
> `skidpad.yaml` 里的 `lines` 不用改，颜色不影响线定义。

#### 3.2.3 `trackdrive.yaml`

现状已经是新方案：`blue=left`、`yellow=right`、`orange=start/finish`。
**颜色和坐标都不需要改**，只需要把注释里的“黄色=独立标记”改为“黄色=右边界”。

本次不新增起终区红锥：新增锥桶属于位置改动，不在颜色迁移范围内。现有 orange 与相邻
边界锥距离较近（0.27~0.33 m）是既有的位置问题，本次同样不处理。

#### 3.2.4 `external_fsd_dataset_track_*.yaml`

这些数据集赛道已经是 `blue=左、yellow=右`：以起点朝向为参考，起点前方 25 m 内 blue
稳定位于黄锥左侧 2~4 m，与新规则一致，**颜色和坐标都不需要改**。但**不能按 y 正负判断**：
9 条赛道的 `start_pose` 都是 `(0,0,0)`，其中只有 track3/track4 起点附近 blue 的 y>0，
其余 7 条的 blue 的 y 为负（track1 约 -38~-24，yellow 约 -34~-21），
只是因为黄锥在 blue 右侧 2~4 m 才满足“蓝左黄右”。

如果只是循迹算法回归，保持现状即可；起终区红锥/起终线橙锥属于后续赛道几何改动，
不在本次颜色迁移内。

### 3.3 仿真器代码

#### 3.3.1 `lidar_simulator.py`【本方案不改】

> 真值模式下点云/几何仍由它生成，但颜色只影响 marker 和尺寸元数据；现有加载器已支持
> 新键，迁移只需改赛道文件。反光条元数据等改动暂时跳过。

文件：[`lidar_simulator.py`](../../WUTA-SIM/perception_simulation/lidar_sim/lidar_simulator.py)

现状：
- `CONE_SPECS`（L27-L76）已包含
  `large_orange`（0.35×0.35×0.70）、`small_red`、`small_yellow`、`small_blue`
  （均 0.20×0.20×0.30）、`large_yellow`、`unknown`；
- 赛道解析 `cone_groups`（L254-L263）已经支持 `orange_cones`、`red_cones`、
  `blue_cones`、`yellow_cones`，并保留 `yellow_low_cones` / `yellow_high_cones` 兼容
  （前者→`small_yellow`，后者→`large_yellow`）。

建议改动：
1. 给 `ConeSpec` 增加可选字段：

   ```python
   reflective_bands: int = 0       # 0/1/2
   stripe_color: str = ""          # 黄色黑条纹可填 "black"
   ```

   并设置：
   - `large_orange`: `reflective_bands=2`
   - `small_red`: `reflective_bands=1`
   - `small_blue`: `reflective_bands=1`
   - `small_yellow`: `stripe_color="black"`（或 `reflective_bands=0`）
2. `normalize_cone()` 校验/透传这些字段（当前只校验 color/type/size）。注意
   `ConeSpec` 是 frozen dataclass，真正随检测向下传的是 `ConeRecord`（L100-L107），
   所以字段必须同时加到 `ConeRecord` 和 `normalize_cone()` 的两个构造点（L205、L220），
   否则会被丢掉；
3. `cone_groups` 增加弃用告警：
   - 遇到 `yellow_low_cones` / `yellow_high_cones` 时打印
     “deprecated: use red_cones/orange_cones in FSAC 2027”；
   - 新文件不要再使用这两个键。迁移后 `large_yellow` 只保留为兼容别名；
4. `DEFAULT_CONE_TYPE` 保持 `small_blue` 可以，但要意识到它意味着“无类型/无颜色的锥
   默认按蓝色左边界处理”，在闭环上会系统性偏左；建议只在 acceleration 依赖该默认值，
   并在文档中显式说明。

> 当前雷达仿真不模拟反射强度，`reflective_bands` 只作为元数据和可视化提示；
> 如果要验证“双反光条/黑色条纹”的识别，必须用相机渲染或实车数据。

#### 3.3.2 `lidar_sim_node.py`【本方案暂时跳过】

文件：[`lidar_sim_node.py`](../../WUTA-SIM/perception_simulation/lidar_sim/lidar_sim_node.py)

- `_marker_color()`（L84 起）已区分 yellow/large_yellow/orange/red/blue；其中
  `large_yellow` 的深金色特判在迁移后不再需要（skidpad 大锥改为 orange），
  但保留兼容无害；
- 建议增加注释：`large_orange` 现在是起终线大锥，`small_red` 是起终区小锥；
- 如果要做反光条可视化，可在 Marker 里用两段圆柱表示双条、单段表示单条，
  但这不是本次颜色迁移的必须项。

#### 3.3.3 `simulated_cone_colorizer.py`【本方案暂时跳过】

> 真值模式不启动该节点（它只服务于 `use_simulated_cone_colors`），本方案不改代码。

文件：[`simulated_cone_colorizer.py`](../../WUTA-SIM/simulator_bringup/simulator_bringup/simulated_cone_colorizer.py)

映射表（L84-L92）本身不需要改：
`blue_cones→BLUE`、`yellow_cones→YELLOW`、`red_cones→RED`、`orange_cones→ORANGE`。
需要做：

- 更新注释和启动日志：`blue=左、yellow=右、red=起终区、orange=起终线`；
- 对 `yellow_low_cones` / `yellow_high_cones` 的旧文件输出弃用提示；
- 保持 `unknown_cones → UNKNOWN`。

> 说明：本次迁移只改颜色，不改坐标。该节点是按“检测点到最近真值锥桶的欧氏距离”
> 赋色的，锥桶位置不变时这套匹配行为也不变，因此除了键名注释和弃用提示外不需要改逻辑。
> 现有赛道里橙锥与相邻边界锥距离过近（如 trackdrive 只有 0.27~0.33 m）属于既有位置
> 问题，颜色迁移不会让它变好或变坏，本次不做调整；以后改赛道几何时再单独评估间距。

#### 3.3.4 `track_truth_map_publisher.py`

文件：[`track_truth_map_publisher.py`](../../WUTA-SIM/simulator_bringup/simulator_bringup/track_truth_map_publisher.py)

本方案的核心节点，必须做：

1. **闭环时写 `quality_ok=true`**：`_publish()` 已经按 `mapping_laps` 设置
   `is_closed`（L210-L212），但从不写 `quality_ok`；需要在 `is_closed` 为 true 时
   同时置 `cone_map.quality_ok = True`，否则 `mission_manager` 的 RACE 门控过不了，
   任务机会停在 MAPPING_DONE；
2. 映射逻辑（L136-L155）不变：YAML 的 `blue/yellow/red/orange` 直接进对应数组；
3. 继续把 `yellow_low_cones` / `yellow_high_cones` 归入 `yellow_cones` 仅用于兼容
   旧文件；迁移后的赛道不应再出现这两个键；
4. 不建议在这里再做颜色换算——YAML 已经是 2027 语义，本节点只负责“原样发布”。

#### 3.3.5 `simulated_stereo_detections.py`【本方案暂时跳过】

文件：[`simulated_stereo_detections.py`](../../WUTA-SIM/simulator_bringup/simulator_bringup/simulated_stereo_detections.py)

> 真值模式不启动模拟相机/融合，本节保留给恢复 `use_detection_fusion` 时使用。

当前颜色错误模拟只交换 `RED ↔ BLUE`（L76-L78）。恢复真实感知后应改为：

- 左/右边界混淆：`BLUE ↔ YELLOW`；
- 红/橙混淆：`RED ↔ ORANGE`（大小锥外观相近时更容易发生）；
- 可保留少量 `RED↔BLUE` 作为旧模型回归，但主用例应覆盖新的混淆对。

这样 `detection_fusion` 的颜色门限和建图投票才有针对新方案的压力测试。

### 3.4 仿真测试

- [`test_lidar_core.py`](../../WUTA-SIM/perception_simulation/tests/test_lidar_core.py)
  - `test_load_track_yaml_directly`（L169 起）：断言 acceleration 共 70 个锥、首锥 blue；
    本次只换颜色不增减锥桶，70 和首锥 blue 仍然成立，不需要改；
  - `test_skidpad_uses_four_cone_classes_and_sizes`（L177 起）：迁移后不再有
    `small_red=29` / `small_blue=29` 的旧数量，改为 `small_blue=29`、`small_yellow=29`、
    `small_red=4`、`large_orange=4`；尺寸断言改为 0.35×0.35×0.70（orange）；
    该用例还断言了 29/29/4/4 的总数 66，迁移后总数不变；
  - `test_color_without_type_selects_matching_id_and_dimensions`（L220 起）：
    保留 `red=0`、`yellow=1`、`blue=2`、`orange=3`、`unknown=4`；
    增加 `reflective_bands` 断言（如果实现）。
  - `test_yaml_colors_and_ids_survive_scan`（L248 起）：继续验证颜色透传，
    可增加 `orange` 大锥的尺寸断言。
- [`test_simulated_cone_colorizer.py`](../../WUTA-SIM/simulator_bringup/test/test_simulated_cone_colorizer.py)【部分保留】
  - `test_track_colors_preserve_red_and_orange_separately` 同时覆盖
    `track_truth_map_publisher._load_cone_map`，真值模式仍要跑，必须通过；
  - 只属于颜色注入节点的用例（`_load_truth_cones` 相关）可以暂时跳过。

---

## 4. 视觉模型重训规范【本方案暂时跳过】

> 真值模式不使用相机模型。本节保留给恢复真实感知时使用；本方案不重训、不替换 engine。

### 4.1 类别定义

| 类别 ID | 名称 | 物理对象 | 关键特征 |
| --- | --- | --- | --- |
| 0 | red | 起终点区域小锥 | 0.30 m、单反光条、红 |
| 1 | yellow | 右边界小锥 | 0.30 m、黑色条纹、黄 |
| 2 | blue | 左边界小锥 | 0.30 m、单反光条、蓝 |
| 3 | orange | 起终线大锥 | 0.70 m、双反光条、橙 |

模型元数据顺序必须是 `0:red, 1:yellow, 2:blue, 3:orange`，否则 `yolo.py`
的 `validate_class_names()` 会拒绝加载。颜色概率数组固定为
`[RED, YELLOW, BLUE, ORANGE, UNKNOWN]`，不要改变顺序。

### 4.2 数据与标注

1. 采集：白天/黄昏/逆光/湿滑地面；包含部分遮挡、只露出单条反光条、远距离小目标；
2. 标注：
   - 橙色大锥必须标 `orange`，不要因为“看起来像红”标成 `red`；
   - 红色小锥标 `red`，不要标成 `orange`；
   - 黄色边界锥标 `yellow`，注意黑色条纹不能被当作独立类别；
   - 蓝色左边界标 `blue`；
3. 难例：
   - 红/橙在强光下颜色接近；
   - 黄锥黑条纹在阴影中发暗；
   - 蓝锥与天空/护栏背景混淆；
   - 起终线橙锥成对出现、部分被车体遮挡。
4. 数据平衡：四类都要有足够样本，尤其是 orange（起终线数量少、但漏检代价高）。

### 4.3 导出与验证

1. 重新导出 TensorRT engine，保留类别元数据；
2. 用 `yolo.py` 的类别校验跑一遍加载；
3. 检查 `/camera/yolo/cones` 的四类概率；
4. 用 `use_detection_fusion:=true` 跑闭环，确认 `/perception/fused/cones`
   中橙色不被写成红色、黄色不被写成蓝色；
5. 只导出/替换 YOLOv8 engine；不要把四类 engine 配给 LW-DETR（launch 会按文件名
   `lwdetr*` 自动选择 C++ 后端，而 C++ 节点仍只接受 3 类 logits）。

---

## 5. 构建与验收步骤

### 5.1 构建

```bash
cd /home/ubuntu22/WUTA/WUTA-FSD/ros2_ws
colcon build --symlink-install
source install/setup.bash

cd /home/ubuntu22/WUTA/WUTA-SIM
colcon build --base-paths . --symlink-install --packages-up-to simulator_bringup
```

消息注释变更不影响编译产物，但如果同时改了 `ConeMap.msg` 字段（本方案不做），
必须全量重建依赖包，不能只用 `--skip-build`。

### 5.2 仿真验收

本方案默认走真值模式。把 `config/simulator_defaults.yaml` 的
`launch_arguments.use_track_truth_map` 改为 `true` 后，直接启动即可；也可以显式传参：

```bash
# 默认（改完配置后）即可验证：YAML 真值 → /mapping/cone_map → 规划
./start_simulator.sh --rviz

# 或显式指定真值模式
./start_simulator.sh --rviz use_track_truth_map:=true
```

检查项：

```bash
ros2 topic echo /mapping/cone_map --once
# 期望：blue_cones 为左边界、yellow_cones 为右边界；
#       red_cones 只出现在起终区；orange_cones 只出现在起终线；
#       闭环后 quality_ok=true。

ros2 topic echo /planning/centerline --once
# 期望：中心线在赛道内，方向与行驶方向一致；发夹弯不跨到对面。

ros2 topic echo /system/mission_state --once
# 期望：map_quality=PASS，状态能从 MAPPING_DONE 进入 RACE。

ros2 topic echo /system/lap_count --once
# 期望：acceleration 在 x=0/x=75、skidpad/trackdrive 在 x=0 处正常计圈。
#       本次不移动锥桶，橙锥位置与 simulation_bridge 的硬编码计时线本来就一致。
```

建议增加一个赛道左右自检脚本（可放在 `WUTA-SIM/tools/`，不强制）：
对起点 `start_pose.yaw` 方向，取最近的 blue/yellow 锥，计算叉积符号，
blue 应在左侧（叉积 z>0）、yellow 应在右侧（叉积 z<0）。

### 5.3 回归清单

- [ ] `wuta_msgs` 重建，`ConeMap` 分组注释更新；
- [ ] `boundary_detector` 全部 red/blue 引用改为 blue/yellow；
- [ ] 加速度直线拟合使用 `fitAccelerationLines(blue, yellow, ...)`（blue 在第一个参数）；
- [ ] skidpad/acceleration 赛道完成颜色迁移（仅换颜色分组，坐标不变）；
- [ ] `track_truth_map_publisher` 闭环时写出 `quality_ok=true`；
- [ ] 默认 `use_track_truth_map` 改为 true，真值模式能进 RACE；
- [ ] acceleration 的 x=0/75、skidpad 与 trackdrive 的 x=0 计圈线仍正常；
- [ ] 仿真测试通过（`test_lidar_core`、`test_track_colors_preserve_red_and_orange_separately`）；
- [ ] FSD 边界检测回归测试通过；
- [ ] 【跳过】相机四类模型、LW-DETR、建图门槛、颜色注入，等恢复感知时再做；
- [ ] `docs/explanation/ARCHITECTURE.md`、`docs/how-to/DEVELOPMENT.md`、
      `WUTA-FSD/docs/FSD系统-模块详解与通信链路.md`、
      `WUTA-SIM/perception_simulation/README.md`、`WUTA-SIM/simulator_bringup/README.md`
      同步更新。

---

## 6. 风险与注意事项

1. **不要改枚举值**：`RED=0` 是有效类别，不能用 `color > 0` 判断“有颜色”；
   所有判断必须与 `COLOR_UNKNOWN` 比较。
2. **黄色不再是“可忽略的标记”**：新方案中 yellow 是右边界，遗漏会导致中心线只剩单侧。
3. **红色不再参与边界**：如果只改 YAML 不改代码，规划会把起终区红锥当作左边界，
   产生横跨赛道的错误中心线。
4. **真值模式不验证感知**：颜色和坐标都来自 YAML，只验证规划/控制对 2027 语义的消费；
   相机/雷达识别能力没有被覆盖。
5. **`quality_ok` 是合成值**：真值发布器直接写 PASS，不代表真实建图质量；恢复感知后
   必须改回由 `cone_map_builder` 判定。
6. **旧数据不可直接复用**：旧 rosbag、旧 `cone_map.yaml` 的颜色语义与 2027 不同，
   且没有版本字段可区分，必须重新录制/重建。
7. **仿真保真度限制（后续感知阶段）**：当前雷达仿真不模拟反光条强度，相机仿真只输出
   颜色类别；单/双反光条、黑色条纹的识别能力必须用实车或渲染图像验证。

---

## 7. 文件索引

| 模块 | 文件 | 改动 |
| --- | --- | --- |
| 消息 | [`Cone.msg`](../../WUTA-FSD/ros2_ws/src/common/wuta_msgs/msg/Cone.msg) | 注释/语义 |
| 消息 | [`ConeMap.msg`](../../WUTA-FSD/ros2_ws/src/common/wuta_msgs/msg/ConeMap.msg) | 分组注释（red=起终区、blue=左、yellow=右、orange=起终线） |
| 规划 | [`boundary_detector_node.cpp`](../../WUTA-FSD/ros2_ws/src/planning/boundary_detector/src/boundary_detector_node.cpp) | 全部 red/blue → blue/yellow |
| 规划 | [`boundary_detector.yaml`](../../WUTA-FSD/ros2_ws/src/planning/boundary_detector/config/boundary_detector.yaml) | L8/L26 注释改 blue/yellow |
| 任务 | [`mission_manager.cpp`](../../WUTA-FSD/ros2_ws/src/system/mission_manager/src/mission_manager.cpp) | 日志 blue/yellow |
| 测试 | [`test_cone_colors_ros.py`](../../WUTA-FSD/ros2_ws/test/test_cone_colors_ros.py) | boundary 用例改 blue/yellow |
| 启动 | [`config/simulator_defaults.yaml`](../../config/simulator_defaults.yaml) | `use_track_truth_map` 默认改为 true |
| 仿真 | [`track_truth_map_publisher.py`](../../WUTA-SIM/simulator_bringup/simulator_bringup/track_truth_map_publisher.py) | 闭环时写 `quality_ok=true` |
| 仿真 | [`simulation_bridge.py`](../../WUTA-SIM/simulator_bringup/simulator_bringup/simulation_bridge.py) | 无需改代码；坐标不变，计圈线 0/75、x=0 保持原样 |
| 赛道 | [`acceleration.yaml`](../../WUTA-SIM/perception_simulation/tracks/acceleration.yaml) | 按现有坐标换色：左→blue、右→yellow，收车区随侧并入；不增删锥桶 |
| 赛道 | [`skidpad.yaml`](../../WUTA-SIM/perception_simulation/tracks/skidpad.yaml) | 旧 blue→yellow、旧 red→blue、yellow_low→red、yellow_high→orange，坐标不变 |
| 赛道 | [`trackdrive.yaml`](../../WUTA-SIM/perception_simulation/tracks/trackdrive.yaml) | 已是新方案，只改注释，不动坐标 |
| 赛道 | `external_fsd_dataset_track_*.yaml` | 已是蓝左/黄右，颜色和坐标都不改 |
| 【跳过】相机 | `yolo.py` / `lwdetr_tensorrt_node.cpp` | 四类重训、LW-DETR 均不在本方案 |
| 【跳过】融合 | `detection_fusion_node_cpp.cpp` | 真值模式不启动融合 |
| 【跳过】建图 | `cone_map_builder.*` | 真值模式不启动建图 |
| 【跳过】仿真 | `simulated_cone_colorizer.py`、`simulated_stereo_detections.py`、`lidar_sim_node.py` | 颜色注入/模拟相机不在本方案 |
| 文档 | [`ARCHITECTURE.md`](../explanation/ARCHITECTURE.md) | L196-L199、L308、L358、L363 颜色分层与分组说明 |
| 文档 | [`DEVELOPMENT.md`](../how-to/DEVELOPMENT.md) | L3 颜色角色说明 |
| 文档 | [`FSD系统-模块详解与通信链路.md`](../../WUTA-FSD/docs/FSD系统-模块详解与通信链路.md) | L306/L308 配对描述、L655/L674 参数 |
| 文档 | [`perception_simulation/README.md`](../../WUTA-SIM/perception_simulation/README.md) | L71-L73 配对约定、L91-L96 锥桶组 |
| 文档 | [`simulator_bringup/README.md`](../../WUTA-SIM/simulator_bringup/README.md) | L99 “红蓝配对”描述 |

---

## 8. 建议实施顺序

1. 改 `boundary_detector` 的配对逻辑（red/blue → blue/yellow），这是本方案唯一的 FSD 算法改动；
2. 改 `mission_manager` 的闭环日志；
3. 改 SIM 赛道 YAML（`skidpad.yaml`、`acceleration.yaml`），只换颜色分组、不移动坐标；
4. `track_truth_map_publisher` 闭环时写 `quality_ok=true`；
5. 删除 `start_simulator.sh` 里的旧颜色转换；
6. 把 `config/simulator_defaults.yaml` 的 `use_track_truth_map` 改为 true；
7. 跑第 5 节的验收（地图分组、中心线、RACE 门控、计圈）；
8. 更新第 7 节列出的文档，并注明“感知相关改动暂时跳过”。

第 1 步不做完，真值地图虽然是正确颜色，`boundary_detector` 仍会按红左/蓝右配对，
出现“红锥当左边界、黄色右边界被忽略”的系统性错误。
