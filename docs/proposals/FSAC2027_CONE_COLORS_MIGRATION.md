# FSAC 2027 锥桶颜色方案改造指南（FSD + SIM）

本文给出 2027 赛季动态项目锥桶颜色方案的完整改造清单，覆盖 FSD 感知/融合/建图/规划/任务
以及 WUTA-SIM 赛道与仿真器。当前仓库仍按 2026 方案运行（红左、蓝右、黄/橙为独立标记），
升级后语义变为**蓝左、黄右、红起终区、橙起终线**。

- 适用范围：`WUTA-FSD/`、`WUTA-SIM/`、`docs/`
- 相关文档：[系统架构与接口](../explanation/ARCHITECTURE.md)、
  [开发与运行指南](../how-to/DEVELOPMENT.md)
- 建议分支：`feature/fsac2027-cone-colors`

---

## 0. TL;DR

1. **枚举数值不变**：`RED=0, YELLOW=1, BLUE=2, ORANGE=3, UNKNOWN=4` 保持原样，
   但**语义和左右角色全部改变**。不要改 `Cone.msg` 的常量值。
2. FSD 的核心改动在三个包：
   - `boundary_detector`：边界配对从 `red=左 / blue=右` 改为 `blue=左 / yellow=右`，
     `red` 和 `orange` 不参与中心线；
   - `cone_map_builder`：闭环质量门槛从 `red/blue` 改为 `blue/yellow`，
     `assign_colors` 的 y 符号兜底同步改为 `y>=0 → blue`、`y<0 → yellow`（仅直线赛项可用）；
   - `camera_detection`：模型必须重训为四类 `0:red, 1:yellow, 2:blue, 3:orange`。
3. SIM 的赛道 YAML 统一为：
   `blue_cones=左边界`、`yellow_cones=右边界`、`red_cones=起终区小锥`、
   `orange_cones=起终线大锥`；废弃 `yellow_low_cones` / `yellow_high_cones`。
4. 现状基线见 §0.1：当前仓库仍完全按 2026 方案运行，迁移尚未开始。
5. 只改赛道颜色、不改 FSD 配对逻辑，会导致规划把“红锥（起终区）”当成左边界，
   必须按本文同步改代码。

---

## 0.1 当前实现现状（2026-12-07）

迁移尚未开始，运行时仍是 2026 方案：红=左、蓝=右，黄/橙为独立标记。

**FSD 代码**

| 模块 | 现状 |
| --- | --- |
| `wuta_msgs` | 枚举 `RED=0/YELLOW=1/BLUE=2/ORANGE=3/UNKNOWN=4`，无 `color_scheme` 版本字段 |
| `boundary_detector` | `red_cones=左`、`blue_cones=右` 配对；黄/橙不参与中心线 |
| `cone_map_builder` | 质量门槛为 `min_red_cones` / `min_blue_cones` / `min_map_color_balance`，结果写入 `ConeMap.quality_ok`；`assign_colors` 按传感器系 `y>=0→RED`、`y<0→BLUE` 兜底 |
| `mission_manager` | 只消费 `ConeMap.quality_ok`，不做颜色数量判断 |
| `localization_manager` | 负责定位门槛与 `/system/lap_count`，与颜色语义无关 |
| `camera_detection` | `COLOR_NAMES=(red, yellow, blue, orange, unknown)`；模型类别为 `0:red, 1:yellow, 2:blue`，无 orange 类，橙色概率下标当前恒为 0 |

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

**尚未完成**

- 赛道 YAML 未改成 2027 四色角色；
- `boundary_detector` 仍是红左/蓝右配对；
- `cone_map_builder` 质量门槛仍是红/蓝；
- 相机模型仍是三类，没有 orange；
- 起终区红锥与起终线橙锥未落地；
- `start_simulator.sh` 的旧颜色转换逻辑仍在，迁移后必须删除或重写。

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

### 1.3 推荐增加“规则版本”开关

如果还需要回放 2026 的 rosbag、旧地图或旧赛道，建议增加一个显式版本，而不是靠猜：

- `ConeMap.msg` 增加字段（可选）：

  ```text
  uint8 color_scheme   # 0=2026 red-left/blue-right; 1=FSAC2027 blue-left/yellow-right
  ```

- `cone_map_builder`、`boundary_detector` 增加同名 ROS 参数 `color_scheme`（默认 1）。
- 代码里不要到处写 `map.blue_cones`，先统一取“左/右边界”引用：

  ```cpp
  const auto & left_cones =
    color_scheme_ == 1 ? map.blue_cones : map.red_cones;
  const auto & right_cones =
    color_scheme_ == 1 ? map.yellow_cones : map.blue_cones;
  ```

  这样兼容期只维护一处映射，迁移完成后可删除 0 分支。
- 赛道 YAML 建议增加顶层 `scheme: fsac2027` 字段；当前加载器会忽略未知字段，
  但可用于启动时校验和告警。

如果确定不做兼容，可跳过本节，直接一次性切换；但旧地图/旧 bag 必须标记为不可直接复用。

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

如果采用 1.3 的方案，再增加 `uint8 color_scheme`。修改消息后必须重建 `wuta_msgs`
以及所有依赖包。

### 2.2 相机检测 `camera_detection`

文件：[`yolo.py`](../../WUTA-FSD/ros2_ws/src/perception/camera_detection/camera_detection/yolo.py)

现状：
- `COLOR_NAMES = ('red', 'yellow', 'blue', 'orange', 'unknown')`（L15）；
- `validate_class_names()` 接受 3 类或 4 类，4 类必须是 `0:red, 1:yellow, 2:blue, 3:orange`
  （L19-L27）；
- YOLO/ONNX/TensorRT 后端已有四类能力；
- **LW-DETR 后端仍硬编码 3 类**：`reshape(-1, 3)`、`chosen // 3, chosen % 3`（L387-L409），
  无法输出 orange，需要扩展为 4 类或暂停使用。

需要做：
1. 重新训练模型，类别顺序固定为 `0:red, 1:yellow, 2:blue, 3:orange`；
2. 更新 `yolov8sp2-int8.engine`（或新 engine）及模型元数据；
3. 若保留 LW-DETR，把最后的类别维度从 3 改为 4；
4. 训练/标注要求见第 4 节；
5. 实车验收时检查 `/camera/yolo/cones` 的 `color_probabilities`：
   红=下标 0、黄=1、蓝=2、橙=3、未知=4。

> 注意：新方案中红/橙是**起终区/起终线**，不是边界。模型不要把橙锥误判成红锥，
> 也不要把红色区域锥当成左边界参与后续规划。

### 2.3 后融合 `detection_fusion`

文件：[`detection_fusion_node_cpp.cpp`](../../WUTA-FSD/ros2_ws/src/perception/detection_fusion/src/detection_fusion_node_cpp.cpp)

颜色编号和概率数组顺序不变，因此**不需要改枚举逻辑**。需要做：

1. 确认新模型输出四类概率后，`min_color_probability`（默认 0.6）对 orange 同样生效；
2. 现有调试话题 `/perception/debug/red_*`、`/perception/debug/orange_*` 继续保留，
   分别筛选 `RED=0` 和 `ORANGE=3`；
3. 建议新增 blue/yellow 的调试筛选或至少更新文档说明：
   `red` 现在是起终区、`orange` 是起终线，不再是“边界红/标记橙”的旧关系；
4. 若训练数据里橙/红样本不平衡，优先保证 orange 的召回率（起终线漏检会影响
   起终线识别，虽然当前任务完成主要仍依赖既有任务逻辑）。

### 2.4 建图 `cone_map_builder`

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
- `publishMap()` 闭环日志（L653、L658）同步打印 blue/yellow。

> 如果采用 1.3 的 `color_scheme`，这里应使用 2.1 节提到的 `left/right` 引用，
> 而不是直接写死数组名。

#### 2.4.3 `assign_colors` 的 y 符号兜底

当前（L336-L352）：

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

#### 2.4.4 可视化

`publishVisualization` 的颜色映射（L712-L715）本身不用改：
红=红、蓝=蓝、黄=黄、橙=橙。只是语义变化，RViz 显示仍正确。

### 2.5 边界检测 `boundary_detector`（改动最大）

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
| `coneMapToPoints` L422-L424 | `red→COLOR_RED`、`blue→COLOR_BLUE`、`unknown` | `blue→左`、`yellow→右`、`unknown`；**不加入 red/orange** |
| `computeLocalFrameCenterline` L535-L536 | `add_cones(red); add_cones(blue)` | `add_cones(blue); add_cones(yellow)` |
| `computeGlobalCenterline` L714 | `red.empty() || blue.empty()` 直接返回 | `blue.empty() || yellow.empty()` |
| `computeGlobalCenterline` L772-L776 | `red↔blue` 最近邻配对 | `blue↔yellow` 配对，变量改名为 left/right |
| `computeGlobalCenterline` L937 | `min(red, blue)` 作为覆盖基准 | `min(blue, yellow)` |
| L954、L960-L961 | 预留/拼点使用 red/blue | 使用 blue/yellow（red/orange 不参与几何兜底） |
| L1129-L1130 | 置信度累加 red/blue | 累加 blue/yellow |
| `hasSevereColorImbalance` L1144-L1147 | 统计 red/blue | 统计 blue/yellow |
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
- `computePairedCenterline` 里的 `lateral_span` 判断的是左右跨度，改数组后语义自然正确；
- 但变量名 `red/blue` 必须一起改，否则后续维护极易再错；
- `coneMapToPoints` 的 `color` 字段只用于调试/几何兜底，建议把 blue/yellow 的 `color`
  设为 `COLOR_BLUE` / `COLOR_YELLOW`，不要再把 yellow 映射成 `COLOR_UNKNOWN`；
- `delaunay_min_waypoints`、`lookahead_distance` 等参数不需要因颜色变化而调整，
  但它们对发夹弯的影响仍需单独评估（见 `FSAC2027` 迁移后的回归）。

### 2.6 任务管理 `mission_manager`

文件：[`mission_manager.cpp`](../../WUTA-FSD/ros2_ws/src/system/mission_manager/src/mission_manager.cpp)

- L306 日志 `red=%zu blue=%zu` → `blue=%zu yellow=%zu`；
- 地图质量仍由 `ConeMap.quality_ok` 决定，任务机不重复做颜色数量判断；
- 如果文档/参数里还保留 `min_red_cones` / `min_blue_cones` 的旧描述，统一改为
  `min_blue_cones` / `min_yellow_cones`（实际门槛在 `cone_map_builder`，不在
  `mission_manager`）。

### 2.7 规划 `path_generator`

文件：[`path_generator_node.cpp`](../../WUTA-FSD/ros2_ws/src/planning/path_generator/src/path_generator_node.cpp)

- 不直接读取锥桶颜色，只消费 `/planning/centerline`；
- 因此颜色改造完成后，`path_generator` 不需要改逻辑；
- 但需要确认 `boundary_detector` 输出的中心线方向仍与行驶方向一致，
  特别是加速度赛项的直线拟合（由 `boundary_detector` 提供）。

### 2.8 测试 `WUTA-FSD/ros2_ws/test`

文件：[`test_cone_colors_ros.py`](../../WUTA-FSD/ros2_ws/test/test_cone_colors_ros.py)

需要更新/新增的用例：

1. `test_map_confirms_red_blue_and_keeps_orange_separate`（L201 起）：
   改为 blue/yellow 作为边界，red/orange 作为起终区/线；检查 red 不再进入边界统计。
2. `test_unknown_observations_use_red_left_blue_right_only_when_enabled`（L236 起）：
   改为 `y>=0 → blue`、`y<0 → yellow`。
3. `test_boundary_pairs_red_left_and_blue_right`（L256 起）：
   改为 `test_boundary_pairs_blue_left_and_yellow_right`，并确认 red/orange 不影响配对。
4. `test_closed_red_blue_map_produces_counterclockwise_global_centerline`（L323 起）：
   改为 blue 外圈/yellow 内圈的闭环用例，断言中心线方向。
5. `test_quality_requires_boundary_colors`（L361 起）：
   把 `left_color` 参数从 `red/yellow` 改为 `blue/yellow`，红色/橙色应判 FAIL（不作为边界）。
6. L526 起的 builder 用例：`min_red_cones/min_blue_cones` 改为
   `min_blue_cones/min_yellow_cones`，并增加“只有红/橙时地图质量 FAIL”的断言。

建议新增：
- 橙色大锥与红色小锥同时在起终区时，中心线不受影响；
- 黄色边界在闭环中始终位于右侧；
- 旧赛道 YAML（`yellow_low_cones/yellow_high_cones`）在加载时给出弃用警告。

---

## 3. SIM 改造清单

### 3.1 统一赛道 YAML 规范

新文件统一使用以下四个键：

```yaml
track:
  scheme: fsac2027        # 建议字段；加载器可忽略，但用于校验/告警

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
- 不再在新文件中使用 `yellow_low_cones` / `yellow_high_cones`；
- 旧字段可以继续被加载器读取，但应输出弃用警告（见 3.3）；
- `red_cones` / `orange_cones` 只用于起终区/线，不参与边界；
- 左右按局部行驶方向判断，闭环赛道逐段检查。

### 3.2 各赛道文件迁移

#### 3.2.1 `acceleration.yaml`

现状：`blue` 在 y=-1.60（右），`red` 在 y=+1.60（左），`yellow_low` 是 x≥75 的收车区，
`yellow_high` 为空。

新方案：

| 旧键/位置 | 新键 | 说明 |
| --- | --- | --- |
| `red_cones`（y=+1.60） | `blue_cones`（y=+1.60） | 左边界改为蓝色 |
| `blue_cones`（y=-1.60） | `yellow_cones`（y=-1.60） | 右边界改为黄色 |
| `yellow_low_cones`（x=75~175） | `red_cones` | 收车/终点区域改为小号红锥 |
| 无 | `orange_cones` | 在 x=0（计时起点）和 x=75（终点线）各加一对大号橙锥 |
| 无 | 起点区 `red_cones` | 在 x≈-0.3 起跑位置附近补一对小号红锥，与橙线错开 |
| `yellow_high_cones: []` | 删除 | 新方案不再使用大号黄锥 |

示例：

```yaml
track:
  blue_cones:     # 左边界
    - [5.000, 1.600, 0.0]
    # ...
  yellow_cones:   # 右边界
    - [5.000, -1.600, 0.0]
    # ...
  red_cones:      # 起点/终点区域（与橙线错开 1~2 m）
    - [-1.500, 1.600, 0.0]
    - [-1.500, -1.600, 0.0]
    - [76.500, 1.600, 0.0]
    - [76.500, -1.600, 0.0]
    # ...
  orange_cones:   # 起终线
    - [0.000, 1.600, 0.0]
    - [0.000, -1.600, 0.0]
    - [75.000, 1.600, 0.0]
    - [75.000, -1.600, 0.0]
```

> 注意：起终线橙锥与区域红锥不要放在同一坐标；建议橙锥贴线、红锥在线前后 1~2 m。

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

迁移脚本示例（在 `WUTA-SIM/perception_simulation/tracks/` 下执行，先备份）：

```python
import yaml
from pathlib import Path

src = Path("skidpad.yaml")
dst = src.with_name("skidpad_fsac2027.yaml")
data = yaml.safe_load(src.read_text(encoding="utf-8"))
t = data["track"]

t["scheme"] = "fsac2027"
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

现状已经是新方案：`blue=left`、`yellow=right`、`orange=start/finish`。只需要：

1. 增加 `red_cones`（起终区小号红锥），例如在 x=±1.5、y=±1.75 各放一对；
2. 确认 `orange_cones` 仍在大号橙锥的位置（当前 x=0，y=±1.75）；
3. 把所有“黄色=独立标记”的注释改为“黄色=右边界”。

#### 3.2.4 `external_fsd_dataset_track_*.yaml`

这些数据集赛道已经是 `blue=左、yellow=右`（起点朝向 +X 时 blue 的 y>0），与新规则一致，
**边界颜色不需要改**。需要做的是：

- 如果用于 FSAC 起终线验收：补充 `orange_cones`（起终线大橙）和 `red_cones`（起终区小红）；
- 如果只用于循迹算法回归：可以暂不补，但要在赛道注释中写明“缺少起终区标记”；
- 不要为了“统一”把 yellow 改成 red，否则会破坏左右边界。

### 3.3 仿真器代码

#### 3.3.1 `lidar_simulator.py`

文件：[`lidar_simulator.py`](../../WUTA-SIM/perception_simulation/lidar_sim/lidar_simulator.py)

现状：
- `CONE_SPECS`（L27-L78）已包含
  `large_orange`（0.35×0.35×0.70）、`small_red`、`small_yellow`、`small_blue`
  （均 0.20×0.20×0.30）、`large_yellow`、`unknown`；
- 赛道解析 `cone_groups`（L254-L263）已经支持 `orange_cones`、`red_cones`、
  `blue_cones`、`yellow_cones`，并保留 `yellow_low_cones` / `yellow_high_cones` 兼容。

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
2. `normalize_cone()` 校验/透传这些字段（当前只校验 color/type/size）；
3. `cone_groups` 增加弃用告警：
   - 遇到 `yellow_low_cones` / `yellow_high_cones` 时打印
     “deprecated: use red_cones/orange_cones in FSAC 2027”；
   - 新文件不要再使用这两个键。
4. `DEFAULT_CONE_TYPE` 保持 `small_blue` 可以，但建议在文档中说明
   “无类型/无颜色的锥默认按蓝色左边界处理”。

> 当前雷达仿真不模拟反射强度，`reflective_bands` 只作为元数据和可视化提示；
> 如果要验证“双反光条/黑色条纹”的识别，必须用相机渲染或实车数据。

#### 3.3.2 `lidar_sim_node.py`

文件：[`lidar_sim_node.py`](../../WUTA-SIM/perception_simulation/lidar_sim/lidar_sim_node.py)

- `_marker_color()`（L82 起）已区分 yellow/large_yellow/orange/red/blue；
- 建议增加注释：`large_orange` 现在是起终线大锥，`small_red` 是起终区小锥；
- 如果要做反光条可视化，可在 Marker 里用两段圆柱表示双条、单段表示单条，
  但这不是本次颜色迁移的必须项。

#### 3.3.3 `simulated_cone_colorizer.py`

文件：[`simulated_cone_colorizer.py`](../../WUTA-SIM/simulator_bringup/simulator_bringup/simulated_cone_colorizer.py)

映射表（L85-L91）本身不需要改：
`blue_cones→BLUE`、`yellow_cones→YELLOW`、`red_cones→RED`、`orange_cones→ORANGE`。
需要做：

- 更新注释和启动日志：`blue=左、yellow=右、red=起终区、orange=起终线`；
- 对 `yellow_low_cones` / `yellow_high_cones` 的旧文件输出弃用提示；
- 保持 `unknown_cones → UNKNOWN`。

#### 3.3.4 `track_truth_map_publisher.py`

文件：[`track_truth_map_publisher.py`](../../WUTA-SIM/simulator_bringup/simulator_bringup/track_truth_map_publisher.py)

- 映射逻辑（L136-L155）不变；
- 继续把 `yellow_low_cones` / `yellow_high_cones` 归入 `yellow_cones` 仅用于兼容，
  但新赛道应直接写 `red_cones` / `orange_cones`；
- 目前 `is_closed = False`（L161），因此真值地图不会触发冻结全局中心线；
  这与颜色改造无关，但如果要用真值地图验收，请另行处理闭环标记。

#### 3.3.5 `simulated_stereo_detections.py`

文件：[`simulated_stereo_detections.py`](../../WUTA-SIM/simulator_bringup/simulator_bringup/simulated_stereo_detections.py)

当前颜色错误模拟只交换 `RED ↔ BLUE`（L76-L78）。新方案应改为：

- 左/右边界混淆：`BLUE ↔ YELLOW`；
- 红/橙混淆：`RED ↔ ORANGE`（大小锥外观相近时更容易发生）；
- 可保留少量 `RED↔BLUE` 作为旧模型回归，但主用例应覆盖新的混淆对。

这样 `detection_fusion` 的颜色门限和建图投票才有针对新方案的压力测试。

### 3.4 仿真测试

- [`test_lidar_core.py`](../../WUTA-SIM/perception_simulation/tests/test_lidar_core.py)
  - `test_skidpad_uses_four_cone_classes_and_sizes`（L174 起）：迁移后不再有
    `small_red=29` / `small_blue=29` 的旧数量，改为 `small_blue=29`、`small_yellow=29`、
    `small_red=4`、`large_orange=4`；尺寸断言改为 0.35×0.35×0.70（orange）。
  - `test_color_without_type_selects_matching_id_and_dimensions`（L208 起）：
    保留 `red=0`、`yellow=1`、`blue=2`、`orange=3`、`unknown=4`；
    增加 `reflective_bands` 断言（如果实现）。
  - `test_yaml_colors_and_ids_survive_scan`（L248 起）：继续验证颜色透传，
    可增加 `orange` 大锥的尺寸断言。
- [`test_simulated_cone_colorizer.py`](../../WUTA-SIM/simulator_bringup/test/test_simulated_cone_colorizer.py)
  - 字段→颜色映射保持不变；
  - 把示例赛道改成新语义（blue 左/yellow 右/red 区域/orange 线）；
  - 增加旧 `yellow_low_cones` 触发弃用告警的用例。

---

## 4. 视觉模型重训规范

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
5. 如果继续使用 LW-DETR，先完成 3→4 类改造。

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

消息字段变更（如果增加 `color_scheme`）后，必须全量重建依赖包，不能只用 `--skip-build`。

### 5.2 仿真验收

```bash
# 1) 真值地图 + 新颜色：验证规划左右是否正确
./start_simulator.sh --rviz use_track_truth_map:=true

# 2) 仅补颜色：验证在线建图/融合的颜色链路
./start_simulator.sh --rviz use_simulated_cone_colors:=true

# 3) 完整感知：验证相机/雷达/融合
./start_simulator.sh --rviz use_detection_fusion:=true
```

检查项：

```bash
ros2 topic echo /mapping/cone_map --once
# 期望：blue_cones 为左边界、yellow_cones 为右边界；
#       red_cones 只出现在起终区；orange_cones 只出现在起终线。

ros2 topic echo /planning/centerline --once
# 期望：中心线在赛道内，方向与行驶方向一致；发夹弯不跨到对面。

ros2 topic echo /perception/fused/cones --once
# 期望：橙色 color=3，红色 color=0，黄色 color=1，蓝色 color=2。
```

建议增加一个赛道左右自检脚本（可放在 `WUTA-SIM/tools/`，不强制）：
对起点 `start_pose.yaw` 方向，取最近的 blue/yellow 锥，计算叉积符号，
blue 应在左侧（叉积 z>0）、yellow 应在右侧（叉积 z<0）。

### 5.3 回归清单

- [ ] `wuta_msgs` 重建，`ConeMap` 分组注释更新；
- [ ] 相机模型四类加载成功，`color_probabilities` 长度 5、顺序正确；
- [ ] 建图质量门槛改为 blue/yellow，红/橙不参与；
- [ ] `assign_colors` 只在直线赛项启用；
- [ ] `boundary_detector` 全部 red/blue 引用改为 blue/yellow；
- [ ] 加速度直线拟合使用 blue/yellow；
- [ ] skidpad/acceleration 赛道完成颜色迁移；
- [ ] trackdrive/外部数据集补起终区红锥和起终线橙锥（按需）；
- [ ] 仿真测试通过；
- [ ] FSD 颜色回归测试通过；
- [ ] `docs/explanation/ARCHITECTURE.md` 同步更新。

---

## 6. 风险与注意事项

1. **不要改枚举值**：`RED=0` 是有效类别，不能用 `color > 0` 判断“有颜色”；
   所有判断必须与 `COLOR_UNKNOWN` 比较。
2. **黄色不再是“可忽略的标记”**：新方案中 yellow 是右边界，遗漏会导致中心线只剩单侧。
3. **红色不再参与边界**：如果只改 YAML 不改代码，规划会把起终区红锥当作左边界，
   产生横跨赛道的错误中心线。
4. **橙色是大号锥**：与红色小锥的尺寸差异明显，训练时不要只依赖颜色，也要利用尺寸/双条特征。
5. **左右依赖行驶方向**：闭环赛道不能按 map 的 y 正负统一判左右；建图的 y 符号兜底
   只适用于直线赛项。
6. **旧数据不可直接复用**：旧 rosbag、旧 `cone_map.yaml` 的颜色语义与 2027 不同；
   如无 `color_scheme` 字段，必须重新录制/重建。
7. **仿真保真度限制**：当前雷达仿真不模拟反光条强度，相机仿真只输出颜色类别；
   单/双反光条、黑色条纹的识别能力必须用实车或渲染图像验证。

---

## 7. 文件索引

| 模块 | 文件 | 改动 |
| --- | --- | --- |
| 消息 | [`Cone.msg`](../../WUTA-FSD/ros2_ws/src/common/wuta_msgs/msg/Cone.msg) | 注释/语义；可选 scheme |
| 消息 | [`ConeMap.msg`](../../WUTA-FSD/ros2_ws/src/common/wuta_msgs/msg/ConeMap.msg) | 分组注释；可选 `color_scheme` |
| 相机 | [`yolo.py`](../../WUTA-FSD/ros2_ws/src/perception/camera_detection/camera_detection/yolo.py) | 四类模型；LW-DETR 扩展 |
| 融合 | [`detection_fusion_node_cpp.cpp`](../../WUTA-FSD/ros2_ws/src/perception/detection_fusion/src/detection_fusion_node_cpp.cpp) | 颜色门限/调试语义 |
| 建图 | [`cone_map_builder.cpp`](../../WUTA-FSD/ros2_ws/src/mapping/cone_map_builder/src/cone_map_builder.cpp) | 质量门槛、y 符号兜底 |
| 建图 | [`cone_map_builder.yaml`](../../WUTA-FSD/ros2_ws/src/mapping/cone_map_builder/config/cone_map_builder.yaml) | `min_blue_cones` / `min_yellow_cones` |
| 建图 | [`cone_map_builder.hpp`](../../WUTA-FSD/ros2_ws/src/mapping/cone_map_builder/include/cone_map_builder/cone_map_builder.hpp) | 默认值/成员名 |
| 规划 | [`boundary_detector_node.cpp`](../../WUTA-FSD/ros2_ws/src/planning/boundary_detector/src/boundary_detector_node.cpp) | 全部 red/blue → blue/yellow |
| 规划 | [`boundary_detector.yaml`](../../WUTA-FSD/ros2_ws/src/planning/boundary_detector/config/boundary_detector.yaml) | 注释/参数说明 |
| 任务 | [`mission_manager.cpp`](../../WUTA-FSD/ros2_ws/src/system/mission_manager/src/mission_manager.cpp) | 日志 blue/yellow |
| 测试 | [`test_cone_colors_ros.py`](../../WUTA-FSD/ros2_ws/test/test_cone_colors_ros.py) | 红/蓝 → 蓝/黄用例 |
| 仿真 | [`lidar_simulator.py`](../../WUTA-SIM/perception_simulation/lidar_sim/lidar_simulator.py) | ConeSpec 反光条元数据、弃用告警 |
| 仿真 | [`lidar_sim_node.py`](../../WUTA-SIM/perception_simulation/lidar_sim/lidar_sim_node.py) | 标记/注释 |
| 仿真 | [`simulated_cone_colorizer.py`](../../WUTA-SIM/simulator_bringup/simulator_bringup/simulated_cone_colorizer.py) | 注释/弃用提示 |
| 仿真 | [`track_truth_map_publisher.py`](../../WUTA-SIM/simulator_bringup/simulator_bringup/track_truth_map_publisher.py) | 注释/兼容说明 |
| 仿真 | [`simulated_stereo_detections.py`](../../WUTA-SIM/simulator_bringup/simulator_bringup/simulated_stereo_detections.py) | 颜色混淆对改为 BLUE↔YELLOW、RED↔ORANGE |
| 赛道 | [`acceleration.yaml`](../../WUTA-SIM/perception_simulation/tracks/acceleration.yaml) | 红/蓝交换、红区、橙线 |
| 赛道 | [`skidpad.yaml`](../../WUTA-SIM/perception_simulation/tracks/skidpad.yaml) | 旧 blue→yellow、旧 red→blue、yellow_low→red、yellow_high→orange |
| 赛道 | [`trackdrive.yaml`](../../WUTA-SIM/perception_simulation/tracks/trackdrive.yaml) | 已是新方案，补 red |
| 赛道 | `external_fsd_dataset_track_*.yaml` | 已是蓝左/黄右，按需补红/橙 |
| 文档 | [`ARCHITECTURE.md`](../explanation/ARCHITECTURE.md) | 颜色分层约定、ConeMap 分组、boundary/mission 说明 |

---

## 8. 建议实施顺序

1. 先改 `wuta_msgs` 注释（和可选的 `color_scheme`），重建消息；
2. 改 `cone_map_builder` 的质量门槛与 y 符号兜底；
3. 改 `boundary_detector` 的全部配对逻辑（最大工作量）；
4. 改 `mission_manager` 日志和测试；
5. 改 SIM 赛道 YAML（先 `skidpad.yaml`、`acceleration.yaml`，再补 `trackdrive.yaml` 红锥）；
6. 改 SIM 仿真器元数据和测试；
7. 重训相机模型并替换 engine；
8. 按第 5 节做仿真与实车验收；
9. 更新 `ARCHITECTURE.md`，并在 PR 中注明规则版本。

如果时间紧，至少先完成 1~5 和第 7 步的模型准备；第 3 步不做完，FSD 会在新颜色赛道上
出现“红锥当左边界、黄色右边界被忽略”的系统性错误。
