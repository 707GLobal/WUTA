# 锥桶颜色：模型、融合、建图与规划

本文描述 2026-10-02 更新后的实现。当前赛道约定为**沿行驶方向红色在左、蓝色在右**。
完整话题、消息和 QoS 见 [ROS 接口](ROS_INTERFACE.md)，构建与测试见
[开发指南](DEVELOPMENT.md)，启动与升级见 [部署手册](DEPLOYMENT.md)。

## 1. 模型编号与 FSD 编号

已读取实机默认 `yolov8sp2-int8.engine` 及备用 `best-new.engine` 的类别元数据，
两者均为 `0:red, 1:yellow, 2:blue`。FSD 按同一编号传递颜色：

| 编号 / 概率下标 | 模型类别 | FSD 常量 | ConeMap 分组 | 当前用途 |
| --- | --- | --- | --- | --- |
| 0 | red | `Cone.COLOR_RED` | `red_cones` | 左边界 |
| 1 | yellow | `Cone.COLOR_YELLOW` | `yellow_cones` | 独立黄色标记锥 |
| 2 | blue | `Cone.COLOR_BLUE` | `blue_cones` | 右边界 |
| 3 | 当前三类模型不输出 | `Cone.COLOR_ORANGE` | `orange_cones` | 保留真实橙锥类别 |
| 4 | 当前模型不输出 | `Cone.COLOR_UNKNOWN` | `unknown_cones` | 未匹配、弱证据或未确认颜色 |

编号定义位于 [Cone.msg](../WUTA-FSD/ros2_ws/src/common/wuta_msgs/msg/Cone.msg)，
`Cone()` 的缺省颜色为 UNKNOWN=4。RED=0 是有效类别，代码不能用 `color > 0`
或 `if color` 判断是否有颜色，必须与 `COLOR_UNKNOWN` 比较。

相机消息没有单独的 `class_id` 字段；类别通过五项概率数组传递：
`color_probabilities = [RED, YELLOW, BLUE, ORANGE, UNKNOWN]`。
例如红锥证据可表示为 `[0.90, 0.02, 0.01, 0.00, 0.07]`。
模型的原始类别分数写入同号下标，归一化后未分配的证据写入下标 4；这个处理不改变类别编号。

PT、ONNX 和 YOLO TensorRT 后端检查模型类别顺序，只接受上述前三类，或增加
`3:orange` 的四类模型。顺序不同会报错；`red_color` 参数已移除。
LW-DETR 后端也按训练约定直接使用 `0:red, 1:yellow, 2:blue`。
保留 ORANGE 并不意味着当前三类模型具备橙锥识别能力。

## 2. 颜色在算法中的传递

| 阶段 | 输入 → 输出 | 颜色处理 |
| --- | --- | --- |
| 相机检测 | 模型 → `/camera/yolo/cones` | 原始类别编号写入五项概率的同号下标；保留曝光时间和左目光学帧 |
| 双目适配 | `/camera/yolo/cones` → `/perception/camera/cones` | 补充深度位置/协方差，保持颜色概率；没有深度仍可保留检测框 |
| 雷达检测 | 点云 → `/perception/lidar/cones_raw` | 雷达几何不能识别颜色，输出 UNKNOWN=4 |
| 后融合 | 雷达和相机 → `/perception/fused/cones` | 对成功关联的目标取概率最大下标；非 UNKNOWN 且满足颜色门限时直接写入 `Cone.color` |
| 建图 | `/perception/fused/cones` → `/mapping/cone_map` | 同一轨迹累计颜色票，分别进入红、黄、蓝、橙、未知分组 |
| 边界检测 | ConeMap → 局部/全局中心线 | 红左、蓝右配对；黄锥和橙锥不参加边界配对，几何兜底使用红/蓝/未知锥 |
| 任务管理 | ConeMap → 比赛准入 | 用红/蓝数量、颜色平衡与平均置信度检查地图质量 |

相机颜色不直接创建地图地标。实机默认仅发布与相机框关联的雷达目标；框引导聚类也必须
找到真实点簇。融合输出保留雷达采样时间和坐标帧，`confidence` 不代表完整颜色概率。
融合的 C++ 和 Python 实现都接受有效的红色编号 0。

实机颜色接受门限为 `fusion_min_color_probability=0.6`。融合入口设置
`assign_colors=false`、`allow_semantic_color_correction=true`、
`semantic_color_confirmation_hits=3`，地图需同一轨迹至少三次颜色支持，且领先颜色
占有效颜色票数至少 70% 才确认；不是要求连续三次。单帧红框或红色融合目标不等于
地图已经生成确认的 `red_cones`。

只在启用 `assign_colors` 且观测为 UNKNOWN 时，建图才允许位置猜色：
传感器坐标 `y >= 0` 猜红色、`y < 0` 猜蓝色。该兜底要求传感器侧向轴与车体对齐，
不能用于任意相机光学帧；融合模式关闭它。已经收到语义颜色的轨迹优先使用语义票。

任务准入参数为 `min_red_cones` 和 `min_blue_cones`，默认各 12；黄色和橙色数量
不补足边界数量。高/低黄锥目前均为 YELLOW，没有独立尺寸类别。
黄色标记不会自动触发停车，停车与完成逻辑仍由既有规划和任务状态机决定。

## 3. 红锥和橙锥调试

在仓库根目录执行，首次升级先完成 [部署手册](DEPLOYMENT.md) 中的重新构建：

```bash
# 当前模型红锥：只看本帧位置和 XYZ，不累积地图
./start_hardware_fusion.sh --skip-build --debug-red --rviz

# 实际橙锥类别：需要能提供 ORANGE=3 的输入
./start_hardware_fusion.sh --skip-build --debug-orange --rviz

# 正常感知与累积建图
./start_hardware_fusion.sh --skip-build --rviz
```

两种调试模式要求 C++ 融合后端，不能同时启用。它们分别选择
`hardware_debug_red.rviz` / `hardware_debug_orange.rviz`，发布
`/perception/debug/red_*` / `/perception/debug/orange_*`，并停用 cone_map_builder。
每帧清除旧标记，标记 0.25 s 过期；优先相机引导原始点云局部聚类，失败时可使用正常
融合输出。当前三类模型下橙锥调试没有目标是预期结果，不能把红锥改成橙锥来填充。
若自定义 field YAML 启用了某个调试模式，恢复建图时需将对应开关设回 false。

## 4. 旧配置与数据迁移

### 配置

- 删除自定义 field YAML、launch 命令中的 `red_color`；统一调参解析器不再接受这个键。
- 任务管理旧的左边界数量参数 `min_blue_cones` 改为 `min_red_cones`，
  旧的右边界数量参数 `min_yellow_cones` 改为 `min_blue_cones`，按实际左右要求填写值。
  仓库默认 YAML 与 GUI 已更新，外部参数文件也需同步。
- 外部相机发布器须输出五项概率；使用同号的 RED/YELLOW/BLUE/ORANGE/UNKNOWN，
  不能继续输出旧的 `[UNKNOWN, BLUE, YELLOW, ORANGE]` 四项数组。
- 构建 FSD 消息及相关节点，再构建模拟 overlay，重启所有节点。
  `--skip-build` 只适用于已经完成本次升级的 install 空间。

### 旧整数颜色地图和 rosbag

| 旧编号 | 旧语义 | 新编号 | 迁移限制 |
| --- | --- | --- | --- |
| 0 | UNKNOWN | 4 | 按记录版本转换 |
| 1 | BLUE | 2 | 保持真实蓝色语义 |
| 2 | YELLOW | 1 | 保持真实黄色语义 |
| 3 | ORANGE，也可能来自旧模型 red 映射 | 3 或 0 | 必须核实数据来源，不能统一改成红色 |

此前默认把模型 red 映射为 ORANGE，旧数据因而可能丢失“真实红/真实橙”的区别。
仅凭旧 `color=3` 不能恢复物理颜色。应优先重录/重建；若显式迁移，需依据原始
模型类别或记录场景确定语义，并转换消息结构。新增 `ConeMap.red_cones` 和五项概率
改变了 ROS 消息结构，旧 rosbag 不能直接混用新节点。

builder 保存的 YAML 使用 `cone_map` 下的整数 `color`，当前未写入颜色版本号；
保留录制/建图日期与代码版本，避免把旧数字按新枚举解释。

### 仿真赛道 YAML

模拟器、颜色注入与真值地图都保留 YAML 物理颜色；`red_cones` 不再并入黄色。
模拟器归一化只提供 `color` 的字典时也选择对应锥型、尺寸和编号；
`unknown_cones` 保持 UNKNOWN=4。颜色/锥型冲突或显式旧 `color_id` 会报错，
避免外部数据的显示颜色与内部编号不一致。
按行驶方向核验红左、蓝右。旧蓝左/黄右布局必须另行更新后才适合当前规划验收；
仅修改整数编号不会改变赛道颜色或左右位置。

例如车沿 `+X` 行驶的直线局部布局可写为：

```yaml
track:
  red_cones: [[0, 2], [5, 2], [10, 2]]
  blue_cones: [[0, -2], [5, -2], [10, -2]]
  yellow_cones: []
  orange_cones: []
```

该片段只展示颜色约定，不是可完成比赛的赛道。闭环赛道左右应按局部行驶方向判断，
不能统一按 map 的 y 正负分组。使用绝对 `track_file:=/path/to/track.yaml`
确保 LiDAR、模拟相机、颜色节点与真值地图加载同一文件。

## 5. 验收与实现位置

依次检查 `/camera/yolo/cones` 的红色证据在下标 0，
`/perception/fused/cones` 的已关联红锥为 `color: 0`，
`/mapping/cone_map` 经多次确认后出现 `red_cones`，以及红左/蓝右对应的中心线方向。
同时确认真实橙色不会出现在 `red_cones`，未知色为 4。
回归测试命令和 2026-10-02 的结果见 [开发指南](DEVELOPMENT.md#锥桶颜色回归验证)。
自动回归覆盖颜色传递与规划语义，实机错色、多锥遮挡、时基和外参仍需现场验收。
模拟器另有 17 项核心回归，覆盖仅颜色输入、冲突拒绝及 YAML 到实际扫描的五类编号；
运行命令见 [开发指南](DEVELOPMENT.md#模拟器颜色补全验证)。

| 实现 | 文件 |
| --- | --- |
| 消息与分组 | [Cone.msg](../WUTA-FSD/ros2_ws/src/common/wuta_msgs/msg/Cone.msg)、[ConeMap.msg](../WUTA-FSD/ros2_ws/src/common/wuta_msgs/msg/ConeMap.msg)、[CameraConeDetection.msg](../WUTA-FSD/ros2_ws/src/common/wuta_msgs/msg/CameraConeDetection.msg) |
| 相机同号输出与模型检查 | [yolo.py](../WUTA-FSD/ros2_ws/src/perception/camera_detection/camera_detection/yolo.py) |
| C++ 融合与调试 | [detection_fusion_node_cpp.cpp](../WUTA-FSD/ros2_ws/src/perception/detection_fusion/src/detection_fusion_node_cpp.cpp) |
| 颜色票与地图发布 | [cone_map_builder.cpp](../WUTA-FSD/ros2_ws/src/mapping/cone_map_builder/src/cone_map_builder.cpp) |
| 红左/蓝右边界 | [boundary_detector_node.cpp](../WUTA-FSD/ros2_ws/src/planning/boundary_detector/src/boundary_detector_node.cpp) |
| 比赛准入 | [mission_manager.cpp](../WUTA-FSD/ros2_ws/src/system/mission_manager/src/mission_manager.cpp) |
