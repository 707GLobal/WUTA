# 赛车 URDF + RViz RobotModel 可视化方案

> 状态：设计稿，尚未实现。
> 适用：`WUTA-SIM/simulator_bringup/rviz/wuta_simulator.rviz` 中的赛车 1:1 可视化。
> 关联代码：`WUTA-SIM/vehicle_model`、`WUTA-SIM/simulator_bringup`。

## 1. 目标与边界

目标：在现有 RViz 配置中，用 URDF + `robot_state_publisher` + `RobotModel` 显示一台与赛道同比例的赛车，并让前轮随实际转角偏转、四轮随车速滚动。

边界：

- 纯可视化，不参与 LiDAR 点云生成、感知、定位、控制或碰撞。
- 不改变现有 `map -> odom -> base_link` 定位 TF。
- 不在 URDF 中重复定义 `lidar`、`sim_camera_left_optical_frame` 等已有静态 TF。
- 不引入 Gazebo、物理引擎或碰撞仿真。

选择 URDF 而不是 `Marker` 的原因：URDF 可以表达转向关节和车轮旋转关节，RViz 的 `RobotModel` 会自动按 `/joint_states` 更新关节，后续做车轮动画、悬架动画时不需要换方案。代价是需要维护一份描述文件和网格资源。

## 2. 总体数据流

```text
vehicle_model
  ├─ /sim/ground_truth (Odometry, map -> base_link, 50 Hz)   [已有]
  └─ /joint_states     (JointState, 50 Hz)                    [新增]
             │
             ▼
robot_state_publisher
  ├─ /robot_description (String, transient_local)             [新增]
  └─ TF: base_link -> 转向节 -> 车轮                          [新增]
             │
             ▼
RViz2
  ├─ RobotModel display（订阅 /robot_description）
  └─ TF: map -> odom -> base_link -> 车轮
```

现有 TF 链保持不变：

```text
map
 └─ odom            静态，simulator.launch.py
     └─ base_link  动态，EKF 或 simulation_bridge 真值
         ├─ lidar  静态，simulator.launch.py
         └─ 车辆关节链（本方案新增，由 robot_state_publisher 发布）
```

## 3. 坐标、尺度与 base_link 约定

### 3.1 单位与轴向

- 全部使用米（m）和弧度（rad），遵循 ROS REP-103：x 向前、y 向左、z 向上。
- RViz 的 `Fixed Frame` 保持 `map`，不需要改。
- 赛道 YAML、锥桶尺寸、LiDAR 仿真都已经是米制，因此“1:1”不需要在 URDF 或 RViz 里额外缩放：网格按米建模，`<mesh>` 不写 `scale` 或写 `scale="1 1 1"` 即可。

### 3.2 base_link 定义

当前仿真中 `vehicle_model` 把车辆位姿的 `z` 固定为 0，`base_link` 位于地面；同时 `lf` 表示质心到前轴的距离。本方案按这一约定设计；如果实车 `base_link` 实际定在后轴中心或几何中心，应以实车标定为准，并相应调整关节的 x 坐标。约定如下：

- `base_link` 原点：车辆质心在地面上的投影，`z = 0`。
- x 轴向前，前轴在 `x = +lf`，后轴在 `x = -(wheel_base - lf)`。
- y 轴向左，左侧车轮 `y > 0`，右侧车轮 `y < 0`。
- 车轮旋转轴为 `+y`，前轮转向轴为 `+z`。
- 车轮中心高度为车轮半径 `R`。

当前参数（来自 `WUTA-SIM/vehicle_model/src/vehicle_model/config/vehicle_model.yaml`）：

| 参数 | 当前值 | 说明 |
| --- | --- | --- |
| `wheel_base` | 1.614 m | 轴距 |
| `lf` | 0.77 m | 质心到前轴 |
| `lr` | 0.844 m | 质心到后轴，由 `wheel_base - lf` 派生 |
| `max_steer_angle` | 28° | 前轮最大转角 |

如果以后把 `base_link` 改到质心高度或后轴中心，必须同步修改 `vehicle_model`、定位和 LiDAR 安装高度；本方案不建议这样做。

## 4. 建模交付清单

### 4.1 需要提供的文件

建议放在 `WUTA-SIM/vehicle_model/src/vehicle_model/meshes/`：

```text
meshes/
├── body.dae               # 车体（不含四个车轮）
├── wheel_fl.dae           # 左前轮，可选
├── wheel_fr.dae           # 右前轮，可选
├── wheel_rl.dae           # 左后轮，可选
└── wheel_rr.dae           # 右后轮，可选
```

如果四个车轮完全对称，可以只提供一个 `wheel.dae`，四个轮共用；如果轮胎有方向性花纹或轮辋左右不同，则分别提供。

如果源文件是 CATIA 总装（`CATProduct`），不需要先手工拆成这些文件，按第 5 节的流程从总装整体导出、在 Blender 中拆分即可。

### 4.2 网格格式与原点

| 项目 | 要求 |
| --- | --- |
| 格式 | `.dae` 优先（可带材质、颜色、纹理）；`.stl` 可用但只能整体单色 |
| 单位 | 米。CATIA/SolidWorks 导出时如果选毫米，URDF 需要 `scale="0.001 0.001 0.001"`，不推荐 |
| 坐标系 | Z 向上、X 向前、Y 向左 |
| 车体原点 | `base_link` 原点（质心地面投影），即轮胎接地面中心附近 |
| 车轮原点 | 车轮几何中心，旋转轴沿 `+y` |
| 车体网格内容 | 只含车身、座舱、空套、悬架等非转动部件，不包含四个车轮 |
| 车轮网格内容 | 只含轮胎/轮辋，原点在轮心；左右对称网格可复用 |
| 三角面数 | 单链接建议小于 10 万三角面；过重会拖慢 RViz |
| 材质 | DAE 内嵌材质/纹理，或在 URDF 中用 `<material>` 指定单色 |

如果 CAD 原点不是 `base_link`，不需要重新导出，在 URDF 的 `<visual><origin xyz="..." rpy="..."/>` 中补偿即可；需要提供偏移量（建议同时给毫米和米）和旋转角。

### 4.3 需要提供的尺寸

以下尺寸用于生成 URDF 关节位置，也用于 RViz 里用 Measure 工具校验 1:1：

| 参数 | 符号 | 说明 | 当前状态 |
| --- | --- | --- | --- |
| 轴距 | `wheel_base` | 前轴到后轴 | 1.614 m，已有 |
| 质心到前轴 | `lf` | 用于确定前后轴 x 坐标 | 0.77 m，已有 |
| 前轮距 | `front_track` | 左前轮中心到右前轮中心 | 待提供 |
| 后轮距 | `rear_track` | 左后轮中心到右后轮中心 | 待提供 |
| 车轮半径 | `wheel_radius` | 轮心到地面 | 待提供 |
| 车轮宽度 | `wheel_width` | 轮胎宽度 | 待提供 |
| 整车长度 | `overall_length` | 不含空套或含空套需注明 | 待提供，用于验收 |
| 整车宽度 | `overall_width` | 最宽处 | 待提供，用于验收 |
| 整车高度 | `overall_height` | 地面到最高点 | 待提供，用于验收 |

`front_track`、`rear_track`、`wheel_radius`、`wheel_width` 的示例值必须来自实车或 CAD，不能直接套用常见 FSAE 参数。

### 4.4 建模检查清单

- [ ] 车体网格不含车轮，车轮网格不含车身。
- [ ] 所有网格单位为米，导入 RViz 后轴距应为 1.614 m。
- [ ] 车体原点在 `base_link`，轮胎最低点在 `z = 0`。
- [ ] 四个车轮原点在轮心，旋转轴为 `+y`。
- [ ] 左右车轮位置关于 `xoz` 平面对称。
- [ ] DAE 纹理使用相对路径或内嵌，避免 `package://` 之外找不到贴图。
- [ ] 网格面数已精简，RViz 旋转不卡顿。

## 5. 从 CATIA 总装模型转换

### 5.1 推荐路线

```text
CATIA CATProduct（总装，mm）
  └─ 整体导出 STL（保留装配坐标）
       └─ Blender：缩放 0.001 → 对齐轴向 → 拆分车轮/车体
            → 设置链接原点 → 减面 → 赋材质
              └─ 每个链接导出一个 DAE
                   └─ URDF 引用 meshes/*.dae
```

优先导出**整体 STL**，而不是逐个 `CATPart` 导出。原因是总装里各零件的相对位置最可靠；逐个零件导出很容易丢掉装配变换，导致车轮位置不对。整体 STL 导入 Blender 后，再按车轮/车体拆分即可。

CATIA 通常安装在 Windows 上；在 Windows 导出 STL 后，把文件拷贝到 Ubuntu 的 `~/Downloads` 或仓库外的临时目录，再用 Blender 处理。最终只需要把生成的 `meshes/*.dae` 放进 `vehicle_model` 包。

如果必须保留 CATIA 的装配树、颜色和材质，可以走 STEP AP242 → FreeCAD/Blender → DAE，但步骤更多，材质也不一定完整。本仓库以“整体 STL → Blender → 每链接 DAE”为主路线。

不推荐的做法：

- 直接导出 3DXML 后指望 Blender/RViz 读取：两者都不能直接打开。
- 用负 `scale` 做左右镜像：法线会翻转，RViz 中会发黑。
- 整车 STL 只作为一个链接导入 URDF：车轮无法转向和滚动。
- 把毫米坐标直接写进 URDF 再靠 `scale="0.001"` 补救：容易在后续测量、减面和碰撞中反复出错，建议在 Blender 里就统一成米。

### 5.2 导出前在 CATIA 中确认

1. 打开 `CATProduct`，执行 `Update All`，确保总装是最新状态。
2. 确认整车坐标：车头指向哪个轴、Z 是否向上、单位是否为毫米。不要假设 CATIA 的 X/Y 就等于 ROS 的 X/Y。
3. 用 Measure 工具记录以下点（单位 mm）：
   - 前轴中心、后轴中心；
   - 四个车轮中心；
   - 轮胎最低点所在的地面平面；
   - 选定的 `base_link` 点（默认质心地面投影）。
4. 如果 CATIA 中已经赋了材料密度，用 Measure Inertia 读取质心；如果没有，明确选一个替代点（例如后轴中心），并同步修改本文第 3.2 节和 `vehicle_model` 的约定。
5. 记录整车总长、总宽、总高，后面验收用。

CATIA 默认通常是 Z 向上，但车头可能是 +X，也可能是 +Y，必须实测确认。常见对应关系：

| CATIA 车头方向 | 在 Blender 中绕 Z 旋转 | 说明 |
| --- | --- | --- |
| `+X` | 0° | 已符合 ROS |
| `+Y` | -90° | 把 +Y 转到 +X |
| `-X` | 180° | 车头掉头 |
| `-Y` | +90° | 把 -Y 转到 +X |

旋转后还要确认左侧是 `+Y`；如果左右反了，说明原模型是镜像的，应检查 CATIA 的 Y 轴方向，不要用负缩放修正。

### 5.3 CATIA 导出整体 STL

1. 选中整个 `CATProduct`。
2. `File > Save As`，类型选 `.stl`。
3. 在 STL 保存选项中设置（不同 CATIA 版本名称略有差异）：
   - 格式：Binary；
   - 一个文件，不要按零件拆分；
   - Tessellation：弦高约 0.2 mm、步长约 1 mm、角度 15°~20°；如果界面是质量滑块，选偏精细档；
   - 保留装配坐标，不要选局部坐标系。
4. 保存为 `vehicle_assembly.stl`。
5. 如果文件超过 200 MB，先适当放粗弦高/步长，最后在 Blender 里减面。

如果当前 CATIA 版本只能按零件导出 STL，必须确认每个零件都用装配坐标导出；否则改用 STEP 路线，不要让每个零件带各自的局部原点。

### 5.4 Blender 处理步骤

安装并确认版本：

```bash
sudo apt install blender
blender --version
```

如果 Collada 导出器不可用，在 `Preferences > Add-ons` 中启用 `Import-Export: Collada`。

#### 第 1 步：导入与缩放

1. 新建场景，删除默认 Cube。
2. `File > Import > STL`，选择 `vehicle_assembly.stl`。
3. 导入选项中把 Scale 设为 `0.001`（CATIA 单位是 mm），导入后整车长度应是 2.5~3.5 m 量级，而不是 2500~3500。
4. 全选（`A`），`Ctrl+A > All Transforms`，应用缩放，避免导出时残留缩放。

#### 第 2 步：轴向对齐

1. 把 3D 光标放到 `base_link` 点：可以在 `N` 面板的 `View > 3D Cursor` 中直接输入坐标，或用吸附工具定位到该点。
2. 把枢轴点设为 3D 光标（`.` 键 > `3D Cursor`），这样旋转时车体围绕 `base_link` 转，而不是围绕世界原点乱甩。
3. 全选（`A`），根据车头方向按第 5.2 节的表绕 Z 轴旋转。
4. 确认车头 `+X`、左侧 `+Y`、上方 `+Z`，然后 `Ctrl+A > Rotation` 应用旋转。

#### 第 3 步：把 base_link 移到世界原点

这样后续车轮的物体 Location 就是 URDF 里的关节原点，不需要再手算偏移。

1. 此时 3D 光标仍在 `base_link` 点。
2. 全选所有网格。
3. 在 `Python Console` 中执行下面脚本，把光标点平移到世界原点：

```python
import bpy

cursor = bpy.context.scene.cursor.location.copy()
for obj in bpy.context.selected_objects:
    if obj.type == 'MESH':
        obj.location -= cursor

bpy.context.scene.cursor.location = (0.0, 0.0, 0.0)
```

4. 检查轮胎最低点是否在 `z = 0`；如果差一点，用测量工具确认是网格精度还是 `base_link` 点选错。

#### 第 4 步：拆分车体和车轮

1. 进入编辑模式，选中一个车轮的所有连通面，按 `P > Selection` 分离；四个车轮重复。
2. 如果车轮由轮胎、轮辋两个壳体组成，先把它们一起选中合并，再作为一个车轮分离。
3. 或者按 `P > By Loose Parts` 先拆散，再把属于车体的碎片选中后 `Ctrl+J` 合并。
4. 分别命名为 `body`、`wheel_fl`、`wheel_fr`、`wheel_rl`、`wheel_rr`。
5. 如果车轮和悬架连在一起，按几何边界手动选择分离；宁可多花时间，也不要把车轮留在车体里。

#### 第 5 步：设置每个链接的原点

1. 车体：3D 光标放在世界原点，`Object > Set Origin > Origin to 3D Cursor`。车体 Location 应为 `(0, 0, 0)`。
2. 每个车轮：3D 光标放到该轮中心，`Set Origin to 3D Cursor`；完全对称的轮胎也可以用 `Origin to Geometry`，但要检查 Location 是否等于轮心。
3. 读取每个车轮的 Location（米），这就是 URDF 关节原点：

| 车轮 | 期望 Location `(x, y, z)` |
| --- | --- |
| 左前 | `(lf, +front_track/2, wheel_radius)` |
| 右前 | `(lf, -front_track/2, wheel_radius)` |
| 左后 | `(-(wheel_base - lf), +rear_track/2, wheel_radius)` |
| 右后 | `(-(wheel_base - lf), -rear_track/2, wheel_radius)` |

4. 校验：轴距应为 `1.614 m`，前轮 x 约 `+0.77 m`，后轮 x 约 `-0.844 m`；左轮 y 为正、右轮 y 为负；z 约等于车轮半径。

#### 第 6 步：减面与材质

1. 对车体和每个车轮分别加 `Decimate > Collapse`，目标每个链接 5 万~10 万三角面，应用修改器。
2. 进入编辑模式，全选后 `Shift+N`（Recalculate Outside）重算法线；如果导入后发现局部发黑或缺失，多半是法线翻转。
3. STL 没有材质和 UV。给车体一个主色材质，轮胎黑色、轮辋金属灰。
4. 如果需要完整涂装、贴花或赞助商 Logo，需要额外的 UV 和纹理，工作量会明显增加；建议先完成纯色版本，再迭代涂装。

#### 第 7 步：导出每个链接的 DAE

1. 先记录第 5 步得到的车轮 Location，后面填 URDF 用。
2. 选中 `body`，`File > Export > Collada (.dae)`，勾选 `Selection Only` 和 `Apply Modifiers`，保存为 `body.dae`。
3. 车轮分别导出为 `wheel_fl.dae`、`wheel_fr.dae`、`wheel_rl.dae`、`wheel_rr.dae`；如果四轮完全对称，可以只导出一个 `wheel.dae` 复用。
4. **导出前把待导出物体的 Location 临时设为 0**（`N` 面板 `Item > Location`），导出后 `Ctrl+Z` 恢复，或复制一份、把副本清零后导出。这样 DAE 内部以该链接原点为中心，URDF 的 `joint origin` 再负责摆到车上。带着车上的 Location 直接导出，RViz 中会出现“双重偏移”。
5. 导出后检查 Blender 的 Up Axis/Forward Axis 设置。RViz 中如果模型躺倒或转向，优先检查这里；必要时改用 STL 导出，STL 不带轴向元数据，坐标就是最终坐标。

#### 第 8 步：在 Blender 中复核

- 用 Measure 工具量轴距、前/后轮距、总长、总宽、总高。
- 检查每个车轮的 Location 与第 5 步的表一致。
- 检查四个车轮最低点都在 `z = 0`。
- 检查模型没有负缩放、没有未应用的旋转。

### 5.5 STEP 备选路线

需要保留装配结构或 CATIA 颜色时：

1. CATIA：`File > Save As > STEP`，选 AP242（或 AP214），保留装配结构。
2. 在 FreeCAD 或 Blender 的 STEP 导入插件中打开，确认装配树和单位。
3. 按第 5.4 节的第 2~7 步对齐、拆分、设原点、减面、赋材质、导出 DAE。
4. 如果 STEP 导入后材质丢失，直接在 Blender 里重新赋材质；不要为了保留材质而保留过大的原始网格。

### 5.6 转换检查表

- [ ] 导入 Blender 后整车长度是米级，不是毫米级。
- [ ] 车头 `+X`、左侧 `+Y`、上方 `+Z`。
- [ ] `base_link` 在原点，轮胎最低点 `z = 0`。
- [ ] 四个车轮已从车体分离，原点在轮心。
- [ ] 车轮 Location 与 `lf`、`lr`、轮距、轮径一致。
- [ ] 每个链接三角面数在 5 万~10 万以内。
- [ ] 导出的 DAE 在 RViz 中不躺倒、不翻转、不发黑。
- [ ] 四个车轮的 DAE 文件名和 URDF 引用一致。

## 6. URDF 结构设计

### 6.1 链接与关节树

```text
base_link
├─ front_left_steer_link   (revolute, axis +z)
│   └─ front_left_wheel_link  (continuous, axis +y)
├─ front_right_steer_link  (revolute, axis +z)
│   └─ front_right_wheel_link (continuous, axis +y)
├─ rear_left_wheel_link    (continuous, axis +y)
└─ rear_right_wheel_link   (continuous, axis +y)
```

说明：

- 前轮采用“转向节 + 车轮”两级关节，才能同时表达转向和滚动。
- 后轮没有转向，直接挂在 `base_link` 下。
- `base_link` 本身不作为 URDF 的子链接发布，它已有的 `odom -> base_link` TF 由 EKF 或真值桥接发布，不能再由 `robot_state_publisher` 发布，否则 TF 冲突。
- 不需要把 `lidar`、相机、`map`、`odom` 放进 URDF。

### 6.2 关节参数

设：

- `x_front = lf`
- `x_rear = -(wheel_base - lf)`
- `y_fl = +front_track / 2`，`y_fr = -front_track / 2`
- `y_rl = +rear_track / 2`，`y_rr = -rear_track / 2`
- `z_wheel = wheel_radius`

| 关节名 | 类型 | 父链接 | 子链接 | origin (xyz) | 轴 | 限位 |
| --- | --- | --- | --- | --- | --- | --- |
| `front_left_steer_joint` | revolute | `base_link` | `front_left_steer_link` | `(x_front, y_fl, z_wheel)` | `0 0 1` | ±`max_steer_angle` |
| `front_left_wheel_joint` | continuous | `front_left_steer_link` | `front_left_wheel_link` | `(0, 0, 0)` | `0 1 0` | 无 |
| `front_right_steer_joint` | revolute | `base_link` | `front_right_steer_link` | `(x_front, y_fr, z_wheel)` | `0 0 1` | ±`max_steer_angle` |
| `front_right_wheel_joint` | continuous | `front_right_steer_link` | `front_right_wheel_link` | `(0, 0, 0)` | `0 1 0` | 无 |
| `rear_left_wheel_joint` | continuous | `base_link` | `rear_left_wheel_link` | `(x_rear, y_rl, z_wheel)` | `0 1 0` | 无 |
| `rear_right_wheel_joint` | continuous | `base_link` | `rear_right_wheel_link` | `(x_rear, y_rr, z_wheel)` | `0 1 0` | 无 |

车轮滚动方向：绕 `+y` 正向旋转对应车辆前进。如果 RViz 中车轮反转，把 `joint_states` 里的车轮角度取负即可。

### 6.3 xacro 骨架

建议使用 `.urdf.xacro`，把尺寸集中为属性，避免散落在关节里：

```xml
<?xml version="1.0"?>
<robot name="wuta_fsae" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:property name="wheel_base"    value="1.614"/>
  <xacro:property name="lf"            value="0.77"/>
  <xacro:property name="lr"            value="${wheel_base - lf}"/>
  <xacro:property name="front_track"   value="0.000"/>  <!-- 待填 -->
  <xacro:property name="rear_track"    value="0.000"/>  <!-- 待填 -->
  <xacro:property name="wheel_radius"  value="0.000"/>  <!-- 待填 -->
  <xacro:property name="max_steer"     value="0.4887"/> <!-- 28 deg -->

  <link name="base_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="package://vehicle_model/meshes/body.dae"/>
      </geometry>
    </visual>
  </link>

  <xacro:macro name="steered_wheel" params="prefix x y">
    <link name="${prefix}_steer_link"/>
    <joint name="${prefix}_steer_joint" type="revolute">
      <parent link="base_link"/>
      <child link="${prefix}_steer_link"/>
      <origin xyz="${x} ${y} ${wheel_radius}" rpy="0 0 0"/>
      <axis xyz="0 0 1"/>
      <limit lower="${-max_steer}" upper="${max_steer}"
             effort="100" velocity="10"/>
    </joint>

    <link name="${prefix}_wheel_link">
      <visual>
        <geometry>
          <mesh filename="package://vehicle_model/meshes/wheel.dae"/>
        </geometry>
      </visual>
    </link>
    <joint name="${prefix}_wheel_joint" type="continuous">
      <parent link="${prefix}_steer_link"/>
      <child link="${prefix}_wheel_link"/>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <axis xyz="0 1 0"/>
    </joint>
  </xacro:macro>

  <xacro:steered_wheel prefix="front_left"  x="${lf}" y="${front_track / 2}"/>
  <xacro:steered_wheel prefix="front_right" x="${lf}" y="${-front_track / 2}"/>

  <xacro:macro name="rear_wheel" params="prefix x y">
    <link name="${prefix}_wheel_link">
      <visual>
        <geometry>
          <mesh filename="package://vehicle_model/meshes/wheel.dae"/>
        </geometry>
      </visual>
    </link>
    <joint name="${prefix}_wheel_joint" type="continuous">
      <parent link="base_link"/>
      <child link="${prefix}_wheel_link"/>
      <origin xyz="${x} ${y} ${wheel_radius}" rpy="0 0 0"/>
      <axis xyz="0 1 0"/>
    </joint>
  </xacro:macro>

  <xacro:rear_wheel prefix="rear_left"  x="${-lr}" y="${rear_track / 2}"/>
  <xacro:rear_wheel prefix="rear_right" x="${-lr}" y="${-rear_track / 2}"/>
</robot>
```

如果左右车轮网格本身带方向，可在对应的 `<visual>` 中加 `rpy="0 0 3.14159"` 做镜像；不要用负 `scale`，避免法线翻转导致 RViz 渲染发黑。

## 7. 代码改动清单

所有改动分为 `vehicle_model`（描述、网格、关节状态）和 `simulator_bringup`（RViz 显示）两部分。`vehicle_model` 是子模块，先在子模块内提交，再更新主仓库指针。

| # | 文件 | 改动 |
| --- | --- | --- |
| 1 | `WUTA-SIM/vehicle_model/src/vehicle_model/description/vehicle.urdf.xacro` | 新增 URDF/xacro，按第 6 节结构编写 |
| 2 | `WUTA-SIM/vehicle_model/src/vehicle_model/meshes/*.dae` | 新增车体和车轮网格 |
| 3 | `WUTA-SIM/vehicle_model/src/vehicle_model/launch/vehicle_model.launch.py` | 增加 `robot_state_publisher` 节点，加载 xacro 到 `robot_description` |
| 4 | `WUTA-SIM/vehicle_model/src/vehicle_model/vehicle_model/vehicle_model.py` | 增加 `wheel_radius` 参数、`/joint_states` 发布 |
| 5 | `WUTA-SIM/vehicle_model/src/vehicle_model/config/vehicle_model.yaml` | 增加 `wheel_radius`（以及可选的 `front_track`/`rear_track` 注释性参数） |
| 6 | `WUTA-SIM/vehicle_model/src/vehicle_model/setup.py` | 安装 `description/` 与 `meshes/` 到 share |
| 7 | `WUTA-SIM/vehicle_model/src/vehicle_model/package.xml` | 增加 `robot_state_publisher`、`xacro`、`sensor_msgs` 依赖 |
| 8 | `WUTA-SIM/simulator_bringup/rviz/wuta_simulator.rviz` | 增加 `RobotModel` display，订阅 `/robot_description` |
| 9 | `WUTA-SIM/simulator_bringup/package.xml` | 如果 `robot_state_publisher` 改在 simulator 侧启动，则增加依赖；本方案在 vehicle_model 侧启动，可不改 |
| 10 | `docs/explanation/ARCHITECTURE.md` | 按仓库规范补充 `/robot_description`、`/joint_states` 和新 TF 链 |

### 7.1 `vehicle_model.launch.py` 增加 robot_state_publisher

```python
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.parameter_descriptions import ParameterValue

description_file = PathJoinSubstitution(
    [FindPackageShare('vehicle_model'), 'description', 'vehicle.urdf.xacro']
)

robot_state_publisher = Node(
    package='robot_state_publisher',
    executable='robot_state_publisher',
    name='vehicle_robot_state_publisher',
    output='screen',
    parameters=[{
        'robot_description': ParameterValue(
            Command(['xacro ', description_file]), value_type=str),
    }],
)
```

说明：

- 根链接是 `base_link`，`robot_state_publisher` 不会发布 `base_link` 自身的 TF，只发布它到子链接的 TF，因此不会和 EKF/真值冲突。
- 不要启动 `joint_state_publisher` 或 `joint_state_publisher_gui`，否则会和 `vehicle_model` 争抢 `/joint_states`。
- 该节点可以放在 `vehicle_model.launch.py` 中，随现有 Stage 1 一起启动；`simulator.launch.py` 不需要额外改启动顺序。

### 7.2 `vehicle_model.py` 发布 `/joint_states`

需要新增：

```python
import math
from sensor_msgs.msg import JointState

# __init__ 中
self.declare_parameter('wheel_radius', 0.23)  # m，示例值，必须按实车填写
self.wheel_radius = self.get_parameter('wheel_radius').value
self.wheel_angle = 0.0
self.joint_pub = self.create_publisher(JointState, '/joint_states', 20)
```

在 `step()` 的速度积分完成后、发布 `Odometry` 之后：

```python
self.wheel_angle += self.v * dt / max(self.wheel_radius, 1e-3)

joint_state = JointState()
joint_state.header.stamp = now
joint_state.name = [
    'front_left_steer_joint',
    'front_right_steer_joint',
    'front_left_wheel_joint',
    'front_right_wheel_joint',
    'rear_left_wheel_joint',
    'rear_right_wheel_joint',
]
joint_state.position = [
    self.steer,
    self.steer,
    self.wheel_angle,
    self.wheel_angle,
    self.wheel_angle,
    self.wheel_angle,
]
self.joint_pub.publish(joint_state)
```

说明：

- 前轮左右使用相同转角即可满足可视化；若需要 Ackermann 效果，再引入 `front_track` 并按转弯半径分别计算左右角。
- `wheel_angle` 按 `v / R` 累积，四轮同速；没有差速建模，纯视觉可接受。
- `self.steer` 已经是弧度，可直接作为关节位置；如果 RViz 中转向方向相反，把这两项取负。
- 关节名必须与 URDF 完全一致，否则 `RobotModel` 会缺少对应链接或报错。

### 7.3 `setup.py` 安装描述与网格

在 `data_files` 中增加：

```python
(os.path.join('share', package_name, 'description'),
    glob(os.path.join('description', '*.urdf')) +
    glob(os.path.join('description', '*.xacro'))),
(os.path.join('share', package_name, 'meshes'),
    glob(os.path.join('meshes', '*.dae')) +
    glob(os.path.join('meshes', '*.stl'))),
```

注意：`--symlink-install` 下，`glob` 在构建时展开；如果构建后才新增网格文件，需要重新构建或手动确认 share 目录中可见。

### 7.4 `package.xml` 依赖

```xml
<exec_depend>robot_state_publisher</exec_depend>
<exec_depend>xacro</exec_depend>
<exec_depend>sensor_msgs</exec_depend>
```

### 7.5 RViz 增加 RobotModel display

在 `wuta_simulator.rviz` 的 `Simulation` 组内增加：

```yaml
- Alpha: 1
  Class: rviz_default_plugins/RobotModel
  Collision Enabled: false
  Description File: ""
  Description Source: Topic
  Description Topic:
    Depth: 5
    Durability Policy: Transient Local
    History Policy: Keep Last
    Reliability Policy: Reliable
    Value: /robot_description
  Enabled: true
  Links:
    All Links Enabled: true
    Expand Joint Details: false
    Expand Link Details: false
    Expand Tree: false
    Link Tree Style: Links in Alphabetic Order
  Name: Vehicle
  TF Prefix: ""
  Update Interval: 0
  Value: true
  Visual Enabled: true
```

`Fixed Frame` 保持 `map`。模型要等 `map -> odom -> base_link` 可用后才会出现；默认仿真中 EKF 启动后即可。

## 8. 构建与验证

### 8.1 构建

```bash
cd /home/ubuntu22/WUTA/WUTA-FSD/ros2_ws
colcon build --symlink-install
source install/setup.bash

cd /home/ubuntu22/WUTA/WUTA-SIM
colcon build --base-paths . --symlink-install \
  --packages-select vehicle_model simulator_bringup
source install/setup.bash
```

如果只改了网格或 URDF，重新构建 `vehicle_model` 和 `simulator_bringup` 即可。

### 8.2 启动

```bash
cd /home/ubuntu22/WUTA
./start_simulator.sh --rviz --skip-build
```

或直接启动仿真 launch：

```bash
ros2 launch simulator_bringup simulator.launch.py launch_rviz:=true
```

### 8.3 检查命令

```bash
# 1. URDF 语法与树结构
xacro /home/ubuntu22/WUTA/WUTA-SIM/vehicle_model/src/vehicle_model/description/vehicle.urdf.xacro \
  > /tmp/vehicle.urdf
check_urdf /tmp/vehicle.urdf

# 2. 描述是否发布（transient_local）
ros2 topic echo /robot_description --qos-durability transient_local --once

# 3. 关节状态是否发布
ros2 topic echo /joint_states --once

# 4. TF 链是否完整
ros2 run tf2_tools view_frames
```

### 8.4 RViz 中校验 1:1

1. `Fixed Frame` 设为 `map`，`Grid` 的 Cell Size 为 1 m。
2. 打开 `Vehicle`（RobotModel）显示，确认车体出现且不悬空、不陷地。
3. 用 `Measure` 工具量：
   - 前轴到后轴应为 `wheel_base = 1.614 m`；
   - 前轮距应为 `front_track`，后轮距应为 `rear_track`；
   - 车长、车宽应与 CAD 总尺寸一致。
4. 让车辆直行，确认四轮向前滚动；打方向，确认前轮绕 `+z` 偏转。
5. 对照赛道锥桶：赛道宽 3.5 m，车宽应明显小于赛道宽；锥桶间距 2.483 m，可作为第二把尺子。

## 9. 常见问题

| 现象 | 原因 | 处理 |
| --- | --- | --- |
| RobotModel 不显示 | `/robot_description` 未发布或 QoS 不是 transient_local | 检查 launch 中 `robot_state_publisher` 是否启动，按 8.3 的命令确认 |
| 模型显示但车轮缺失 | URDF 可动关节没有收到 `/joint_states` | 检查 `vehicle_model` 是否发布、关节名是否与 URDF 完全一致 |
| 模型悬空或陷地 | 网格原点不在 `base_link`，或 `base_link` 高度假设不一致 | 在 `<visual><origin>` 中补偿 z，或确认 `base_link` 仍在地面 |
| 轴距不是 1.614 m | 网格按毫米导出 | 重新按米导出，或在 URDF 中加 `scale="0.001 0.001 0.001"` |
| 车轮转向反向 | 关节轴符号或 `self.steer` 符号不一致 | 将 `joint_states` 中的转向角取负，或把关节轴改为 `0 0 -1` |
| 车轮滚动反向 | 车轮轴不是 `+y` 或角度符号不对 | 检查网格轴向，必要时把车轮角度取负 |
| mesh 找不到 | 文件未安装到 share，或 `package://` 包名写错 | 检查 `install/vehicle_model/share/vehicle_model/meshes/`，重新构建 |
| TF 冲突/跳变 | URDF 里重复定义了 `base_link`、`lidar`、相机或 `map/odom` | URDF 根只保留 `base_link`，不要放已有静态 TF |
| DAE 贴图丢失 | 纹理使用了绝对路径 | 纹理与 DAE 放同一目录并使用相对路径，或改用内嵌材质 |
| 模型发黑或部分面缺失 | 法线翻转，或使用了负缩放 | 在 Blender 编辑模式全选后 `Shift+N` 重算法线，确认 Scale 为正 |
| RViz 卡顿 | 网格面数过高 | 精简网格，必要时用 `.stl` 或降低纹理分辨率 |

## 10. 验收清单

- [ ] `check_urdf` 通过，`ros2 run tf2_tools view_frames` 能看到完整车辆关节链。
- [ ] RViz 中车体、四轮均可见，无悬空、无陷地、无翻转。
- [ ] 轴距、轮距、车长、车宽与 CAD 一致，1 m 网格下比例正确。
- [ ] 直行时四轮滚动方向正确，转向时前轮偏转方向与车辆实际转向一致。
- [ ] 不发布重复的 `base_link`、`lidar`、相机或 `map/odom` TF。
- [ ] 关闭 RViz 后其余仿真、感知、控制链路不受影响。
- [ ] `docs/explanation/ARCHITECTURE.md` 已补充 `/robot_description`、`/joint_states` 和新增 TF。
