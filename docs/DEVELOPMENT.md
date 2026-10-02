# WUTA 开发指南

当前颜色接口为 RED=0、YELLOW=1、BLUE=2、ORANGE=3、UNKNOWN=4，赛道红左、蓝右。
颜色语义与迁移要求见 [锥桶颜色](CONE_COLORS.md)；修改颜色接口后必须重新构建消息消费者。

## 1. 环境与工作区

当前环境和脚本面向 Ubuntu 上的 ROS 2 Humble；Python 节点运行于 Python 3，C++ 节点由
ament/CMake 编译。仓库有两个 overlay：

```text
WUTA/
├── WUTA-FSD/ros2_ws/       # C++ FSD、消息包、KISS-ICP/robot_localization 定位链
├── WUTA-SIM/               # Python 仿真包、bringup、赛道、RViz
├── start_simulator.sh      # 推荐入口
└── docs/
```

每个 colcon 工作区的标准目录为 `src/`、`build/`、`install/`、`log/`；本仓库的
`WUTA-SIM` 使用 `--base-paths .`，所以 Python 包目录直接在该工作区中。

主要依赖由 package.xml 指定：ROS 消息包、PCL/PCL conversions、Eigen、yaml-cpp、tf2、
`numpy`、`PyYAML`。安装前先在目标系统执行 rosdep（如团队环境允许）：

```bash
source /opt/ros/humble/setup.bash
cd /path/to/WUTA
rosdep install --from-paths WUTA-FSD/ros2_ws/src WUTA-SIM --ignore-src -r -y
```

## 2. 构建与启动

必须先构建并 source FSD overlay，后构建 simulator overlay：

```bash
source /opt/ros/humble/setup.bash
cd /path/to/WUTA/WUTA-FSD/ros2_ws
./build_ws.sh
source install/setup.bash

cd ../../WUTA-SIM
colcon build --base-paths . --symlink-install --packages-up-to simulator_bringup
source install/setup.bash
```

根目录脚本封装了此顺序：

```bash
cd /path/to/WUTA
./start_simulator.sh --rviz
```

`--skip-build` 只读取既有 install；修改 Python、launch、YAML 或 RViz 文件后先重建，
再使用 `--skip-build --rviz`。首次排障可使用 `--clean --rviz`。RViz 仅在传入 `--rviz`
时启动。

启动脚本的构建和 launch 默认值集中在 `config/simulator_defaults.yaml`。`build` 段覆盖
`clean`、`skip_build`、`build_only`，`launch_arguments` 段覆盖当前启动文件的全部声明参数。
可复制该 YAML 形成不同任务配置，并用 `./start_simulator.sh --config /path/to/config.yaml`
加载；命令行标志与 `name:=value` 优先于 YAML。

仓库使用 Git submodule 管理仿真组件。首次获取或切换到包含 INS 的主仓库提交后，先初始化：

```bash
cd /path/to/WUTA
git submodule update --init --recursive
```

INS 包位于 `WUTA-SIM/wuta-ins-simulator`，并已是 `simulator_bringup` 的运行依赖；因此
`--packages-up-to simulator_bringup` 会一并构建它。

## 3. 开发工作流

1. 在所属 package 修改源码、launch 或 config；接口变更同时修改 `msg` 定义、调用方和
   `docs/ROS_INTERFACE.md`。
2. 按最小范围构建，例如：

   ```bash
   cd WUTA-SIM
   colcon build --packages-select lidar_sim simulator_bringup --symlink-install
   ```

3. source 两层 install 后运行对应 launch；不要让旧 ROS/RViz 进程混入测试。
4. 检查接口：`ros2 node list`、`ros2 topic list -t`、
   `ros2 topic info -v /sim/lidar/track_cones`。
5. 检查 TF：`ros2 run tf2_tools view_frames`，默认仿真必须有
   `map -> odom -> base_link -> lidar`。
6. 运行已有 LiDAR 核心测试：

   ```bash
   cd WUTA-SIM/perception_simulation
   python3 -m pytest tests/test_lidar_core.py -q
   ```

## 4. 配置与调试规则

- 配置文件位于各包 `config/`；标准赛道 YAML 全部位于
  `WUTA-SIM/perception_simulation/tracks/`。
  当前标准文件为 `trackdrive.yaml`、`skidpad.yaml` 与 `acceleration.yaml`；
  `trackdrive1.yaml` 已删除，新的默认/测试配置不得再引用它。不要把生成的
  `/tmp/wuta_*.yaml`/PCD 当作源码。同名赛道会优先命中已安装的 `lidar_sim/tracks/`；调试源码
  或新版本 YAML 时请传绝对 `track_file:=...`，以确保 LiDAR、真值地图和颜色节点加载同一文件。
- 默认模式下，`/sim/lidar/track_cones` 是 YAML 真值，`/mapping/cone_map_viz` 是 FSD 估计地图。
  `use_track_truth_map:=true` 时后者改由同一 YAML 转换的真值 `ConeMap` 渲染；调试记录必须标明当前模式，
  不能将该快捷模式的结果当作感知或建图结果。
- 仅验证 Trackdrive 的规划/控制时，可使用
  `./start_simulator.sh use_track_truth_map:=true --rviz`。它从相同赛道 YAML 发布
  `/mapping/cone_map`，并自动停用 LiDAR 检测与 cone_map_builder。该模式只把锥桶坐标和正确颜色
  作为模拟相机结果，首个正式圈后才闭环；规划仍必须从 ConeMap 生成中心线，不得读取 YAML
  reference centerline，也不得用该模式评价感知、定位或建图。
- 需要保留 LiDAR 检测和在线建图、只模拟相机颜色时，使用
  `./start_simulator.sh use_track_truth_map:=false use_simulated_cone_colors:=true --rviz`。
  检测器改发 `/perception/lidar/cones_raw`，颜色节点按采样时刻真值位姿匹配 YAML 后改发
  `/perception/lidar/cones`。它只修改 `color`；坐标、去重、命中次数、闭环和 ConeMap
  均来自在线链路。未匹配锥桶保持未知色，builder 的位置颜色启发式在此模式下关闭。
- Hesai 128 仿真默认请求 `lidar_fov_deg:=360.0`，但外部 `track_loader` 子模块当前仍有
  独立车前方过滤，所以有效覆盖是最大前向窗口而非完整环视。`120°` 只用于显式退化测试。
- 整车闭环保留 `lidar_enable_occlusion:=true`，同时使用 `lidar_max_range:=20.0` 与下游
  检测距离一致。仿真器批量变换静态锥桶并使用向量化 AABB 遮挡测试，避免逐候选、逐赛道锥桶
  的 Python 对象循环拖旧点云时间戳。
- `lidar_show_track_labels:=false` 默认关闭完整赛道 531 个锥桶的 ID/type 文字，仅保留锥桶
  marker；需要静态赛道标注时可显式开启。
- `use_simulated_cone_colors` 仅用于仿真建图验收，真实系统应由 camera/fusion 链路替代。
- 当前实机 RViz、颜色融合与地图验收结果见
  [HARDWARE_FUSION.md](HARDWARE_FUSION.md)。
- RViz 默认关闭 `/hesai/pandar` 原始点云和 `/perception/lidar/cones_viz`
  未知色检测层。二者是白色调试层；检查颜色时优先看
  `/sim/lidar/track_cones` 与 `/mapping/cone_map_viz`。
- INS 是 `WUTA-SIM/wuta-ins-simulator` submodule，默认与 KISS-ICP + EKF 一起启动；
  默认由 `/sim/ground_truth -> /cg410/odometry -> ekf_node -> /localization/pose` 约束定位。
  KISS 的 `/kiss/odometry` 保留用于诊断和 map_saver，但不直接把全局 pose 送进 EKF；仅当
  `fuse_kiss_odometry:=true` 时，sanitizer 才把通过检查的增量速度/yaw rate 送入 EKF。需要真值回退时使用
  `use_ground_truth_localization:=true`；启动文件会自动关闭 INS、KISS-ICP、EKF 和
  localization_manager，不要与默认 EKF TF 同时开启。
- RViz 的 `MarkerArray` 使用真实 `Topic` 字段；看到
  `visualization_marker_array` 表示 RViz 回退到默认占位而非系统发布者。
- 点云、ConeArray 必须保留采样时间；`cones_viz` 必须在采样时刻精确转换到 `map` 后发布，禁止用零时间戳将历史检测套用到当前 TF。
  ConeMapBuilder 只使用检测采样时刻 TF；暂时不可用时在 `pending_detection_timeout_sec`
  时间内排队重试，默认不使用 latest TF，避免运动造成地图偏移。
  闭环冻结前会以现有 `merge_distance` 合并已收敛的同色/未知色兼容重复轨迹；不要为了
  消除重复堆叠而扩大在线半径，以免紧邻赛段的真实锥桶被合并。
- 路径调试同时观察 `/planning/final_waypoints_viz` 与 `/planning/driven_trajectory_viz`。前者是规划目标；后者来自定位估计且只做显示平滑。判断仿真车辆真实轨迹应对照 `/sim/ground_truth`，不要把二者混为一谈。
- 默认 bringup 中 `mission_manager` 是 `/system/mission_state` 的唯一发布者。手动状态机调试使用：

  ```bash
  ./start_simulator.sh manual_ready:=true auto_start:=false --rviz
  ```

  在 RViz 选择 **Publish Point** 并点击地图后，bridge 才发布 ready，状态机进入 `READY`；随后可发布 `/system/start_command=true` 进入 `EXPLORE`。不要另启一个 MissionState 发布者。
- Acceleration 的规则源为 `docs/accelerationrules.txt` 与
  `WUTA-SIM/perception_simulation/tracks/acceleration.yaml`：起步 `x=-0.30 m`，计时
  `x=0..75 m`，停止区到 `x=175 m`。修改路径速度剖面时必须保持终点线前不制动、停止区内停车。
  Skidpad/Acceleration 的零速终点不得在进入 `finish_position_tolerance` 前推进为当前进度点。

## 5. 代码与 Git 规范

- C++：遵循现有 rclcpp 风格，类放 `include/<package>/`，实现放 `src/`；使用
  `ament_target_dependencies` 声明依赖；提交前执行 `colcon build`。
- Python：4 空格、类型标注与现有 `rclpy` 生命周期结构；通过 `setup.py` 的
  `console_scripts` 暴露节点。
- ROS 命名：全局接口使用当前绝对名约定（如 `/planning/...`）；frame 名使用
  `map`、`base_link`、`lidar`，新增 frame 必须同时记录发布者。
- Git：一个提交只处理一个可审查目的；提交信息使用动词开头，例如
  `fix(rviz): restore marker topics`。不提交 `build/`、`install/`、`log/` 或临时地图。

## 6. 新 package 清单

新增 ROS package 前，至少提供 `package.xml`、CMakeLists/setup.py、可执行入口、launch 或
明确运行说明、config（若有参数）、测试和文档。若新增 topic/service/action，必须在合并前
更新架构图、接口表及部署检查命令。

## 后融合开发

独立入口：`./start_fusion_simulator.sh --rviz`，可用 `--skip-build`、`--lightweight`。
普通仿真、后融合仿真和实机融合在实际启动前共用进程清理逻辑；仅查看、仅构建和查看
launch 参数时不会终止已有系统。
新消息需先构建 wuta_msgs，再构建相机、雷达检测、融合、建图、boundary_detector 和
mission_manager，最后构建 simulator_bringup overlay；本次颜色接口的具体命令见下文。
算法测试分别在 camera_detection 和 detection_fusion 包内运行 `PYTHONPATH=. python3 -m pytest test -q`。
实机已提供 ZED 2i、M1、外参与 TensorRT engine，当前默认使用 YOLOv8s INT8；真实设备入口为
`./start_simulator.sh --hardware --skip-build --rviz`。默认权重为
`WUTA-FSD/ros2_ws/src/perception/camera_detection/models/yolov8sp2-int8.engine`，外参放在
`WUTA-FSD/ros2_ws/src/perception/calibration/camera_lidar.yaml`，均不提交。
实机新增框引导原始点云聚类，并默认过滤未匹配雷达目标。模拟检测仍不能用于评价模型
性能。接口见 [LATE_FUSION.md](LATE_FUSION.md)，版本验证、历史现场复测和待验收项见
[HARDWARE_FUSION.md](HARDWARE_FUSION.md)。

当前实机默认使用 `yolov8sp2-int8.engine`；2026-09-25 的现场参数集中在
[perception/config/field_tuning.yaml](../WUTA-FSD/ros2_ws/src/perception/config/field_tuning.yaml)。
用 `./start_hardware_fusion.sh --field-config PATH` 选择配置，命令行 `name:=value`
优先。红锥只看当前帧时运行 `./start_hardware_fusion.sh --debug-red --rviz`；
`--debug-orange` 仅检查真实橙色，两种模式不能同时启用且均停用累积建图。
详细门限、话题与时延口径见 [配置说明](../WUTA-FSD/ros2_ws/src/perception/config/README.md)。

## 锥桶颜色回归验证

本次修改的最小 FSD 包集构建如下。从仓库根目录执行，显式使用 ROS 兼容的系统 Python：

```bash
export PATH=/usr/bin:$PATH
source /opt/ros/humble/setup.bash
cd WUTA-FSD/ros2_ws
colcon build --symlink-install --parallel-workers 1 \
  --packages-up-to camera_detection detection_fusion lidar_detection \
    cone_map_builder boundary_detector mission_manager \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
    -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3
source install/setup.bash
cd ../../WUTA-SIM
colcon build --base-paths . --symlink-install --parallel-workers 1 \
  --packages-up-to simulator_bringup
```

在新终端从仓库根目录运行解码、融合核心和仿真颜色测试。下列命令使用当前工控机的
`.hardware_deps` 与 NumPy 环境；其他机器须先提供兼容的 NumPy/SciPy/OpenCV 依赖。

```bash
source /opt/ros/humble/setup.bash
source WUTA-FSD/ros2_ws/install/setup.bash
PYTHONPATH=.hardware_deps:WUTA-FSD/ros2_ws/src/perception/camera_detection:WUTA-FSD/ros2_ws/src/perception/detection_fusion:WUTA-SIM/simulator_bringup:$PYTHONPATH \
  /usr/bin/python3 -m pytest \
    WUTA-FSD/ros2_ws/src/perception/camera_detection/test \
    WUTA-FSD/ros2_ws/src/perception/detection_fusion/test \
    WUTA-SIM/simulator_bringup/test/test_simulated_cone_colorizer.py -q
```

实际 ROS 接口回归在另一新终端运行，使用隔离 domain；该测试启动本地节点、发布模拟
消息和静态 TF，不连接实机驱动。若环境已有 `PYTHONPATH`，确保没有混入不兼容的
`.hardware_deps` SciPy 或旧 install 空间。

```bash
source /opt/ros/humble/setup.bash
cd WUTA-FSD/ros2_ws
source install/setup.bash
ROS_DOMAIN_ID=91 ROS_LOCALHOST_ONLY=1 PYTHONNOUSERSITE=1 \
  ROS_LOG_DIR=/tmp/wuta_cone_color_ros \
  /usr/bin/python3 -m pytest test/test_cone_colors_ros.py -q
```

2026-10-02 验证结果：FSD 8 个相关包、模拟 overlay 5 个包编译通过；
34 项解码/融合核心/仿真颜色测试通过，12 项 ROS 接口测试通过。覆盖模型编号与缺省未知色、
红色 0 在 C++/Python 融合中传递、红/蓝/黄/橙独立建图及颜色确认、未知色位置兜底、
局部和闭环中心线方向、任务准入、独立红/橙调试。
这组回归验证接口与算法语义，不代替新版本实机检测精度、外参、时基和多锥场景验收。

### 模拟器颜色补全验证

LiDAR 模拟器子模块使用 `GaoMingHa0/perception_simulation` 的 `main`，地址由主仓库
`.gitmodules` 记录。现已补全只给颜色时的锥型/尺寸/编号选择、UNKNOWN=4 的 YAML 加载，
以及不一致颜色元数据的拒绝。核心测试无需启动 ROS 或实机，从仓库根目录执行：

```bash
cd WUTA-SIM/perception_simulation
PYTHONNOUSERSITE=1 /usr/bin/python3 -m pytest tests/test_lidar_core.py -q
```

2026-10-02 补全验证：17 项核心测试通过，`lidar_sim` 单包构建通过。
测试包括 YAML 经真实扫描处理后仍保留红 0、黄 1、蓝 2、橙 3、未知 4，
且保留原有遮挡、坐标变换与实时性回归。此补全不自动重写旧赛道布局。
