# WUTA 部署与运行手册

当前赛道约定红左、蓝右；模型类别 0/1/2 直接对应 FSD 红/黄/蓝，另保留橙 3、未知 4。
本次修改改变 ROS 消息结构，旧 install、旧参数文件和旧数据升级要求见
[颜色接口升级](#锥桶颜色接口升级2026-10-02)及 [完整颜色说明](CONE_COLORS.md)。

## 1. 部署边界

当前仓库可直接部署包含 INS、KISS-ICP 与 EKF 的软件仿真闭环。真实车辆部署需要额外提供
与配置一致的 LiDAR、CG-410/INS、CAN/VCU 驱动；
这些驱动不在当前源码中。不要把 simulator 的 `/sim/ground_truth` 或
`simulation_bridge` 当作实车定位源。

工控机独立感知已接入外部 ZED 2i/M1 驱动与 TensorRT INT8 YOLOv8s，可运行真实点云、图像、
后融合和建图；这不包含车辆 CAN、INS 或规划控制部署验收。

最低运行环境：Ubuntu + ROS 2 Humble、PCL、tf2、RViz2、Python `numpy`/`yaml`，以及
package.xml 声明的依赖。NDT/KISS 路径还需要 PCD 地图、Eigen 与对应定位组件。

## 2. Build

```bash
source /opt/ros/humble/setup.bash
cd /path/to/WUTA
git submodule update --init --recursive
./start_simulator.sh --build-only
```

该脚本先调用 `WUTA-FSD/ros2_ws/build_ws.sh`，再使用
`colcon build --base-paths . --symlink-install --packages-up-to simulator_bringup` 构建
`WUTA-SIM`。手动构建时必须保持相同 source 顺序，详见 `DEVELOPMENT.md`。

## 3. Configuration

| 用途 | 实际文件 |
| --- | --- |
| 仿真 LiDAR | `WUTA-SIM/perception_simulation/config/lidar_simulator.yaml` |
| 仿真 INS（submodule） | `WUTA-SIM/wuta-ins-simulator/launch/ins_simulator.launch.py` |
| 赛道 | 全部位于 `WUTA-SIM/perception_simulation/tracks/` |
| 感知/地图/规划/控制 | 各 FSD package 的 `config/*.yaml` |
| KISS-ICP | `WUTA-FSD/ros2_ws/src/localization/kiss_icp_wrapper/config/kiss_icp_hesai128.yaml` |
| EKF | `WUTA-FSD/ros2_ws/src/localization/localization_manager/config/ekf.yaml` |
| NDT/保存地图 | `WUTA-FSD/ros2_ws/src/localization/ndt_localization/config/ndt_localization.yaml` |
| RViz | `WUTA-SIM/simulator_bringup/rviz/wuta_simulator.rviz` |
| 实机默认模型 | `WUTA-FSD/ros2_ws/src/perception/camera_detection/models/yolov8sp2-int8.engine`（本地文件） |
| 雷达相机外参 | `WUTA-FSD/ros2_ws/src/perception/calibration/camera_lidar.yaml`（本地文件） |
| 实机 RViz / 驱动配置 | `WUTA-FSD/ros2_ws/src/perception/detection_fusion/config/hardware.rviz`、`zed_hardware.yaml`、`rsm1_hardware.yaml` |
| 实地感知总参数与说明 | `WUTA-FSD/ros2_ws/src/perception/config/field_tuning.yaml`、`README.md` |

赛道名不是以仓库根目录优先解析：LiDAR 和真值地图/颜色节点统一先查已安装的
`lidar_sim/tracks/`（构建时由 `perception_simulation/tracks/` 复制），未安装时回退到
源码 `perception_simulation/tracks/`。因此新建赛道只需放入 `WUTA-SIM/perception_simulation/tracks/`
并重建；若需精确定位可传入绝对 YAML 路径，例如 `track_file:=/abs/path/to/track.yaml`。
标准 Trackdrive 仍可用 `track_file:=trackdrive` 覆盖。

部署前为真实硬件复核 frame、话题名、QoS、LiDAR 外参和 EKF 输入。NDT 默认地图路径为
`/tmp/wuta_lidar_map.pcd`；锥筒地图保存默认 `/tmp/wuta_cone_map.yaml`，应替换为有权限且
可追溯的持久化路径。

## 4. Launch

完整仿真并打开项目 RViz：

```bash
cd /path/to/WUTA
./start_simulator.sh --rviz
```

仅使用已有构建：

```bash
./start_simulator.sh --skip-build --rviz
```

常见 launch 覆盖：

```bash
ros2 launch simulator_bringup simulator.launch.py \
  track_file:=skidpad mission_mode:=skidpad launch_rviz:=true
ros2 launch simulator_bringup simulator.launch.py launch_fsd:=false
ros2 launch simulator_bringup simulator.launch.py use_ground_truth_localization:=true
```

第二条不启动 FSD 感知-控制链，但默认仍会运行定位链，因此 FSD Pipeline 可视化为空是预期行为。
第三条是显式真值回退：设置 `use_ground_truth_localization:=true`，启动脚本会自动关闭
INS/融合定位，并由 bridge 发布 `/localization/pose` 和 TF。

## 5. Runtime Check

```bash
ros2 node list
ros2 topic list -t
ros2 topic info -v /sim/lidar/track_cones
ros2 topic echo --once /sim/lidar/track_cones
ros2 topic echo --once /cg410/odometry
ros2 topic echo --once /kiss/odometry
ros2 topic echo --once /odometry/filtered
ros2 topic echo --once /localization/pose
ros2 run tf2_tools view_frames
```

最小闭环应具备 `vehicle_model`、`lidar_simulator`、`can_simulator`、
`ins_simulator`、`kiss_icp_node`、`ekf_node`、`localization_manager`、`simulation_bridge` 与
`map -> odom -> base_link -> lidar`。完整默认链再包含
`lidar_detection_node`、`cone_map_builder`、`boundary_detector_node`、
`path_generator_node`、`controller_node`。

RViz Fixed Frame 设为 `map`。若 `Visible Cones` 报 transform 错误，检查
`/odometry/filtered`、静态 `map -> odom`、EKF 的 `odom -> base_link` 和 static
`base_link -> lidar`；若 MarkerArray topic 显示为
`visualization_marker_array`，重新加载本仓库安装的 RViz 配置。

## 6. 真实硬件接入检查

1. 将 LiDAR 驱动输出与 `/hesai/pandar` 类型/时间戳/frame 对齐，或通过参数重映射；
2. 提供 `base_link -> lidar` 静态外参与完整定位 TF；
3. 将真实 INS 输出映射到 `/cg410/odometry`，并复核其 frame/covariance 后再启用当前 EKF；
4. 实车 VCU/CAN 接入应实现 `WUTA-FSD/ros2_ws/src/system/can_interface/` 的接口约定，并替换
   仿真中由 `simulation_bridge` 周期发布的模式、GO、急停和车检输入。该目录当前不编译、不启动。

## 7. Skidpad 实车控制标定

当前 `controller` 可以作为实车 Pure Pursuit 的软件起点，但不能将仿真参数直接视为可上车标定：
`vehicle_model` 是无执行器延迟、无轮胎侧偏、速度瞬时跟随的运动学自行车模型。实车接入前至少应：

1. 实测并填写有效轴距、最大前轮转角、转向零位/正负方向和转向角—方向盘/CAN 指令映射；确认 `/control/command.angle` 的单位为度。
2. 以低速闭环测量转向执行延迟、转向速率限制、制动减速度和纵向速度跟踪误差；将速度命令替换或接入 VCU 的闭环速度/制动控制，而非假设瞬时跟随。
3. 标定 `base_link -> lidar` 外参、定位延迟与时间戳，并验证定位输出在控制周期内连续；横向控制对时延和航向误差非常敏感。
4. 从低速逐级提高 Skidpad 速度，同时记录横向误差、转角饱和率和轮胎工况；`skidpad_lookahead` 的 3.0 m 只是当前仿真的初值，应按实车响应调节。
5. 增加独立安全链：急停、制动/转角限幅、通信超时停车、人工接管和赛道边界保护。完成封闭场地验证前不得用于无人实车运行。
4. 审核 `map_saver` 的 TODO：其源码暂假定点云已在 map frame，不能未经修复直接用于
   多 frame 实车建图；
5. 验证紧急制动与 VCU/CAN：`mission_manager` 的 CAN 车检发送当前未实现，不能作为安全
   功能部署依据。

## 后融合部署入口

仿真：`./start_fusion_simulator.sh --rviz`。
ZED 2i/M1 实机：`./start_simulator.sh --hardware --skip-build --rviz`；首次构建使用
`./start_hardware_fusion.sh --build-only --lightweight`。默认驱动 overlay 位于
`/home/wuta/WUTA/zed/install/setup.bash` 和 `/home/wuta/WUTA/rslidar_sdk/install/setup.bash`，
可用 `ZED_SETUP`、`RSLIDAR_SETUP` 覆盖。默认使用 `yolov8sp2-int8.engine`，需兼容
ROS Python 的 TensorRT/CUDA 运行环境。显式选择 PT 权重或重新导出 engine 时需
PyTorch CUDA 和 ultralytics；PT 后端支持用 `YOLO_PYTHON_PACKAGES` 指定依赖目录。
缺少 engine 时会报错，不会自动切换 PT。
RViz 显示真实 `/rslidar_points` 和地图，独立终端显示 YOLO 图像。
三个脚本在实际启动前清理旧 WUTA launch；仅构建、查看参数或 `--view-only` 不清理。
直接执行 `ros2 launch` 不包含脚本的启动前清理。

实地参数由根目录启动脚本默认读取
[总 YAML](../WUTA-FSD/ros2_ws/src/perception/config/field_tuning.yaml)；
调试当前红锥位置时使用 `./start_hardware_fusion.sh --debug-red --rviz`；
`--debug-orange` 仅用于真实橙色输入。两个模式互斥、要求 C++ 融合，均不启动累积地图，
RViz 只绘制当前锥桶并在下一帧清除旧位置。恢复建图时将两个调试开关设回 false。
完整用法与 2026-09-25 时延实测见
[配置说明](../WUTA-FSD/ros2_ws/src/perception/config/README.md)。

通用外部输入适配入口仍为 `ros2 launch detection_fusion fusion_mapping.launch.py`。
实机位置融合保持关闭，完成位置参考/外参/误差模型验收后再开启。
2026-10-02 颜色传递、地图确认和红左/蓝右规划的自动回归已通过；新版本现场复测仍需完成。
9 月历史现场记录曾出现地图 UNKNOWN 与相机超时，参见 [实机记录](HARDWARE_FUSION.md)
及 [后融合部署契约](LATE_FUSION.md)。

## 锥桶颜色接口升级（2026-10-02）

1. 删除自定义参数中的 `red_color`；相机输出采用五项概率
   `[RED, YELLOW, BLUE, ORANGE, UNKNOWN]`，编号为 0/1/2/3/4。
2. 将任务管理旧左边界阈值改为 `min_red_cones`，旧右边界阈值改为 `min_blue_cones`；
   不再使用 `min_yellow_cones`。仓库默认值均为 12，自定义值按左右需求迁移。
3. 重建 FSD 消息及全部相关节点，再重建模拟 overlay。实机最小构建可执行
   `./start_hardware_fusion.sh --build-only --lightweight`；两层构建和回归命令见
   [开发指南](DEVELOPMENT.md#锥桶颜色回归验证)。首次升级不能直接使用 `--skip-build`。
4. 结束旧运行实例，使用新 install 环境重新启动。实机根目录启动脚本会清理旧 WUTA
   launch；单独执行 `ros2 launch` 时需自行保证没有旧节点混跑。
5. 先用 `--debug-red --rviz` 检查红类和 XYZ，再关闭调试运行正常建图。检查融合红锥
   `color: 0`、蓝锥 `color: 2`，多次确认后分别进入 `red_cones` / `blue_cones`。
   同时核验左红右蓝的实际摆放和中心线方向；实机感知入口本身不启动规划控制。

旧整数颜色地图及旧 rosbag 需要重录/重建或显式迁移，不能直接混用新消息结构。
旧 ORANGE=3 可能是真橙锥，也可能来自旧 red 映射，不能无条件改成 RED。
仿真验收必须提供实际红左/蓝右 YAML，且用绝对 `track_file:=/path/to/track.yaml`
保证各模拟节点读同一文件；本次接口更新未自动改写旧蓝左/黄右赛道。
编号迁移表及局部 YAML 示例见 [锥桶颜色](CONE_COLORS.md#4-旧配置与数据迁移)。
