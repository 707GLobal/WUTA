"""Compose the simulator, estimated localization and optional FSD truth-map loop."""

import math
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _share(package, *parts):
    return PathJoinSubstitution([FindPackageShare(package), *parts])


def _include(package, filename, **arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(_share(package, "launch", filename)),
        launch_arguments=arguments.items(),
    )


def _setup(context):
    removed = {
        "launch_ins", "launch_localization", "use_ground_truth_localization",
        "use_simulated_cone_colors", "use_detection_fusion", "manual_ready",
        "map_save_path",
    }
    unsupported = removed.intersection(context.launch_configurations)
    if unsupported:
        raise RuntimeError(f"Removed simulator launch arguments: {sorted(unsupported)}")

    delay = float(LaunchConfiguration("startup_delay").perform(context))
    if not math.isfinite(delay) or delay < 0:
        raise RuntimeError("startup_delay must be finite and non-negative")
    bringup_config = LaunchConfiguration("bringup_config")
    track_path = Path(LaunchConfiguration("track_file").perform(context) or "trackdrive")
    if not track_path.is_absolute():
        name = track_path.name
        if not name.endswith((".yaml", ".yml")):
            name += ".yaml"
        track_path = Path(get_package_share_directory("lidar_sim")) / "tracks" / name
    with track_path.open("r", encoding="utf-8") as stream:
        track_data = yaml.safe_load(stream) or {}
    start_pose = (track_data.get("track") or {}).get("start_pose")
    if start_pose is None:
        raise RuntimeError(f"track YAML {track_path} is missing track.start_pose")

    vehicle = _include(
        "vehicle_model", "vehicle_model.launch.py",
        config_file=LaunchConfiguration("vehicle_config"),
        start_x=f"{float(start_pose.get('x', 0.0)):.6f}",
        start_y=f"{float(start_pose.get('y', 0.0)):.6f}",
        start_yaw=f"{float(start_pose.get('yaw', 0.0)):.6f}",
    )
    channel = ParameterValue(LaunchConfiguration("can_device"), value_type=str)
    can_parameters = {"channel": channel, "mission_mode": LaunchConfiguration("mission_mode")}
    auto_start = LaunchConfiguration("auto_start").perform(context)
    if auto_start:
        can_parameters["auto_start"] = auto_start == "true"
    can = Node(
        package="can_simulator", executable="can_simulator", name="can_simulator",
        parameters=[LaunchConfiguration("can_config"), can_parameters],
        output="screen",
    )
    can_interface = Node(
        package="can_interface", executable="can_interface_node", name="can_interface",
        parameters=[
            _share("can_interface", "config", "can_interface.yaml"),
            {"can.device": channel, "mode_cache.enabled": False, "go_gate.enabled": False},
        ],
        output="screen",
    )
    lidar = Node(
        package="lidar_sim", executable="lidar_simulator_node", name="lidar_simulator",
        parameters=[
            LaunchConfiguration("lidar_config"),
            {"track_file": str(track_path), "use_start_pose_until_odom": False},
        ],
        output="screen",
    )
    ins = _include(
        "ins_simulator", "ins_simulator.launch.py",
        config_file=LaunchConfiguration("ins_config"),
    )
    bridge = Node(
        package="simulator_bringup", executable="simulation_bridge", name="simulation_bridge",
        parameters=[bringup_config], output="screen",
    )
    localization = _include(
        "localization_manager", "localization.launch.py",
        pointcloud_topic="/hesai/pandar",
        fuse_kiss_odometry=LaunchConfiguration("fuse_kiss_odometry"),
    )
    base_to_lidar = Node(
        package="tf2_ros", executable="static_transform_publisher", name="base_to_lidar_tf",
        arguments=[
            "--x", "0.0", "--y", "0.0", "--z", "1.0",
            "--roll", "0.0", "--pitch", "0.0", "--yaw", "0.0",
            "--frame-id", "base_link", "--child-frame-id", "lidar",
        ],
        output="screen",
    )
    map_to_odom = Node(
        package="tf2_ros", executable="static_transform_publisher", name="map_to_odom_tf",
        arguments=[
            "--x", "0.0", "--y", "0.0", "--z", "0.0",
            "--roll", "0.0", "--pitch", "0.0", "--yaw", "0.0",
            "--frame-id", "map", "--child-frame-id", "odom",
        ],
        output="screen",
    )
    rviz = Node(
        package="rviz2", executable="rviz2", name="rviz2",
        arguments=["-d", LaunchConfiguration("rviz_config")],
        output="screen", condition=IfCondition(LaunchConfiguration("launch_rviz")),
    )
    inputs = [bridge, can, can_interface, ins, lidar, map_to_odom, base_to_lidar]
    estimation = [localization, rviz]
    actions = [vehicle, TimerAction(period=delay, actions=inputs)]
    if LaunchConfiguration("launch_fsd").perform(context) == "false":
        return actions + [TimerAction(period=2 * delay, actions=estimation)]

    # Keep the executable's native name (mission_manager) for YAML matching.
    mission_manager = Node(
        package="mission_manager", executable="mission_manager_node",
        parameters=[
            _share("mission_manager", "config", "mission_manager.yaml"),
            {"lidar_topic": "/hesai/pandar", "check_camera": False},
        ],
        output="screen",
    )
    track_truth_map = Node(
        package="simulator_bringup", executable="track_truth_map_publisher",
        name="track_truth_map_publisher",
        parameters=[bringup_config, {"track_file": str(track_path)}], output="screen",
    )
    boundary_detector = Node(
        package="boundary_detector", executable="boundary_detector_node",
        name="boundary_detector_node",
        parameters=[_share("boundary_detector", "config", "boundary_detector.yaml")],
        output="screen",
    )
    path_generator = Node(
        package="path_generator", executable="path_generator_node", name="path_generator_node",
        parameters=[_share("path_generator", "config", "path_generator.yaml")], output="screen",
    )
    wuta_logger = Node(
        package="wuta_logger", executable="wuta_logger_node", name="wuta_logger",
        parameters=[
            _share("wuta_logger", "config", "wuta_logger.yaml"),
            {"record.run_dir": ParameterValue(LaunchConfiguration("record_run_dir"), value_type=str)},
        ],
        output="screen",
    )
    controller = Node(
        package="controller", executable="controller_node", name="controller_node",
        parameters=[_share("controller", "controller.yaml")], output="screen",
    )
    return actions + [
        TimerAction(period=2 * delay, actions=estimation + [mission_manager]),
        TimerAction(period=3 * delay, actions=[track_truth_map]),
        TimerAction(period=4 * delay, actions=[boundary_detector]),
        TimerAction(period=5 * delay, actions=[path_generator, wuta_logger]),
        TimerAction(period=6 * delay, actions=[controller]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("can_device", default_value="vcan0"),
        DeclareLaunchArgument(
            "auto_start", default_value="", choices=["", "true", "false"],
            description="Override automatic RES GO; empty keeps the CAN simulator configuration.",
        ),
        DeclareLaunchArgument("record_run_dir", default_value=""),
        DeclareLaunchArgument(
            "track_file", default_value=_share("lidar_sim", "tracks", "trackdrive.yaml"),
            description="Track YAML path or installed track name.",
        ),
        DeclareLaunchArgument(
            "vehicle_config", default_value=_share("vehicle_model", "config", "vehicle_model.yaml"),
        ),
        DeclareLaunchArgument(
            "can_config", default_value=_share("can_simulator", "config", "can_simulator.yaml"),
        ),
        DeclareLaunchArgument(
            "ins_config", default_value=_share("ins_simulator", "config", "ins_simulator.yaml"),
        ),
        DeclareLaunchArgument(
            "lidar_config", default_value=_share("lidar_sim", "config", "lidar_simulator.yaml"),
        ),
        DeclareLaunchArgument(
            "bringup_config", default_value=_share("simulator_bringup", "config", "simulator_nodes.yaml"),
        ),
        DeclareLaunchArgument(
            "mission_mode", default_value="trackdrive", choices=["trackdrive", "skidpad", "acceleration"],
        ),
        DeclareLaunchArgument(
            "launch_fsd", default_value="true", choices=["true", "false"],
            description="Launch mission management, truth map, planning, control and recording.",
        ),
        DeclareLaunchArgument(
            "use_track_truth_map", default_value="true", choices=["true"],
            description="Only the track YAML truth map is supported.",
        ),
        DeclareLaunchArgument("startup_delay", default_value="0.5"),
        DeclareLaunchArgument(
            "fuse_kiss_odometry", default_value="false", choices=["true", "false"],
            description="Fuse sanitized KISS-ICP velocity into the localization EKF.",
        ),
        DeclareLaunchArgument("launch_rviz", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument(
            "rviz_config", default_value=_share("simulator_bringup", "rviz", "wuta_simulator.rviz"),
        ),
        OpaqueFunction(function=_setup),
    ])
