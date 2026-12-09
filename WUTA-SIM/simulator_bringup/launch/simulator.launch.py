"""Bring up the WUTA simulators in dependency order.

The individual simulators remain independent ROS 2 packages.  This file only
composes their launch files and starts the optional WUTA-FSD Level A pipeline
after its simulated inputs are available.
"""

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
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _delayed(period, *actions):
    return TimerAction(period=period, actions=list(actions))


def generate_launch_description():
    delay = LaunchConfiguration("startup_delay")
    bringup_config = LaunchConfiguration("bringup_config")
    launch_fsd = IfCondition(LaunchConfiguration("launch_fsd"))
    fsd_with_perception = IfCondition(
        PythonExpression([
            "'", LaunchConfiguration("launch_fsd"), "' == 'true' and '",
            LaunchConfiguration("use_track_truth_map"), "' == 'false'",
        ])
    )
    fsd_with_truth_map = IfCondition(
        PythonExpression([
            "'", LaunchConfiguration("launch_fsd"), "' == 'true' and '",
            LaunchConfiguration("use_track_truth_map"), "' == 'true'",
        ])
    )
    fsd_with_simulated_colors = IfCondition(
        PythonExpression([
            "'", LaunchConfiguration("launch_fsd"), "' == 'true' and '",
            LaunchConfiguration("use_track_truth_map"), "' == 'false' and '",
            LaunchConfiguration("use_simulated_cone_colors"), "' == 'true'",
            " and '", LaunchConfiguration("use_detection_fusion"), "' == 'false'",
        ])
    )
    perception_output_topic = PythonExpression([
        "'/perception/lidar/cones_raw' if '",
        LaunchConfiguration("use_simulated_cone_colors"),
        "' == 'true' or '", LaunchConfiguration("use_detection_fusion"),
        "' == 'true' else '/perception/lidar/cones'",
    ])

    fsd_with_fusion = IfCondition(PythonExpression([
        "'", LaunchConfiguration("launch_fsd"), "' == 'true' and '",
        LaunchConfiguration("use_track_truth_map"), "' == 'false' and '",
        LaunchConfiguration("use_detection_fusion"), "' == 'true'",
    ]))
    fusion = Node(
        package="detection_fusion", executable="detection_fusion_node_cpp",
        parameters=[
            PathJoinSubstitution([
                FindPackageShare("detection_fusion"), "config", "fusion.yaml"]),
            {
                "pointcloud_topic": "/hesai/pandar",
                "fixed_frame": "odom",
                "guided_clustering": False,
                "fuse_positions": False,
                "publish_unmatched_lidar": False,
                "min_color_probability": 0.6,
            },
        ],
        output="screen", condition=fsd_with_fusion)

    simulated_camera = Node(
        package="simulator_bringup",
        executable="simulated_stereo_detections",
        name="simulated_stereo_detections",
        parameters=[
            bringup_config,
            {"track_file": LaunchConfiguration("track_file")},
        ],
        output="screen",
        condition=fsd_with_fusion,
    )
    sim_camera_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="sim_camera_extrinsics",
        arguments=[
            "--x", "0", "--y", "0", "--z", "0.5",
            "--qx", "-0.5", "--qy", "0.5", "--qz", "-0.5", "--qw", "0.5",
            "--frame-id", "base_link",
            "--child-frame-id", "sim_camera_left_optical_frame",
        ],
        output="screen",
        condition=fsd_with_fusion,
    )

    vehicle_share = FindPackageShare("vehicle_model")
    can_share = FindPackageShare("can_simulator")
    ins_share = FindPackageShare("ins_simulator")
    lidar_share = FindPackageShare("lidar_sim")
    localization_share = FindPackageShare("localization_manager")
    default_track = PathJoinSubstitution(
        [lidar_share, "tracks", "trackdrive.yaml"]
    )
    # Stage 1: the source of truth.  vehicle_model depends at build/runtime on
    # autoware_msgs from WUTA-FSD and publishes /sim/ground_truth.  Its spawn
    # pose comes from the selected track YAML so every mission stays aligned
    # with the track coordinate frame.
    def _vehicle_include(context):
        raw_track = LaunchConfiguration("track_file").perform(context).strip()
        if not raw_track:
            raw_track = "trackdrive"
        track_path = Path(raw_track)
        if not track_path.is_absolute():
            track_name = track_path.name
            if not track_name.endswith((".yaml", ".yml")):
                track_name += ".yaml"
            track_path = (
                Path(get_package_share_directory("lidar_sim"))
                / "tracks"
                / track_name
            )
        with track_path.open("r", encoding="utf-8") as stream:
            track_data = yaml.safe_load(stream) or {}
        start_pose = (track_data.get("track") or {}).get("start_pose")
        if start_pose is None:
            raise RuntimeError(
                f"track YAML {track_path} is missing track.start_pose"
            )
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution(
                    [vehicle_share, "launch", "vehicle_model.launch.py"]
                )
            ),
            launch_arguments={
                "config_file": LaunchConfiguration("vehicle_config"),
                "start_x": f"{float(start_pose.get('x', 0.0)):.6f}",
                "start_y": f"{float(start_pose.get('y', 0.0)):.6f}",
                "start_yaw": f"{float(start_pose.get('yaw', 0.0)):.6f}",
            }.items(),
        )]

    vehicle = OpaqueFunction(function=_vehicle_include)

    # Stage 2: all currently implemented sensors/feedback depend on ground
    # truth, so they are started only after the vehicle process has had time to
    # initialize.  Keep these as includes so each simulator stays standalone.
    can = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [can_share, "launch", "can_simulator.launch.py"]
            )
        ),
        launch_arguments={
            "config_file": LaunchConfiguration("can_config"),
        }.items(),
    )
    can_interface = Node(
        package="can_interface",
        executable="can_interface_node",
        name="can_interface",
        parameters=[
            PathJoinSubstitution(
                [
                    FindPackageShare("can_interface"),
                    "config",
                    "can_interface.yaml",
                ]
            ),
            {
                "can.device": LaunchConfiguration("can_device"),
                "mode_cache.enabled": False,
                "go_gate.enabled": False,
            },
        ],
        output="screen",
    )
    lidar = Node(
        package="lidar_sim",
        executable="lidar_simulator_node",
        name="lidar_simulator",
        output="screen",
        parameters=[
            LaunchConfiguration("lidar_config"),
            {"track_file": LaunchConfiguration("track_file")},
        ],
    )

    # INS feeds the default KISS-ICP + EKF localization chain.  It remains
    # switchable for hardware-in-the-loop or truth-localization debugging.
    ins = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [ins_share, "launch", "ins_simulator.launch.py"]
            )
        ),
        launch_arguments={
            "config_file": LaunchConfiguration("ins_config"),
        }.items(),
        # Truth localization and estimated localization must never publish
        # competing map->base_link transforms. Selecting truth mode therefore
        # disables the INS branch automatically.
        condition=IfCondition(
            PythonExpression([
                "'", LaunchConfiguration("launch_ins"), "' == 'true' and '",
                LaunchConfiguration("use_ground_truth_localization"),
                "' == 'false'",
            ])
        ),
    )

    # The bridge supplies simulator readiness, start input and (optionally)
    # truth pose/TF. MissionManager is the sole MissionState publisher.
    bridge = Node(
        package="simulator_bringup",
        executable="simulation_bridge",
        name="simulation_bridge",
        output="screen",
        parameters=[
            bringup_config,
            {
                "publish_truth_localization": ParameterValue(
                    LaunchConfiguration("use_ground_truth_localization"),
                    value_type=bool,
                ),
                "mission_mode_cmd": LaunchConfiguration("mission_mode"),
                "map_frame": PythonExpression([
                    "'odom' if '",
                    LaunchConfiguration("use_ground_truth_localization"),
                    "' == 'true' else 'map'",
                ]),
            }
        ],
    )
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [localization_share, "launch", "localization.launch.py"]
            )
        ),
        launch_arguments={
            "pointcloud_topic": "/hesai/pandar",
            "fuse_kiss_odometry": LaunchConfiguration("fuse_kiss_odometry"),
        }.items(),
        condition=IfCondition(
            PythonExpression([
                "'", LaunchConfiguration("launch_localization"), "' == 'true' and '",
                LaunchConfiguration("use_ground_truth_localization"),
                "' == 'false'",
            ])
        ),
    )
    base_to_lidar = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_to_lidar_tf",
        arguments=[
            "--x", "0.0", "--y", "0.0", "--z", "1.0",
            "--roll", "0.0", "--pitch", "0.0", "--yaw", "0.0",
            "--frame-id", "base_link", "--child-frame-id", "lidar",
        ],
        output="screen",
    )
    map_to_odom = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="map_to_odom_tf",
        arguments=[
            "--x", "0.0", "--y", "0.0", "--z", "0.0",
            "--roll", "0.0", "--pitch", "0.0", "--yaw", "0.0",
            "--frame-id", "map", "--child-frame-id", "odom",
        ],
        output="screen",
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", LaunchConfiguration("rviz_config")],
        output="screen",
        condition=IfCondition(LaunchConfiguration("launch_rviz")),
    )

    # Stage 3: WUTA-FSD consumers, ordered by their topic data flow. Truth-map
    # mode replaces detection + map building, leaving one ConeMap publisher.
    track_truth_map = Node(
        package="simulator_bringup",
        executable="track_truth_map_publisher",
        name="track_truth_map_publisher",
        parameters=[
            bringup_config,
            {"track_file": LaunchConfiguration("track_file")},
        ],
        output="screen",
        condition=fsd_with_truth_map,
    )
    lidar_detection = Node(
        package="lidar_detection",
        executable="lidar_detection_node",
        name="lidar_detection_node",
        parameters=[
            PathJoinSubstitution(
                [
                    FindPackageShare("lidar_detection"),
                    "config",
                    "lidar_detection.yaml",
                ]
            ),
            {
                "input_topic": "/hesai/pandar",
                "use_ransac": False,
                "ground_z_threshold": -0.95,
                "voxel_leaf_size": 0.1,
                "voxel_before_ground": False,
                "output_topic": ParameterValue(
                    perception_output_topic, value_type=str
                ),
            },
        ],
        output="screen",
        condition=fsd_with_perception,
    )
    simulated_cone_colorizer = Node(
        package="simulator_bringup",
        executable="simulated_cone_colorizer",
        name="simulated_cone_colorizer",
        parameters=[
            bringup_config,
            {"track_file": LaunchConfiguration("track_file")},
        ],
        output="screen",
        condition=fsd_with_simulated_colors,
    )
    cone_map_builder = Node(
        package="cone_map_builder",
        executable="cone_map_builder_node",
        name="cone_map_builder",
        parameters=[
            PathJoinSubstitution(
                [
                    FindPackageShare("cone_map_builder"),
                    "config",
                    "cone_map_builder.yaml",
                ]
            ),
            {
                "assign_colors": ParameterValue(
                    PythonExpression([
                        "'",
                        LaunchConfiguration("use_simulated_cone_colors"),
                        "' == 'false' and '", LaunchConfiguration("use_detection_fusion"),
                        "' == 'false'",
                    ]),
                    value_type=bool,
                ),
                "semantic_color_confirmation_hits": ParameterValue(
                    PythonExpression(["3 if '", LaunchConfiguration("use_detection_fusion"),
                                      "' == 'true' else 1"]), value_type=int),
                "allow_semantic_color_correction": ParameterValue(
                    LaunchConfiguration("use_detection_fusion"), value_type=bool),
                "map_save_path": ParameterValue(PythonExpression([
                    "'", LaunchConfiguration("map_save_path"),
                    "' or '/tmp/wuta_cone_map.yaml'",
                ]), value_type=str),
            },
        ],
        remappings=[("/perception/lidar/cones", PythonExpression([
            "'/perception/fused/cones' if '", LaunchConfiguration("use_detection_fusion"),
            "' == 'true' else '/perception/lidar/cones'",
        ]))],
        output="screen",
        condition=fsd_with_perception,
    )
    boundary_detector = Node(
        package="boundary_detector",
        executable="boundary_detector_node",
        name="boundary_detector_node",
        parameters=[
            PathJoinSubstitution(
                [
                    FindPackageShare("boundary_detector"),
                    "config",
                    "boundary_detector.yaml",
                ]
            )
        ],
        output="screen",
        condition=launch_fsd,
    )
    path_generator = Node(
        package="path_generator",
        executable="path_generator_node",
        name="path_generator_node",
        parameters=[
            PathJoinSubstitution(
                [
                    FindPackageShare("path_generator"),
                    "config",
                    "path_generator.yaml",
                ]
            ),
            {
                "record.run_dir": ParameterValue(
                    LaunchConfiguration("record_run_dir"), value_type=str
                ),
            },
        ],
        output="screen",
        condition=launch_fsd,
    )
    controller = Node(
        package="controller",
        executable="controller_node",
        name="controller_node",
        parameters=[
            PathJoinSubstitution(
                [FindPackageShare("controller"), "controller.yaml"]
            ),
            {
                "mpc.enabled": ParameterValue(
                    PythonExpression([
                        "'", LaunchConfiguration("controller_algorithm"), "' == 'mpc'"
                    ]),
                    value_type=bool,
                ),
            }
        ],
        output="screen",
        condition=launch_fsd,
    )
    mission_manager = Node(
        package="mission_manager",
        executable="mission_manager_node",
        name="mission_manager_node",
        parameters=[
            PathJoinSubstitution(
                [
                    FindPackageShare("mission_manager"),
                    "config",
                    "mission_manager.yaml",
                ]
            ),
            {
                "mission_mode": LaunchConfiguration("mission_mode"),
                "lidar_topic": "/hesai/pandar",
                "check_camera": False,
            },
        ],
        output="screen",
        condition=launch_fsd,
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_detection_fusion", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument(
                "controller_algorithm", default_value="mpc",
                choices=["mpc", "pure_pursuit"],
                description="Driving controller: MPC or Pure Pursuit with speed PID.",
            ),
            DeclareLaunchArgument("can_device", default_value="vcan0"),
            DeclareLaunchArgument("record_run_dir", default_value=""),
            DeclareLaunchArgument("map_save_path", default_value=""),
            DeclareLaunchArgument(
                "track_file",
                default_value=default_track,
                description="Track YAML path or installed track name.",
            ),
            DeclareLaunchArgument(
                "vehicle_config",
                default_value=PathJoinSubstitution(
                    [vehicle_share, "config", "vehicle_model.yaml"]),
                description="Vehicle model parameter YAML.",
            ),
            DeclareLaunchArgument(
                "can_config",
                default_value=PathJoinSubstitution(
                    [can_share, "config", "can_simulator.yaml"]),
                description="CAN simulator parameter YAML.",
            ),
            DeclareLaunchArgument(
                "ins_config",
                default_value=PathJoinSubstitution(
                    [ins_share, "config", "ins_simulator.yaml"]),
                description="INS simulator parameter YAML.",
            ),
            DeclareLaunchArgument(
                "lidar_config",
                default_value=PathJoinSubstitution(
                    [lidar_share, "config", "lidar_simulator.yaml"]),
                description="LiDAR simulator parameter YAML.",
            ),
            DeclareLaunchArgument(
                "bringup_config",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("simulator_bringup"), "config",
                     "simulator_nodes.yaml"]),
                description="Auxiliary simulator node parameter YAML.",
            ),
            DeclareLaunchArgument(
                "mission_mode",
                default_value="trackdrive",
                choices=["trackdrive", "skidpad", "acceleration"],
            ),
            DeclareLaunchArgument(
                "launch_fsd",
                default_value="true",
                choices=["true", "false"],
                description="Launch the WUTA-FSD perception-to-control chain.",
            ),
            DeclareLaunchArgument(
                "use_track_truth_map",
                default_value="false",
                choices=["true", "false"],
                description=(
                    "Bypass lidar_detection and cone_map_builder; publish the "
                    "Loaded Track Cones YAML truth directly as /mapping/cone_map "
                    "for planning/control validation."
                ),
            ),
            DeclareLaunchArgument(
                "use_simulated_cone_colors",
                default_value="false",
                choices=["true", "false"],
                description=(
                    "Keep lidar_detection and cone_map_builder active, but "
                    "match each detection to the loaded simulator track only "
                    "to supply its camera-equivalent cone color."
                ),
            ),
            DeclareLaunchArgument(
                "startup_delay",
                default_value="0.5",
                description="Seconds between dependency stages.",
            ),
            DeclareLaunchArgument(
                "launch_ins",
                default_value="true",
                choices=["true", "false"],
                description=(
                    "Launch ins_simulator to publish /chcnav/odometry (default)."
                ),
            ),
            DeclareLaunchArgument(
                "launch_localization",
                default_value="true",
                choices=["true", "false"],
                description=(
                    "Launch KISS-ICP, EKF and localization_manager (default)."
                ),
            ),
            DeclareLaunchArgument(
                "fuse_kiss_odometry",
                default_value="false",
                choices=["true", "false"],
                description=(
                    "Fuse sanitized KISS-ICP velocity into localization EKF. Disabled "
                    "by default because cone-only ICP can match the wrong "
                    "Trackdrive segment; simulated CG-410 remains the absolute "
                    "sensor input."
                ),
            ),
            DeclareLaunchArgument(
                "use_ground_truth_localization",
                default_value="false",
                choices=["true", "false"],
                description=(
                    "Publish ground-truth /localization/pose and odom->base_link "
                    "from simulation_bridge instead of the EKF output; this "
                    "automatically disables INS and localization."
                ),
            ),
            DeclareLaunchArgument(
                "launch_rviz",
                default_value="false",
                choices=["true", "false"],
                description="Start RViz2 with the simulator visualization config.",
            ),
            DeclareLaunchArgument(
                "rviz_config",
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare("simulator_bringup"),
                        "rviz",
                        "wuta_simulator.rviz",
                    ]
                ),
                description="RViz2 config file.",
            ),
            vehicle,
            _delayed(
                delay,
                bridge,
                can,
                can_interface,
                ins,
                lidar,
                map_to_odom,
                base_to_lidar,
            ),
            _delayed(PythonExpression([delay, " * 2"]), localization, rviz, mission_manager),
            _delayed(
                PythonExpression([delay, " * 3"]),
                track_truth_map,
                simulated_cone_colorizer,
                lidar_detection,
                fusion,
                simulated_camera,
                sim_camera_tf,
            ),
            _delayed(PythonExpression([delay, " * 4"]), cone_map_builder),
            _delayed(PythonExpression([delay, " * 5"]), boundary_detector),
            _delayed(PythonExpression([delay, " * 6"]), path_generator),
            _delayed(PythonExpression([delay, " * 7"]), controller),
        ]
    )
