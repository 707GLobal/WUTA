"""Inspect launch actions in memory; never execute nodes or open CAN."""

from pathlib import Path
import runpy
from unittest.mock import patch

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
import pytest


PACKAGE = Path(__file__).resolve().parents[1]
LAUNCH = PACKAGE / 'launch' / 'simulator.launch.py'


def inspect_graph(**overrides):
    context = LaunchContext()
    context.launch_configurations.update({
        'track_file': str(PACKAGE.parent / 'perception_simulation/tracks/trackdrive.yaml'),
        'mission_mode': 'skidpad', 'can_device': 'vcan7',
        'vehicle_config': 'vehicle.yaml', 'ins_config': 'ins.yaml',
        'lidar_config': 'lidar.yaml', 'bringup_config': 'nodes.yaml',
        'can_config': 'can.yaml', 'rviz_config': 'sim.rviz', **overrides,
    })
    with patch('launch_ros.actions.Node', wraps=Node) as node:
        description = runpy.run_path(str(LAUNCH))['generate_launch_description']()
        for action in description.entities:
            if isinstance(action, (DeclareLaunchArgument, OpaqueFunction)):
                action.execute(context)
    return context, [call.kwargs for call in node.call_args_list]


@pytest.mark.parametrize('key', [
    'launch_ins', 'launch_localization', 'use_ground_truth_localization',
    'use_simulated_cone_colors', 'use_detection_fusion', 'manual_ready',
    'map_save_path', 'use_track_truth_map',
])
def test_removed_or_disabled_mode_rejected(key):
    with pytest.raises(RuntimeError, match=key):
        inspect_graph(**{key: 'false'})


@pytest.mark.parametrize('full', [True, False])
def test_graph_and_can_parameters(full):
    context, nodes = inspect_graph(**({} if full else {'launch_fsd': 'false', 'auto_start': 'false'}))
    assert context.launch_configurations['use_track_truth_map'] == 'true'
    by_executable = {item['executable']: item for item in nodes}
    expected = {'can_simulator', 'can_interface_node', 'lidar_simulator_node',
                'simulation_bridge', 'static_transform_publisher', 'rviz2'}
    if full:
        expected.update({'mission_manager_node', 'track_truth_map_publisher',
                         'boundary_detector_node', 'path_generator_node',
                         'controller_node', 'wuta_logger_node'})
        mission = by_executable['mission_manager_node']
        assert 'name' not in mission
        assert mission['parameters'][-1] == {'check_camera': False, 'lidar_topic': '/hesai/pandar'}
    assert by_executable.keys() == expected
    assert len(nodes) == len(expected) + 1  # two static transforms
    can = by_executable['can_simulator']['parameters']
    assert can[0].perform(context) == 'can.yaml'
    if full:
        assert 'auto_start' not in can[1]
    else:
        assert can[1]['auto_start'] is False
    assert can[1]['mission_mode'].perform(context) == 'skidpad'
    assert can[1]['channel'].evaluate(context) == 'vcan7'
    assert by_executable['can_interface_node']['parameters'][-1]['can.device'].evaluate(context) == 'vcan7'
    assert not by_executable['lidar_simulator_node']['parameters'][-1]['use_start_pose_until_odom']
