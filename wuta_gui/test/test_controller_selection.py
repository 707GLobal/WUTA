"""Verify the GUI selection reaches the ROS controller parameter override."""
import importlib.util
import os
from pathlib import Path

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
os.environ.setdefault('ROS_LOG_DIR', '/tmp/wuta-gui-controller-test')

import pytest
from PyQt5.QtWidgets import QApplication
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, TimerAction
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters

from wuta_gui.core.launcher import Launcher
from wuta_gui.ui.pages.launch_page import LaunchPage

ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture(scope='module')
def app():
    return QApplication.instance() or QApplication([])


def simulator_launch():
    spec = importlib.util.spec_from_file_location(
        'simulator_launch', ROOT / 'WUTA-SIM/simulator_bringup/launch/simulator.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description()


@pytest.mark.parametrize('algorithm,expected', [('mpc', True), ('pure_pursuit', False)])
def test_selection_reaches_controller(app, monkeypatch, algorithm, expected):
    page = LaunchPage(str(ROOT))
    monkeypatch.setattr('wuta_gui.ui.pages.launch_page.workspace.is_built', lambda _: True)
    assert page.controller_combo.currentData() == 'mpc'
    page.controller_combo.setCurrentIndex(page.controller_combo.findData(algorithm))
    requests = []
    page.launch_requested.connect(requests.append)
    page._on_launch_clicked()
    params = requests.pop()
    assert params['controller_algorithm'] == algorithm
    command = Launcher(str(ROOT))._build_command(params)
    assert f'controller_algorithm:={algorithm}' in command
    context = LaunchContext()
    for argument in command[3:]:
        key, value = argument.split(':=', 1)
        context.launch_configurations[key] = value
    description = simulator_launch()
    declaration = next(a for a in description.entities if isinstance(a, DeclareLaunchArgument)
                       and a.name == 'controller_algorithm')
    declaration.execute(context)  # Includes launch choices validation.
    controller = next(a for timer in description.entities if isinstance(timer, TimerAction)
                      for a in timer.actions if isinstance(a, Node)
                      and a.node_executable == 'controller_node')
    override = evaluate_parameters(context, controller._Node__parameters[1:])
    assert override == ({'mpc.enabled': expected},)
    page.close()


def test_invalid_algorithm_is_rejected():
    with pytest.raises(ValueError):
        Launcher(str(ROOT))._build_command({'controller_algorithm': 'invalid'})


def test_default_algorithm():
    assert 'controller_algorithm:=mpc' in Launcher(str(ROOT))._build_command({})
