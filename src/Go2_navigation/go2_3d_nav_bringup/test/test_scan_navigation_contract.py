import importlib.util
from pathlib import Path
import sys
from types import ModuleType

import pytest
import yaml


PACKAGE = Path(__file__).resolve().parents[1]
ROOT = Path(__file__).resolve().parents[4]
LAUNCH = PACKAGE / "launch" / "scan_navigation.launch.py"
CONFIG = PACKAGE / "config" / "scan_navigation.yaml"
PATCH = ROOT / "compat" / "foxy" / "scan_planner" / "0004-production-freeze-gate.patch"


def load_launch(monkeypatch):
    modules = {
        "ament_index_python": ModuleType("ament_index_python"),
        "ament_index_python.packages": ModuleType("ament_index_python.packages"),
        "launch": ModuleType("launch"),
        "launch.actions": ModuleType("launch.actions"),
        "launch.substitutions": ModuleType("launch.substitutions"),
        "launch_ros": ModuleType("launch_ros"),
        "launch_ros.actions": ModuleType("launch_ros.actions"),
    }
    modules["ament_index_python.packages"].get_package_share_directory = lambda _name: str(PACKAGE)
    modules["launch"].LaunchDescription = object
    modules["launch.actions"].DeclareLaunchArgument = object
    modules["launch.actions"].OpaqueFunction = object
    modules["launch.substitutions"].LaunchConfiguration = object
    modules["launch_ros.actions"].Node = object
    for name, module in modules.items():
        monkeypatch.setitem(sys.modules, name, module)
    spec = importlib.util.spec_from_file_location("scan_navigation_launch", LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_production_launch_starts_only_scan_planner_and_controller():
    text = LAUNCH.read_text(encoding="utf-8")
    compile(text, str(LAUNCH), "exec")

    assert text.count("Node(") == 2
    assert text.count('executable="scan_planner_node"') == 1
    assert text.count('executable="closed_loop_controller"') == 1
    for forbidden in (
        "nav2_",
        "go2_kinematic_sim",
        "open_loop_controller",
        "IncludeLaunchDescription",
        "SportClient",
        "udp_sender",
        "unitree",
    ):
        assert forbidden not in text


def test_production_topics_have_one_navigation_velocity_owner_and_bspline_telemetry():
    text = LAUNCH.read_text(encoding="utf-8")
    assert '("initial_path", "/go2_3d_nav/initial_path")' in text
    assert text.count('("planning/bspline", "/go2_3d_nav/planning/bspline")') == 2
    assert text.count('("cmd_vel", "/cmd_vel")') == 1
    assert "/go2_3d_nav/execution_frozen" in text
    assert "/go2_3d_nav/planning/controller_heading_frozen" in text


def test_production_config_is_mode3_low_speed_and_starts_frozen():
    params = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))["/**"]["ros__parameters"]
    assert params["production_mode"] is True
    assert params["start_frozen"] is True
    assert params["freeze_timeout_sec"] <= 0.5
    assert params["fsm.navi_mode"] == 3
    assert params["manager.max_vel"] <= 0.4
    assert params["max_vx"] <= 0.4
    assert params["max_vy"] <= 0.3
    assert params["max_vyaw"] <= 0.8


@pytest.mark.parametrize("missing", ("production_mode", "start_frozen"))
def test_launch_rejects_missing_or_false_safety_flags(tmp_path, monkeypatch, missing):
    module = load_launch(monkeypatch)
    document = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))
    params = document["/**"]["ros__parameters"]
    params.pop(missing)
    missing_path = tmp_path / "missing.yaml"
    missing_path.write_text(yaml.safe_dump(document), encoding="utf-8")
    with pytest.raises(RuntimeError, match=missing):
        module._require_production_config(missing_path)

    params[missing] = False
    false_path = tmp_path / "false.yaml"
    false_path.write_text(yaml.safe_dump(document), encoding="utf-8")
    with pytest.raises(RuntimeError, match=missing):
        module._require_production_config(false_path)


def test_scan_patch_defaults_frozen_and_requires_fresh_transient_local_heartbeat():
    text = PATCH.read_text(encoding="utf-8")
    assert "go2_execution_frozen_ = true" in text
    assert 'declare_parameter<bool>("production_mode", false)' in text
    assert 'declare_parameter<bool>("start_frozen", true)' in text
    assert 'declare_parameter<double>("freeze_timeout_sec", 0.25)' in text
    assert "rclcpp::QoS(1).reliable().transient_local()" in text
    assert "navigation_frozen" in text
    assert "freeze_age > freeze_timeout_sec_" in text
    assert "publishStop();" in text
