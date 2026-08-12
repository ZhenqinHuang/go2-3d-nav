"""Launch the production SCAN planner and its fail-closed velocity controller."""

import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _require_production_config(path):
    try:
        document = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        params = document["/**"]["ros__parameters"]
    except (OSError, TypeError, KeyError, yaml.YAMLError) as exc:
        raise RuntimeError(f"invalid SCAN production config: {exc}") from exc
    for name in ("production_mode", "start_frozen"):
        if params.get(name) is not True:
            raise RuntimeError(f"SCAN production config requires {name}: true")
    return params


def _setup(context):
    config = LaunchConfiguration("config").perform(context)
    _require_production_config(config)
    common = [
        ("body_pose", "/Odometry"),
    ]
    return [
        Node(
            package="scan_planner",
            executable="scan_planner_node",
            name="scan_planner",
            output="screen",
            parameters=[config],
            remappings=common
            + [
                ("sensor_pose", "/Odometry"),
                ("cloud", "/cloud_registered"),
                ("initial_path", "/go2_3d_nav/initial_path"),
                ("planning/bspline", "/go2_3d_nav/planning/bspline"),
                (
                    "planning/go2_execution_frozen",
                    "/go2_3d_nav/planning/controller_heading_frozen",
                ),
            ],
        ),
        Node(
            package="scan_planner",
            executable="closed_loop_controller",
            name="closed_loop_controller",
            output="screen",
            parameters=[config],
            remappings=common
            + [
                ("planning/bspline", "/go2_3d_nav/planning/bspline"),
                ("navigation_frozen", "/go2_3d_nav/execution_frozen"),
                (
                    "planning/go2_execution_frozen",
                    "/go2_3d_nav/planning/controller_heading_frozen",
                ),
                ("cmd_vel", "/cmd_vel"),
            ],
        ),
    ]


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory("go2_3d_nav_bringup"),
        "config",
        "scan_navigation.yaml",
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("config", default_value=default_config),
            OpaqueFunction(function=_setup),
        ]
    )
