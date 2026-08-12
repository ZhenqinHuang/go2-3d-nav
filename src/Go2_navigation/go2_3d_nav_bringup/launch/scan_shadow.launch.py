"""Launch only the SCAN planner in an isolated, non-executing namespace."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _require_shadow(value):
    if value.strip().lower() not in ("1", "true", "yes", "on"):
        raise RuntimeError("go2_3d_nav_bringup only supports shadow_mode=true")


def _setup(context):
    _require_shadow(LaunchConfiguration("shadow_mode").perform(context))
    config = os.path.join(
        get_package_share_directory("go2_3d_nav_bringup"),
        "config",
        "scan_shadow.yaml",
    )
    return [
        Node(
            package="scan_planner",
            executable="scan_planner_node",
            name="scan_planner",
            namespace="go2_3d_shadow",
            output="screen",
            parameters=[config, {"use_sim_time": LaunchConfiguration("use_sim_time")}],
            remappings=[
                ("body_pose", "/Odometry"),
                ("sensor_pose", "/Odometry"),
                ("cloud", "/cloud_registered"),
                ("initial_path", "/go2_3d_shadow/initial_path"),
                ("planning/go2_execution_frozen", "/go2_3d_shadow/execution_frozen"),
                ("cmd_vel", "/go2_3d_shadow/cmd_vel"),
            ],
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("shadow_mode", default_value="true"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            OpaqueFunction(function=_setup),
        ]
    )
