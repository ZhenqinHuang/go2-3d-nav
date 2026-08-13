from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
FORBIDDEN_2D_RUNTIME = (
    "go2_nav2",
    "nav2_bringup",
    "MID360_map.yaml",
    "go2_pc2scan",
    "pointcloud_to_laserscan",
    "/navigate_to_pose",
)


def read(relative: str) -> str:
    return (ROOT / relative).read_text(encoding="utf-8")


def test_root_entry_scripts_are_thin_stable_wrappers():
    for name in (
        "start_mapping.sh",
        "start_navigation.sh",
        "check_system.sh",
        "stop_all.sh",
    ):
        text = read(f"scripts/{name}")
        assert text.startswith("#!/usr/bin/env bash")
        assert "Go2_bringup" in text or name == "check_system.sh"
        assert "unitree" not in text
        assert "192.168.123.99" not in text
        assert not any(value in text for value in FORBIDDEN_2D_RUNTIME)


def test_navigation_bringup_starts_frozen_pct_scan_stack_in_canonical_order():
    script = read("src/Go2_bringup/start_navigation.sh")
    expected = (
        "livox_ros_driver2",
        "fast_lio",
        "odom_tf_bridge",
        "fast_lio_localization_ros2",
        "go2_3d_nav_bringup",
    )
    positions = [script.index(value) for value in expected]
    assert positions == sorted(positions)
    assert "go2-motion-sender.service" in script
    assert "validate-active-3d" in script
    assert "active.json" in script
    assert "scan_navigation.launch.py" in script
    assert "start_frozen:=true" in script
    assert "wait_tf map base_link" in script
    assert "--check-runtime" in script
    assert 'pct_plan_route.py" --help' not in script
    assert not any(value in script for value in FORBIDDEN_2D_RUNTIME)


def test_mapping_bringup_refuses_split_process_ownership():
    script = read("src/Go2_bringup/start_mapping.sh")
    assert "Web console" in script
    assert "exit 2" in script
    assert "SESSION_PCD" not in script
    assert "ros2 launch" not in script
    assert not any(value in script for value in FORBIDDEN_2D_RUNTIME)


def test_web_mapping_owner_has_no_installable_systemd_competitor():
    assert not (ROOT / "src/Go2_bringup/systemd/go2-mapping.service").exists()
    assert "go2-mapping.service" not in read("scripts/install.sh")


def test_system_check_has_actionable_readiness_stages():
    script = read("src/Go2_bringup/check_system.sh")
    for evidence in (
        "NTPSynchronized",
        "192.168.0.101",
        "192.168.123.5",
        "192.168.1.5",
        "192.168.123.18",
        "192.168.123.161",
        "192.168.1.158",
        "map_bundle.py",
        "validate-active-3d",
        "bundle_manifest.json",
        "pct_native_manifest.json",
        "pct_plan_route.py",
        "/Odometry",
        "/cloud_registered",
        "/odom",
        "/map_to_odom",
        "tf2_echo map base_link",
        "/scan_planner",
        "/closed_loop_controller",
        "/go2_3d_nav/execution_frozen",
        "ros2 topic info /cmd_vel",
        "go2-motion-sender.service",
        "/go2_cmd_vel_gateway/status",
        "gateway_link",
        "estop_latched",
        "navigation_authorized",
    ):
        assert evidence in script
    for code in (
        "EXIT_BASE=10",
        "EXIT_CONTROL=20",
        "EXIT_PERCEPTION=30",
        "EXIT_LOCALIZATION=40",
        "EXIT_SCAN=50",
    ):
        assert code in script
    assert "--check-runtime" in script
    assert 'pct_plan_route.py" --help' not in script
    assert "--qos-reliability reliable" in script
    assert "--qos-durability transient_local" in script
    assert not any(value in script for value in FORBIDDEN_2D_RUNTIME)


def test_formal_services_replace_vite_and_wait_for_time_validity():
    bringup = "\n".join(
        path.read_text(encoding="utf-8")
        for path in (ROOT / "src/Go2_bringup").glob("*.sh")
    )
    assert "vite" not in bringup.lower()
    assert "5173" not in bringup

    web = read("src/Go2_web_console/systemd/go2-console.service")
    sender = read("src/Go2_control_gateway/systemd/go2-motion-sender.service")
    ptp = read("src/Go2_time_sync/config/ptp_sync.service")
    for service in (web, sender, ptp):
        assert "time-sync.target" in service
        assert "/home/unitree" not in service
    assert "ExecStartPre=/bin/sleep" not in ptp


def test_installers_never_enable_start_or_restart_services():
    installers = list((ROOT / "scripts").glob("install*.sh")) + list(
        (ROOT / "src").glob("**/scripts/install*.sh")
    )
    assert installers
    for path in installers:
        text = path.read_text(encoding="utf-8")
        assert "systemctl enable" not in text
        assert "systemctl start" not in text
        assert "systemctl restart" not in text
        assert "--now" not in text


def test_obsolete_direct_dds_and_cloud_navigation_scripts_are_not_installed():
    cmake = read("src/Go2_bringup/CMakeLists.txt")
    assert "run_keyboard_teleop.sh" not in cmake
    assert "run_web_bridge.sh" not in cmake


def test_stop_freezes_scan_and_revokes_navigation_before_process_shutdown():
    script = read("src/Go2_bringup/stop_all.sh")
    freeze = script.index("/go2_3d_nav/execution_frozen")
    revoke = script.index("/go2_3d_nav/navigation_authorization")
    shutdown = script.index("systemctl stop")
    assert freeze < shutdown
    assert revoke < shutdown
    assert script.count("timeout --kill-after=1s 2s ros2 topic pub --once") == 3
    freeze_command = script[script.rfind("timeout --kill-after=1s", 0, freeze) : revoke]
    assert "--qos-reliability reliable" in freeze_command
    assert "--qos-durability transient_local" in freeze_command
    assert "timeout --kill-after=1s 2s ros2 topic info /cmd_vel" in script
    assert "sudo -n systemctl stop go2-navigation.service" in script
    assert "--service-stop" in script
    assert not any(value in script for value in FORBIDDEN_2D_RUNTIME)


def test_navigation_service_execstop_cannot_recursively_stop_itself():
    service = read("src/Go2_bringup/systemd/go2-navigation.service")
    stop = read("src/Go2_bringup/stop_all.sh")
    assert (
        "ExecStop=/home/nvidia/Go2_Nav_ws/scripts/stop_all.sh --service-stop" in service
    )
    assert 'if [[ "${SERVICE_STOP}" == false ]]' in stop
    assert "timeout --kill-after=2s 15s" in stop


def test_optional_cloud_bridge_cannot_write_navigation_or_initial_pose():
    bridge = read("src/Go2_web_bridge/Go2_web_bridge/web_bridge_node.py")
    package = read("src/Go2_web_bridge/package.xml")
    for forbidden in (
        "PoseStamped",
        "PoseWithCovarianceStamped",
        "GoalStatusArray",
        "/goal_pose",
        "/initialpose",
        "/navigate_to_pose",
        "nav2_msgs",
        "action_msgs",
    ):
        assert forbidden not in bridge
        assert forbidden not in package
    assert "/odom" in bridge
    assert "/localization" in bridge
    assert "/tts_text" in bridge


def test_gateway_smoke_check_uses_scan_authorization_not_legacy_actions():
    adapter = read("src/Go2_control_gateway/go2_control_gateway/smoke_test_adapter.py")
    core = read("src/Go2_control_gateway/go2_control_gateway/smoke_test_core.py")
    package = read("src/Go2_control_gateway/package.xml")
    text = adapter + core + package
    assert "navigation_authorized" in adapter
    assert "GoalStatusArray" not in text
    assert "nav2_status" not in text
    assert "action_msgs" not in text
    assert "nav2_msgs" not in text
