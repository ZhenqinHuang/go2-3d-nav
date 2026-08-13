import io
from pathlib import Path
import subprocess
import tarfile


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
FRONTEND_SRC = PACKAGE_ROOT / "frontend" / "src"
WEB_ROOT = PACKAGE_ROOT / "go2_web_console" / "web"


def source(relative):
    path = FRONTEND_SRC / relative
    assert path.is_file(), f"missing frontend source: {relative}"
    return path.read_text(encoding="utf-8")


def all_typescript():
    return "\n".join(
        path.read_text(encoding="utf-8")
        for path in FRONTEND_SRC.rglob("*")
        if path.suffix in {".ts", ".tsx"} and ".test." not in path.name
    )


def test_react_shell_contains_authenticated_login_map_and_go2_panel():
    app = source("App.tsx")
    login = source("components/Go2Login.tsx")
    panel = source("components/Go2ControlPanel.tsx")

    assert "Go2Login" in app
    assert "MapView" in app
    assert "Go2ControlPanel" in app
    assert 'autoComplete="username"' in login
    assert 'autoComplete="current-password"' in login
    for label in ("网关", "速度通路", "3D 导航", "控制权", "电量", "里程计"):
        assert label in panel


def test_2d_map_editor_and_conversion_surface_are_removed():
    for relative in (
        "components/MapEditor.tsx",
        "components/MapImportDialog.tsx",
        "components/LiveMappingPreview.tsx",
        "components/layers/OccupancyGridLayer.tsx",
    ):
        assert not (FRONTEND_SRC / relative).exists()


def test_mapping_panel_has_one_tomogram_completion_action():
    panel = source("components/MappingPanel.tsx")
    assert "结束建图并生成 Tomogram" in panel
    assert "client.stopMapping()" in panel
    assert "convertMapping" not in panel
    assert "2D 地图" not in panel


def test_console_uses_shared_map_with_separate_operating_workspaces():
    app = source("App.tsx")
    chrome = source("components/WorkspaceChrome.tsx")
    map_view = source("components/MapView.tsx")

    assert "WorkspaceChrome" in app
    assert "workspaceMode" in app
    for mode in ("control", "navigation", "mapping"):
        assert f"id: '{mode}'" in chrome
    for label in ("控制", "导航", "建图", "Go2", "雷达", "急停", "设置"):
        assert label in chrome
    assert "Global View" in map_view
    assert "Local View" in map_view
    assert "ThreeDHealthStrip" in map_view


def test_hold_to_run_has_all_release_and_fail_closed_paths():
    panel = source("components/Go2ControlPanel.tsx")

    for event in (
        "onPointerDown",
        "onPointerUp",
        "onPointerCancel",
        "onPointerLeave",
        "onLostPointerCapture",
        "keyup",
        "blur",
        "visibilitychange",
    ):
        assert event in panel
    assert "stopManual" in panel
    assert "isNavActive" in panel
    assert "manualEnabled" in panel


def test_keyboard_control_has_explicit_safety_switch_and_only_motion_shortcuts():
    panel = source("components/Go2ControlPanel.tsx")

    assert "Web 手动控制" in panel
    assert 'role="switch"' in panel
    for key in ("q:", "w:", "e:", "a:", "s:", "d:"):
        assert key in panel
    assert "event.code === 'Space'" in panel
    assert "key === 'f'" not in panel
    assert "key === 'p'" not in panel
    assert "recoveryStand" not in panel


def test_manual_press_is_not_delayed_by_a_zero_command_round_trip():
    panel = source("components/Go2ControlPanel.tsx")
    begin_manual = panel.split("const beginManual", 1)[1].split(
        "useEffect(() =>", 1
    )[0]

    assert "await stopManual()" not in begin_manual
    assert "clearManualTimer()" in begin_manual


def test_control_does_not_offer_lateral_motion_rejected_by_verified_gateway():
    panel = source("components/Go2ControlPanel.tsx")
    policy = source("components/controlPolicy.ts")

    assert 'label="左移"' not in panel
    assert 'label="右移"' not in panel
    assert "strafe-left" not in policy
    assert "strafe-right" not in policy


def test_go2_control_stays_mounted_across_workspaces_for_global_keyboard_control():
    app = source("App.tsx")
    panel = source("components/Go2ControlPanel.tsx")
    styles = source("components/Go2ControlPanel.css")

    assert "<Go2ControlPanel" in app
    assert "visible={workspaceMode === 'control'}" in app
    assert "workspaceMode === 'control' && (\n          <Go2ControlPanel" not in app
    assert "docked?: boolean" in panel
    assert "visible?: boolean" in panel
    assert "webManualEnabled: boolean" in panel
    assert "onWebManualEnabledChange" in panel
    assert "go2-control-panel ${docked ? 'docked'" in panel
    assert "workspace-hidden" in panel
    assert ".go2-control-panel.docked" in styles
    assert ".go2-control-panel.workspace-hidden" in styles
    assert "right: 16px" in styles
    # The legacy floating version remains available for compatibility.
    assert "aria-expanded" in panel
    assert "go2-control-toggle" in panel
    assert ".go2-control-panel.collapsed" in styles


def test_global_statusbar_shows_battery_and_keyboard_control_state():
    chrome = source("components/WorkspaceChrome.tsx")

    assert 'label="电量"' in chrome
    assert "state?.battery_percent" in chrome
    assert 'label="键盘"' in chrome
    assert "全局开启" in chrome
    assert "关闭键控" in chrome


def test_control_operations_use_only_fixed_same_origin_api():
    client = source("api/consoleClient.ts")
    combined = all_typescript()

    for endpoint in (
        "/api/login",
        "/api/control/acquire",
        "/api/control/manual",
        "/api/control/posture",
        "/api/control/emergency-stop",
        "/api/control/reset-emergency-stop",
        "/api/navigation/goal/preview",
        "/api/navigation/goal",
        "/api/navigation/cancel",
        "/api/navigation/system/status",
        "/api/navigation/system/start",
        "/api/navigation/system/stop",
        "/api/localization/initialpose",
        "/ws/state",
        "/ws/ros",
    ):
        assert endpoint in client
    assert "/api/arm" not in client
    assert "/api/disarm" not in client
    assert "/api/recovery-stand" not in client
    assert ".publish(" not in combined
    assert ".advertise(" not in combined
    assert "callService(" not in combined
    assert "sendGoal(" not in combined


def test_manual_http_api_reaches_the_real_ros_velocity_topic():
    client = source("api/consoleClient.ts")
    server = (PACKAGE_ROOT / "go2_web_console" / "console_server.py").read_text(
        encoding="utf-8"
    )
    adapter = (PACKAGE_ROOT / "go2_web_console" / "ros_adapter.py").read_text(
        encoding="utf-8"
    )

    assert "return this.mutate('/api/control/manual', command)" in client
    assert 'app.router.add_post("/api/control/manual", manual)' in server
    assert 'Twist, "/go2/manual_cmd_vel", 10' in adapter
    assert "self._manual_publisher.publish(message)" in adapter


def test_control_panel_exposes_unified_safety_state_and_only_two_postures():
    panel = source("components/Go2ControlPanel.tsx")

    for label in (
        "定位",
        "急停",
        "指令",
        "阻塞原因",
        "站立",
        "趴下",
        "复位急停",
    ):
        assert label in panel
    assert "recoveryStand" not in panel
    assert "confirm('确认让机器狗趴下吗？')" in panel


def test_pct_scan_visualization_and_confirmation_components_are_active():
    map_view = source("components/MapView.tsx")

    for component in (
        "ThreeDHealthStrip",
        "GoalConfirmation",
        "ScenePanel",
        "SystemLogPanel",
    ):
        assert component in map_view
    assert "previewGoal" in map_view
    assert "confirmGoal" in map_view
    assert "confirmationFor" in map_view


def test_navigation_system_uses_active_3d_bundle_and_reports_readiness():
    map_view = source("components/MapView.tsx")
    client = source("api/consoleClient.ts")

    for label in (
        "PCT + SCAN",
        "3D Navigation Console",
        "active PCD preview",
        "SCAN B-spline",
    ):
        assert label in map_view
    assert "/api/navigation/system/start" in client
    assert "/api/navigation/system/speed" not in client
    assert "active_bundle" in client


def test_live_cloud_never_falls_back_to_false_map_coordinates():
    point_cloud = source("components/layers/PointCloudLayer.tsx")
    layer_configs = source("constants/layerConfigs.ts")

    assert "topic: '/cloud_registered'" in layer_configs
    assert "hiding cloud until transform is valid" in point_cloud
    assert "return;" in point_cloud


def test_navigation_visuals_use_thick_paths_and_directional_robot_marker():
    path_layer = source("components/layers/PathLayer.tsx")
    robot_layer = source("components/layers/RobotLayer.tsx")
    layer_configs = source("constants/layerConfigs.ts")

    assert "Line2" in path_layer
    assert "LineMaterial" in path_layer
    assert "Math.max" in path_layer
    assert "lineWidth: 5" in layer_configs
    assert "go2_heading_marker" in robot_layer
    assert "ROS base_link uses +X as forward" in robot_layer
    assert "ShapeGeometry" in robot_layer


def test_production_bundle_is_hashed_and_contains_console_endpoints():
    index = (WEB_ROOT / "index.html").read_text(encoding="utf-8")
    javascript = "\n".join(
        path.read_text(encoding="utf-8")
        for path in (WEB_ROOT / "assets").glob("*.js")
    )

    assert '<div id="root"></div>' in index
    assert "/assets/" in index
    assert "/api/navigation/goal" in javascript
    assert "/api/navigation/system/start" in javascript
    assert "/api/control/manual" in javascript
    assert "/ws/ros" in javascript


def test_linux_deployment_files_are_forced_to_lf():
    attributes = (PACKAGE_ROOT / ".gitattributes").read_text(encoding="utf-8")
    assert "*.sh text eol=lf" in attributes
    assert "*.service text eol=lf" in attributes

    deploy_files = [
        *PACKAGE_ROOT.glob("scripts/*.sh"),
        *PACKAGE_ROOT.glob("systemd/*.service"),
    ]
    assert deploy_files
    if (PACKAGE_ROOT / ".git").exists():
        archive = subprocess.check_output(
            ["git", "archive", "--format=tar", "HEAD"],
            cwd=PACKAGE_ROOT,
        )
        with tarfile.open(fileobj=io.BytesIO(archive), mode="r:") as bundle:
            contents = {
                str(path.relative_to(PACKAGE_ROOT)).replace("\\", "/"):
                bundle.extractfile(
                    str(path.relative_to(PACKAGE_ROOT)).replace("\\", "/")
                ).read()
                for path in deploy_files
            }
    else:
        contents = {
            str(path.relative_to(PACKAGE_ROOT)): path.read_bytes()
            for path in deploy_files
        }
    for relative_path, content in contents.items():
        assert b"\r" not in content, f"{relative_path} contains CRLF"


def test_frontend_installer_uses_verified_bundle_when_jetson_has_no_node():
    build_script = (PACKAGE_ROOT / "scripts" / "build_frontend.sh").read_text(
        encoding="utf-8"
    )

    assert "command -v npm" in build_script
    assert "production bundle already present; skipping target build" in build_script
    assert "npm is unavailable and production bundle is incomplete" in build_script
