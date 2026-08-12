import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml


PACKAGE = Path(__file__).resolve().parents[1]
ROOT = Path(__file__).resolve().parents[4]
LAUNCH = PACKAGE / "launch" / "scan_shadow.launch.py"
CONFIG = PACKAGE / "config" / "scan_shadow.yaml"
PUBLISHER = ROOT / "scripts" / "3d_nav" / "publish_test_initial_path.py"
README = PACKAGE / "README.md"


def load_publisher():
    spec = importlib.util.spec_from_file_location("publish_test_initial_path", PUBLISHER)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def stamp(sec=10, nanosec=0):
    return SimpleNamespace(sec=sec, nanosec=nanosec)


def transform(parent="camera_init", child="body", values=None, header_stamp=None):
    values = values or (1.0, 2.0, 3.0, 0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5))
    x, y, z, qx, qy, qz, qw = values
    return SimpleNamespace(
        header=SimpleNamespace(frame_id=parent, stamp=header_stamp or stamp()),
        child_frame_id=child,
        transform=SimpleNamespace(
            translation=SimpleNamespace(x=x, y=y, z=z),
            rotation=SimpleNamespace(x=qx, y=qy, z=qz, w=qw),
        ),
    )


def odometry(parent="camera_init", child="body", header_stamp=None):
    return SimpleNamespace(
        header=SimpleNamespace(frame_id=parent, stamp=header_stamp or stamp()),
        child_frame_id=child,
    )


def test_launch_is_fail_closed_and_starts_only_the_planner():
    text = LAUNCH.read_text(encoding="utf-8")
    compile(text, str(LAUNCH), "exec")

    assert text.count("Node(") == 1
    assert 'executable="scan_planner_node"' in text
    assert 'name="scan_planner"' in text
    assert 'namespace="go2_3d_shadow"' in text
    assert 'DeclareLaunchArgument("shadow_mode", default_value="true")' in text
    assert "_require_shadow" in text
    assert "raise RuntimeError" in text
    for forbidden in (
        "closed_loop_controller",
        "open_loop_controller",
        "go2_kinematic_sim",
        "go2_gait_publisher",
        "robot_state_publisher",
        "IncludeLaunchDescription",
    ):
        assert forbidden not in text


def test_launch_remaps_only_to_the_shadow_data_contract():
    text = LAUNCH.read_text(encoding="utf-8")
    for remap in (
        '("body_pose", "/Odometry")',
        '("sensor_pose", "/Odometry")',
        '("cloud", "/cloud_registered")',
        '("initial_path", "/go2_3d_shadow/initial_path")',
        '("planning/go2_execution_frozen", "/go2_3d_shadow/execution_frozen")',
        '("cmd_vel", "/go2_3d_shadow/cmd_vel")',
    ):
        assert remap in text
    assert '("cmd_vel", "/cmd_vel")' not in text


def test_config_is_mode3_world_cloud_and_has_no_global_tf_child():
    document = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))
    params = document["/**"]["ros__parameters"]

    assert params["fsm.navi_mode"] == 3
    assert params["grid_map.sensor_type"] == "lidar"
    assert params["grid_map.cloud_is_world"] is True
    assert params["grid_map.need_extrinsic"] is False
    assert params["grid_map.frame_id"] == "camera_init"
    assert params["grid_map.sliding_map_frame_id"] == ""
    assert params["grid_map.double_cylinder_radius"] >= 0.25
    assert params["grid_map.body_height"] >= 0.4
    assert params["manager.max_vel"] <= 0.4
    assert params["optimization.max_vel"] == params["manager.max_vel"]


def test_documentation_limits_d435_and_visualization_to_non_safety_use():
    text = README.read_text(encoding="utf-8").lower()
    assert "d435" in text
    assert "pre-fusion" in text
    assert "rviz" in text
    assert "non-safety" in text
    assert "representative" in text and "pending" in text
    for precondition in ("clock", "odometry", "subscriber", "delivery grace"):
        assert precondition in text


def test_path_seed_selects_the_exact_tf_edge_and_reuses_its_stamp_and_parent():
    module = load_publisher()
    wrong = transform(parent="camera_init", child="lidar")
    selected = transform()
    message = SimpleNamespace(transforms=[wrong, selected])

    seed = module.derive_path_seed(message, "camera_init", "body", 3, 0.5)

    assert seed.frame_id == "camera_init"
    assert seed.stamp is selected.header.stamp
    assert tuple(value for point in seed.positions for value in point) == pytest.approx(
        (1.0, 2.0, 3.0, 1.0, 2.5, 3.0, 1.0, 3.0, 3.0)
    )
    assert seed.orientation == pytest.approx((0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5)))


def test_path_seed_rejects_a_missing_or_reversed_edge():
    module = load_publisher()
    message = SimpleNamespace(transforms=[transform(parent="body", child="camera_init")])

    with pytest.raises(LookupError, match="camera_init.*body"):
        module.derive_path_seed(message, "camera_init", "body", 3, 0.5)


@pytest.mark.parametrize(
    "message,parent,child,count,step,error",
    [
        (SimpleNamespace(transforms=[transform(parent="", child="body")]), "", "body", 3, 0.5, "frame"),
        (SimpleNamespace(transforms=[transform(parent="camera_init", child="")]), "camera_init", "", 3, 0.5, "frame"),
        (SimpleNamespace(transforms=[transform(values=(math.nan, 0, 0, 0, 0, 0, 1))]), "camera_init", "body", 3, 0.5, "finite"),
        (SimpleNamespace(transforms=[transform(values=(0, 0, 0, 0, 0, 0, 0))]), "camera_init", "body", 3, 0.5, "quaternion"),
        (SimpleNamespace(transforms=[transform()]), "camera_init", "body", 0, 0.5, "pose_count"),
        (SimpleNamespace(transforms=[transform()]), "camera_init", "body", 3, 0.0, "step"),
    ],
)
def test_path_seed_rejects_invalid_inputs(message, parent, child, count, step, error):
    module = load_publisher()
    with pytest.raises(ValueError, match=error):
        module.derive_path_seed(message, parent, child, count, step)


@pytest.mark.parametrize(
    "bad_stamp,error",
    [
        (stamp(0, 0), "nonzero"),
        (stamp(-1, 0), "sec"),
        (stamp(1, -1), "nanosec"),
        (stamp(1, 1_000_000_000), "nanosec"),
        (stamp(1.0, 0), "integer"),
        (stamp(1, True), "integer"),
    ],
)
def test_builtin_time_validation_rejects_invalid_stamps(bad_stamp, error):
    module = load_publisher()
    with pytest.raises(ValueError, match=error):
        module.time_to_nanoseconds(bad_stamp, "test stamp")


def test_readiness_waits_when_tf_arrives_before_odometry():
    module = load_publisher()
    seed = module.derive_path_seed(
        SimpleNamespace(transforms=[transform(header_stamp=stamp(10, 100_000_000))]),
        "camera_init",
        "body",
        3,
        0.5,
    )
    clock = stamp(10, 200_000_000)

    reason = module.readiness_reason(
        seed, None, clock, 1, "camera_init", "body", 0.5
    )
    assert "odometry" in reason

    assert module.readiness_reason(
        seed,
        odometry(header_stamp=stamp(10, 150_000_000)),
        clock,
        1,
        "camera_init",
        "body",
        0.5,
    ) is None


def test_readiness_requires_clock_and_a_discovered_subscriber():
    module = load_publisher()
    seed = module.derive_path_seed(
        SimpleNamespace(transforms=[transform()]), "camera_init", "body", 3, 0.5
    )
    odom = odometry()

    assert "clock" in module.readiness_reason(
        seed, odom, None, 1, "camera_init", "body", 0.5
    )
    assert "subscriber" in module.readiness_reason(
        seed, odom, stamp(), 0, "camera_init", "body", 0.5
    )


@pytest.mark.parametrize(
    "sensor_stamp,clock_stamp,expected",
    [
        (stamp(9, 400_000_000), stamp(10, 0), "stale"),
        (stamp(10, 600_000_000), stamp(10, 0), "future"),
    ],
)
def test_readiness_rejects_stale_and_future_tf(sensor_stamp, clock_stamp, expected):
    module = load_publisher()
    seed = module.derive_path_seed(
        SimpleNamespace(transforms=[transform(header_stamp=sensor_stamp)]),
        "camera_init",
        "body",
        3,
        0.5,
    )
    reason = module.readiness_reason(
        seed,
        odometry(header_stamp=clock_stamp),
        clock_stamp,
        1,
        "camera_init",
        "body",
        0.5,
    )
    assert expected in reason


@pytest.mark.parametrize(
    "odom,error",
    [
        (odometry(parent="odom"), "parent frame"),
        (odometry(child="base_link"), "child frame"),
        (odometry(header_stamp=stamp(0, 0)), "nonzero"),
        (odometry(header_stamp=stamp(10, 1_000_000_000)), "nanosec"),
    ],
)
def test_readiness_rejects_bad_odometry_contract(odom, error):
    module = load_publisher()
    seed = module.derive_path_seed(
        SimpleNamespace(transforms=[transform()]), "camera_init", "body", 3, 0.5
    )
    reason = module.readiness_reason(
        seed, odom, stamp(), 1, "camera_init", "body", 0.5
    )
    assert error in reason


def test_settle_window_prevents_immediate_publish_when_scan_appears_last():
    module = load_publisher()
    seed = module.derive_path_seed(
        SimpleNamespace(transforms=[transform()]), "camera_init", "body", 3, 0.5
    )
    odom = odometry()
    clock = stamp()
    missing_scan = module.readiness_reason(
        seed, odom, clock, 0, "camera_init", "body", 0.5
    )

    ready_since, publish = module.update_readiness_window(
        None, 4.0, missing_scan, 0.5
    )
    assert ready_since is None and publish is False

    ready_since, publish = module.update_readiness_window(None, 5.0, None, 0.5)
    assert ready_since == 5.0 and publish is False
    ready_since, publish = module.update_readiness_window(ready_since, 5.49, None, 0.5)
    assert ready_since == 5.0 and publish is False
    ready_since, publish = module.update_readiness_window(ready_since, 5.5, None, 0.5)
    assert ready_since == 5.0 and publish is True


def test_settle_window_resets_on_readiness_drop_but_not_on_fresh_callbacks():
    module = load_publisher()
    ready_since, publish = module.update_readiness_window(None, 8.0, None, 0.5)
    assert ready_since == 8.0 and publish is False

    ready_since, publish = module.update_readiness_window(ready_since, 8.2, None, 0.5)
    assert ready_since == 8.0 and publish is False

    ready_since, publish = module.update_readiness_window(
        ready_since, 8.3, "subscriber disappeared", 0.5
    )
    assert ready_since is None and publish is False

    ready_since, publish = module.update_readiness_window(ready_since, 8.4, None, 0.5)
    assert ready_since == 8.4 and publish is False
    ready_since, publish = module.update_readiness_window(ready_since, 8.89, None, 0.5)
    assert ready_since == 8.4 and publish is False
    ready_since, publish = module.update_readiness_window(ready_since, 8.9, None, 0.5)
    assert ready_since == 8.4 and publish is True


@pytest.mark.parametrize("value", ["0", "-0.1", "nan", "inf"])
def test_settle_delay_rejects_nonpositive_or_nonfinite_values(value, capsys):
    module = load_publisher()
    with pytest.raises(SystemExit):
        module.parse_args(["--readiness-settle-delay", value])
    assert "--readiness-settle-delay must be finite and positive" in capsys.readouterr().err


def test_settle_delay_defaults_to_half_a_second():
    module = load_publisher()
    assert module.parse_args([]).readiness_settle_delay == 0.5


def test_publisher_has_no_control_or_fixed_global_transform_endpoint():
    text = PUBLISHER.read_text(encoding="utf-8")
    compile(text, str(PUBLISHER), "exec")
    lowered = text.lower()
    for forbidden in ("twist", "cmd_vel", "unitree", "sportclient"):
        assert forbidden not in lowered
    assert 'default="camera_init"' in text
    assert 'default="body"' in text
    assert 'default="/tf"' in text
    assert 'default="/Odometry"' in text
    assert 'default="/clock"' in text
    assert 'default="/go2_3d_shadow/initial_path"' in text
    assert "get_subscription_count()" in text
    assert "DELIVERY_GRACE_S" in text
    assert '"--readiness-settle-delay"' in text
