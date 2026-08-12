import hashlib
import importlib.util
import json
import math
import os
import re
import shutil
import sqlite3
import subprocess
import sys
import types
from pathlib import Path

import pytest


ROOT = Path(__file__).resolve().parents[1]
RATE_PROBE = ROOT / "scripts/3d_nav/topic_rate_probe.py"
NODE_GATE = ROOT / "scripts/3d_nav/capture_node_gate.py"
CAPTURE = ROOT / "scripts/3d_nav/capture_stationary_full_sensors.sh"
RS_ENUMERATE_424 = ROOT / "test/fixtures/d435i_example_rs_enumerate_424x240.txt"


def find_bash():
    candidates = [
        Path(r"C:\Program Files\Git\bin\bash.exe"),
        Path("/bin/bash"),
    ]
    for candidate in candidates:
        if candidate.is_file():
            return str(candidate)
    return None


def to_bash_path(bash, path):
    if os.name != "nt":
        return str(path)
    result = subprocess.run(
        [bash, "--noprofile", "--norc", "-c", 'cygpath -u "$1"', "_", str(path)],
        capture_output=True, text=True, check=True,
    )
    return result.stdout.strip()


def extract_shell_function(text, name):
    start = text.index(name + "()")
    end = text.index("\n}\n", start) + 3
    return text[start:end]


def load_module(path, name):
    assert path.is_file(), f"missing production module: {path}"
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def install_fake_owner_rclpy(monkeypatch, observations):
    class Node:
        def get_publishers_info_by_topic(self, topic):
            assert topic == "/tf"
            if len(observations) > 1:
                return observations.pop(0)
            return observations[0]

        def destroy_node(self):
            pass

    state = {"ok": False}
    fake = types.ModuleType("rclpy")
    fake.init = lambda args=None: state.update(ok=True)
    fake.create_node = lambda name: Node()
    fake.spin_once = lambda node, timeout_sec: None
    fake.ok = lambda: state["ok"]
    fake.shutdown = lambda: state.update(ok=False)
    monkeypatch.setitem(sys.modules, "rclpy", fake)


def fake_owner_endpoint(node_name="laser_mapping", gid=None):
    policy = lambda name: types.SimpleNamespace(name=name)
    return types.SimpleNamespace(
        node_name=node_name, node_namespace="/",
        topic_type="tf2_msgs/msg/TFMessage",
        endpoint_gid=gid or bytes(range(24)),
        qos_profile=types.SimpleNamespace(
            reliability=policy("RMW_QOS_POLICY_RELIABILITY_RELIABLE"),
            durability=policy("RMW_QOS_POLICY_DURABILITY_VOLATILE"),
        ),
    )


def write_expected_owner(path):
    gid = ".".join("{:02x}".format(value) for value in range(24))
    path.write_text(json.dumps({
        "node": "/laser_mapping",
        "gid": gid,
        "type": "tf2_msgs/msg/TFMessage",
        "qos": {"reliability": "reliable", "durability": "volatile"},
    }), encoding="utf-8")
    return path


def test_rate_summary_records_structured_rate_frame_and_type():
    probe = load_module(RATE_PROBE, "stationary_topic_rate_probe")

    result = probe.summarize_rate(
        timestamps_ns=[0, 100_000_000, 200_000_000, 300_000_000],
        frames=["camera_init"] * 4,
        message_type="nav_msgs/msg/Odometry",
        expected_type="nav_msgs/msg/Odometry",
        expected_frame="camera_init",
        min_count=4,
        min_rate_hz=5.0,
        wall_duration_s=0.4,
    )

    assert result["valid"] is True
    assert result["count"] == 4
    assert result["rate_hz"] == pytest.approx(10.0)
    assert result["frames"] == ["camera_init"]
    assert result["type"] == "nav_msgs/msg/Odometry"
    assert result["failed_constraints"] == []


def test_rate_summary_rejects_low_rate_wrong_frame_and_type():
    probe = load_module(RATE_PROBE, "stationary_topic_rate_probe_low")

    result = probe.summarize_rate(
        timestamps_ns=[0, 1_000_000_000],
        frames=["wrong"],
        message_type="sensor_msgs/msg/Image",
        expected_type="sensor_msgs/msg/PointCloud2",
        expected_frame="body",
        min_count=3,
        min_rate_hz=5.0,
        wall_duration_s=2.0,
    )

    assert result["valid"] is False
    assert result["failed_constraints"] == ["count", "rate", "type", "frame"]


def test_rate_summary_rejects_short_burst_then_stall_and_any_mixed_frame():
    probe = load_module(RATE_PROBE, "stationary_topic_rate_probe_stall")
    burst = probe.summarize_rate(
        [0, 100_000_000], ["camera_init", "camera_init"],
        "nav_msgs/msg/Odometry", "nav_msgs/msg/Odometry", "camera_init",
        2, 5.0, 5.0,
    )
    mixed = probe.summarize_rate(
        [0, 100_000_000, 200_000_000], ["camera_init", "wrong", "camera_init"],
        "nav_msgs/msg/Odometry", "nav_msgs/msg/Odometry", "camera_init",
        2, 1.0, 0.3,
    )
    assert burst["valid"] is False and "rate" in burst["failed_constraints"]
    assert mixed["valid"] is False and "frame" in mixed["failed_constraints"]


def test_rate_summary_rejects_high_rate_burst_followed_by_long_stall():
    probe = load_module(RATE_PROBE, "stationary_topic_rate_probe_high_burst")
    timestamps = [index * 3_000_000 for index in range(30)]
    result = probe.summarize_rate(
        timestamps, ["camera_init"] * len(timestamps),
        "nav_msgs/msg/Odometry", "nav_msgs/msg/Odometry", "camera_init",
        2, 5.0, 5.0,
    )
    assert result["rate_hz"] == pytest.approx(6.0)
    assert result["valid"] is False
    assert "continuity" in result["failed_constraints"]
    assert result["maximum_allowed_gap_s"] == pytest.approx(1.0)


def test_explicit_rate_window_accepts_independent_leading_and_trailing_gaps():
    probe = load_module(RATE_PROBE, "stationary_topic_explicit_window_edges")
    timestamps = [
        600_000_000 + round(index * 1_000_000_000 / 13)
        for index in range(50)
    ]
    result = probe.summarize_rate(
        timestamps, ["camera"] * len(timestamps),
        "sensor_msgs/msg/Image", "sensor_msgs/msg/Image", "camera",
        2, 10.0, 5.0, window_start_ns=0, window_end_ns=5_000_000_000,
    )

    assert result["valid"] is True
    assert result["rate_hz"] == pytest.approx(10.0)
    assert result["leading_gap_s"] == pytest.approx(0.6)
    assert result["trailing_gap_s"] < 1.0


def test_explicit_rate_window_rejects_leading_stall():
    probe = load_module(RATE_PROBE, "stationary_topic_explicit_window_stall")
    timestamps = [
        1_200_000_000 + round(index * 1_000_000_000 / 13)
        for index in range(50)
    ]
    result = probe.summarize_rate(
        timestamps, ["camera"] * len(timestamps),
        "sensor_msgs/msg/Image", "sensor_msgs/msg/Image", "camera",
        2, 10.0, 5.0, window_start_ns=0, window_end_ns=5_000_000_000,
    )

    assert result["valid"] is False
    assert "continuity" in result["failed_constraints"]
    assert result["leading_gap_s"] == pytest.approx(1.2)


def test_explicit_rate_window_filters_outside_samples_but_keeps_terminal_stall():
    probe = load_module(RATE_PROBE, "stationary_topic_explicit_window_outside")
    healthy = [100_000_000 + index * 98_000_000 for index in range(50)]
    result = probe.summarize_rate(
        [-500_000, *healthy, 5_000_500_000], ["camera"] * 52,
        "sensor_msgs/msg/Image", "sensor_msgs/msg/Image", "camera",
        2, 10.0, 5.0, window_start_ns=0, window_end_ns=5_000_000_000,
    )

    assert result["valid"] is True
    assert result["count"] == 50
    assert result["rate_hz"] == pytest.approx(10.0)
    assert result["outside_before_count"] == 1
    assert result["outside_after_count"] == 1
    assert result["trailing_gap_s"] == pytest.approx(0.098)

    stalled = [100_000_000 + round(index * 3_800_000_000 / 49) for index in range(50)]
    stalled_result = probe.summarize_rate(
        [*stalled, 5_000_500_000], ["camera"] * 51,
        "sensor_msgs/msg/Image", "sensor_msgs/msg/Image", "camera",
        2, 10.0, 5.0, window_start_ns=0, window_end_ns=5_000_000_000,
    )

    assert stalled_result["count"] == 50
    assert stalled_result["rate_hz"] == pytest.approx(10.0)
    assert stalled_result["outside_before_count"] == 0
    assert stalled_result["outside_after_count"] == 1
    assert stalled_result["trailing_gap_s"] == pytest.approx(1.1)
    assert stalled_result["valid"] is False
    assert "continuity" in stalled_result["failed_constraints"]


def test_explicit_rate_window_never_masks_original_frame_misalignment():
    probe = load_module(RATE_PROBE, "stationary_window_frame_misalignment")
    result = probe.summarize_rate(
        [-1, 1, 2], ["camera", "camera"],
        "sensor_msgs/msg/Image", "sensor_msgs/msg/Image", "camera",
        2, 1.0, 2e-9, window_start_ns=0, window_end_ns=2,
    )

    assert result["count"] == 2
    assert result["outside_before_count"] == 1
    assert result["valid"] is False
    assert "frame" in result["failed_constraints"]


def test_owner_monitor_waits_for_same_gid_node_metadata_then_becomes_ready(tmp_path, monkeypatch):
    gate = load_module(NODE_GATE, "stationary_capture_owner_monitor")
    install_fake_owner_rclpy(monkeypatch, [
        [],
        [fake_owner_endpoint("_NODE_NAME_UNKNOWN_")],
        [fake_owner_endpoint()],
    ])
    evidence = tmp_path / "owner.json"
    ready = tmp_path / "ready.json"
    expected = write_expected_owner(tmp_path / "expected.json")

    result = gate.monitor_topic_owner(
        "/tf", "/laser_mapping", "tf2_msgs/msg/TFMessage",
        "reliable", "volatile", expected, evidence, ready, 0.02, 0.5,
    )

    assert result == {"valid": True, "topic": "/tf"}
    assert json.loads(ready.read_text(encoding="utf-8"))["owner"]["node"] == "/laser_mapping"
    assert json.loads(evidence.read_text(encoding="utf-8"))["valid"] is True


def test_owner_monitor_rejects_wrong_gid_even_while_node_metadata_is_unstable(tmp_path, monkeypatch):
    gate = load_module(NODE_GATE, "stationary_capture_owner_wrong_gid")
    install_fake_owner_rclpy(monkeypatch, [[fake_owner_endpoint(
        "_NODE_NAME_UNKNOWN_", bytes([99]) * 24,
    )]])
    evidence = tmp_path / "owner.json"

    with pytest.raises(gate.GateError, match="GID"):
        gate.monitor_topic_owner(
            "/tf", "/laser_mapping", "tf2_msgs/msg/TFMessage",
            "reliable", "volatile", write_expected_owner(tmp_path / "expected.json"),
            evidence, tmp_path / "ready.json", 0.02, 0.5,
        )

    snapshot = json.loads(evidence.read_text(encoding="utf-8"))
    assert snapshot["valid"] is False
    assert snapshot["endpoints"][0]["gid"] == "63" * 24


def test_owner_monitor_rejects_duplicate_publishers_before_ready(tmp_path, monkeypatch):
    gate = load_module(NODE_GATE, "stationary_capture_owner_duplicate")
    install_fake_owner_rclpy(monkeypatch, [[
        fake_owner_endpoint("_NODE_NAME_UNKNOWN_"),
        fake_owner_endpoint("_NODE_NAME_UNKNOWN_", bytes([88]) * 24),
    ]])
    evidence = tmp_path / "owner.json"

    with pytest.raises(gate.GateError, match="exactly one"):
        gate.monitor_topic_owner(
            "/tf", "/laser_mapping", "tf2_msgs/msg/TFMessage",
            "reliable", "volatile", write_expected_owner(tmp_path / "expected.json"),
            evidence, tmp_path / "ready.json", 0.02, 0.5,
        )

    assert len(json.loads(evidence.read_text(encoding="utf-8"))["endpoints"]) == 2


@pytest.mark.parametrize("drift", [
    fake_owner_endpoint("wrong_node"),
    fake_owner_endpoint(gid=bytes([77]) * 24),
])
def test_owner_monitor_rejects_node_or_gid_drift_after_ready(tmp_path, monkeypatch, drift):
    gate = load_module(NODE_GATE, "stationary_capture_owner_drift")
    install_fake_owner_rclpy(monkeypatch, [
        [fake_owner_endpoint()],
        [drift],
    ])
    evidence = tmp_path / "owner.json"
    ready = tmp_path / "ready.json"

    with pytest.raises(gate.GateError):
        gate.monitor_topic_owner(
            "/tf", "/laser_mapping", "tf2_msgs/msg/TFMessage",
            "reliable", "volatile", write_expected_owner(tmp_path / "expected.json"),
            evidence, ready, 0.02, 0.5,
        )

    assert ready.is_file()
    assert json.loads(evidence.read_text(encoding="utf-8"))["valid"] is False


def test_odometry_summary_uses_explicit_stationary_limits():
    probe = load_module(RATE_PROBE, "stationary_topic_rate_probe_odom")
    samples = [
        {
            "position": [0.0, 0.0, 0.0],
            "orientation": [0.0, 0.0, 0.0, 1.0],
            "linear": [0.01, 0.0, 0.0],
            "angular": [0.0, 0.0, 0.01],
        },
        {
            "position": [0.02, 0.0, 0.0],
            "orientation": [0.0, 0.0, math.sin(0.01), math.cos(0.01)],
            "linear": [0.03, 0.0, 0.0],
            "angular": [0.0, 0.0, 0.02],
        },
    ]

    result = probe.summarize_odometry(
        samples,
        max_linear_speed=0.05,
        max_angular_speed=0.05,
        max_position_drift=0.05,
        max_yaw_drift=0.05,
    )

    assert result["valid"] is True
    assert result["max_linear_speed"] == pytest.approx(0.03)
    assert result["max_angular_speed"] == pytest.approx(0.02)
    assert result["max_position_drift"] == pytest.approx(0.02)
    assert result["max_yaw_drift"] == pytest.approx(0.02)
    assert result["limits"] == {
        "max_linear_speed": 0.05,
        "max_angular_speed": 0.05,
        "max_position_drift": 0.05,
        "max_yaw_drift": 0.05,
    }


def test_odometry_summary_rejects_each_exceeded_limit():
    probe = load_module(RATE_PROBE, "stationary_topic_rate_probe_odom_fail")
    samples = [
        {
            "position": [0.0, 0.0, 0.0],
            "orientation": [0.0, 0.0, 0.0, 1.0],
            "linear": [0.0, 0.0, 0.0],
            "angular": [0.0, 0.0, 0.0],
        },
        {
            "position": [1.0, 0.0, 0.0],
            "orientation": [0.0, 0.0, math.sin(0.5), math.cos(0.5)],
            "linear": [1.0, 0.0, 0.0],
            "angular": [0.0, 0.0, 1.0],
        },
    ]

    result = probe.summarize_odometry(
        samples,
        max_linear_speed=0.1,
        max_angular_speed=0.1,
        max_position_drift=0.1,
        max_yaw_drift=0.1,
    )

    assert result["valid"] is False
    assert result["failed_constraints"] == [
        "linear_speed",
        "angular_speed",
        "position_drift",
        "yaw_drift",
    ]


def test_odometry_summary_rejects_nonfinite_samples():
    probe = load_module(RATE_PROBE, "stationary_odometry_nonfinite")
    sample = {
        "position": [0.0, 0.0, 0.0],
        "orientation": [0.0, 0.0, 0.0, 1.0],
        "linear": [math.nan, 0.0, 0.0],
        "angular": [0.0, 0.0, 0.0],
    }
    result = probe.summarize_odometry([sample], 1.0, 1.0, 1.0, 1.0)
    assert result["valid"] is False
    assert "nonfinite" in result["failed_constraints"]
    later_nan = dict(sample)
    later_nan["linear"] = [0.1, math.nan, 0.0]
    result = probe.summarize_odometry([
        {**sample, "linear": [0.1, 0.0, 0.0]}, later_nan,
    ], 1.0, 1.0, 1.0, 1.0)
    assert result["valid"] is False and "nonfinite" in result["failed_constraints"]


TOPIC_INFO = """\
Type: tf2_msgs/msg/TFMessage

Publisher count: 1

Node name: laser_mapping
Node namespace: /
Topic type: tf2_msgs/msg/TFMessage
Endpoint type: PUBLISHER
GID: 01.02.03.04
QoS profile:
  Reliability: RMW_QOS_POLICY_RELIABILITY_RELIABLE
  Durability: RMW_QOS_POLICY_DURABILITY_VOLATILE

Subscription count: 0
"""


def test_node_gate_requires_one_exact_fast_node():
    gate = load_module(NODE_GATE, "stationary_capture_node_gate")

    assert gate.require_unique_fast_node(["/other", "/laser_mapping"]) == "/laser_mapping"
    for invalid in (
        ["/laserMapping"],
        ["/laser_mapping", "/laser_mapping"],
        ["/laser_mapping", "/laserMapping"],
        ["/ns/laser_mapping"],
    ):
        with pytest.raises(gate.GateError):
            gate.require_unique_fast_node(invalid)


def test_fast_node_discovery_distinguishes_pending_from_wrong_or_duplicate():
    gate = load_module(NODE_GATE, "stationary_fast_node_discovery")

    with pytest.raises(gate.DiscoveryPending):
        gate.require_unique_fast_node(["/ambient"], allow_pending=True)
    assert gate.require_unique_fast_node(
        ["/ambient", "/laser_mapping"], allow_pending=True,
    ) == "/laser_mapping"
    for invalid in (
        ["/ambient", "/laserMapping"],
        ["/ambient", "/ns/laser_mapping"],
        ["/laser_mapping", "/laser_mapping"],
    ):
        with pytest.raises(gate.GateError) as error:
            gate.require_unique_fast_node(invalid, allow_pending=True)
        assert not isinstance(error.value, gate.DiscoveryPending)


def test_topic_owner_discovery_waits_only_for_zero_publishers():
    gate = load_module(NODE_GATE, "stationary_topic_owner_discovery")
    empty = {
        "type": "nav_msgs/msg/Odometry",
        "publisher_count": 0,
        "endpoints": [],
    }
    with pytest.raises(gate.DiscoveryPending):
        gate.validate_topic_owner(
            empty, "/laser_mapping", "nav_msgs/msg/Odometry",
            "reliable", "volatile", allow_pending=True,
        )

    wrong_type_without_publisher = dict(empty, type="wrong_msgs/msg/Odometry")
    with pytest.raises(gate.GateError) as error:
        gate.validate_topic_owner(
            wrong_type_without_publisher, "/laser_mapping",
            "nav_msgs/msg/Odometry", "reliable", "volatile",
            allow_pending=True,
        )
    assert not isinstance(error.value, gate.DiscoveryPending)

    wrong = gate.parse_topic_info(TOPIC_INFO)
    with pytest.raises(gate.GateError) as error:
        gate.validate_topic_owner(
            wrong, "/wrong", "tf2_msgs/msg/TFMessage",
            "reliable", "volatile", allow_pending=True,
        )
    assert not isinstance(error.value, gate.DiscoveryPending)


def test_shared_graph_discovery_waits_only_for_pending_and_checks_process(tmp_path):
    bash = find_bash()
    if not bash:
        pytest.skip("Bash unavailable")
    text = CAPTURE.read_text(encoding="utf-8")
    function = extract_shell_function(text, "wait_for_graph_discovery")
    shell = f'''set -u
{function}
sleep() {{ :; }}

alive=true
assert_process_alive() {{ test "${{alive}}" = true; }}

calls=0
pending_then_exact() {{
  calls=$((calls + 1))
  test "${{calls}}" -lt 3 && return 3
  return 0
}}
wait_for_graph_discovery fast 4 pending_then_exact
test "${{calls}}" -eq 3

calls=0
always_pending() {{ calls=$((calls + 1)); return 3; }}
set +e
wait_for_graph_discovery fast 3 always_pending
rc=$?
set -e
test "${{rc}}" -eq 1
test "${{calls}}" -eq 3

for terminal_rc in 2 7; do
  calls=0
  pending_then_wrong() {{
    calls=$((calls + 1))
    test "${{calls}}" -eq 1 && return 3
    return "${{terminal_rc}}"
  }}
  set +e
  wait_for_graph_discovery fast 4 pending_then_wrong
  rc=$?
  set -e
  test "${{rc}}" -eq "${{terminal_rc}}"
  test "${{calls}}" -eq 2
done

calls=0
alive_checks=0
assert_process_alive() {{
  alive_checks=$((alive_checks + 1))
  test "${{alive_checks}}" -lt 2
}}
set +e
wait_for_graph_discovery fast 4 always_pending
rc=$?
set -e
test "${{rc}}" -eq 1
test "${{calls}}" -eq 1
'''
    result = subprocess.run(
        [bash, "--noprofile", "--norc", "-c", shell],
        capture_output=True, text=True, check=False, timeout=15,
    )
    assert result.returncode == 0, result.stderr


def test_graph_probes_never_confuse_external_cli_rc3_with_pending(tmp_path):
    bash = find_bash()
    if not bash:
        pytest.skip("Bash unavailable")
    text = CAPTURE.read_text(encoding="utf-8")
    functions = "\n".join((
        extract_shell_function(text, "probe_topic_owner"),
        extract_shell_function(text, "probe_fast_node_identity"),
    ))
    run_tmp = to_bash_path(bash, tmp_path)
    shell = f'''set -u
{functions}
RUN_TMP={run_tmp!r}
NODE_GATE=/does/not/matter
mkdir -p "${{RUN_TMP}}/evidence"

run_ros_cli() {{ printf '%s\n' source-or-cli-failed; return 3; }}
set +e
probe_topic_owner /Odometry fast-odometry /laser_mapping nav_msgs/msg/Odometry reliable volatile
topic_rc=$?
probe_fast_node_identity
node_rc=$?
set -e
test "${{topic_rc}}" -eq 2
test "${{node_rc}}" -eq 2

run_ros_cli() {{ printf "%s\n" "Unknown topic '/Odometry'"; return 3; }}
set +e
probe_topic_owner /Odometry fast-odometry /laser_mapping nav_msgs/msg/Odometry reliable volatile
unknown_rc=$?
set -e
test "${{unknown_rc}}" -eq 3
'''
    result = subprocess.run(
        [bash, "--noprofile", "--norc", "-c", shell],
        capture_output=True, text=True, check=False, timeout=15,
    )
    assert result.returncode == 0, result.stderr


def test_topic_gate_records_exact_owner_gid_type_and_qos():
    gate = load_module(NODE_GATE, "stationary_capture_topic_gate")

    parsed = gate.parse_topic_info(TOPIC_INFO)
    result = gate.validate_topic_owner(
        parsed,
        expected_node="/laser_mapping",
        expected_type="tf2_msgs/msg/TFMessage",
        reliability="reliable",
        durability="volatile",
    )

    assert result == {
        "node": "/laser_mapping",
        "gid": "01.02.03.04",
        "type": "tf2_msgs/msg/TFMessage",
        "qos": {"reliability": "reliable", "durability": "volatile"},
    }


def test_topic_info_parser_accepts_full_foxy_qos_blocks_and_ignores_subscribers():
    gate = load_module(NODE_GATE, "stationary_topic_full_foxy")
    text = TOPIC_INFO.replace(
        "  Durability: RMW_QOS_POLICY_DURABILITY_VOLATILE\n",
        "  Durability: RMW_QOS_POLICY_DURABILITY_VOLATILE\n"
        "  Lifespan: Infinite\n"
        "  Deadline: Infinite\n"
        "  Liveliness: AUTOMATIC\n"
        "  Liveliness lease duration: Infinite\n",
    ) + """
Node name: probe
Node namespace: /
Topic type: tf2_msgs/msg/TFMessage
Endpoint type: SUBSCRIPTION
GID: aa.bb
QoS profile:
  Reliability: RELIABLE
  Durability: VOLATILE
  Lifespan: Infinite
"""
    result = gate.validate_topic_owner(
        gate.parse_topic_info(text), "/laser_mapping", "tf2_msgs/msg/TFMessage",
        "reliable", "volatile",
    )
    assert result["gid"] == "01.02.03.04"


def test_topic_gate_rejects_duplicate_publishers_and_qos_mismatch():
    gate = load_module(NODE_GATE, "stationary_capture_topic_gate_fail")
    duplicate = TOPIC_INFO.replace(
        "Subscription count: 0",
        """Node name: other
Node namespace: /
Topic type: tf2_msgs/msg/TFMessage
Endpoint type: PUBLISHER
GID: 05.06
QoS profile:
  Reliability: RMW_QOS_POLICY_RELIABILITY_RELIABLE
  Durability: RMW_QOS_POLICY_DURABILITY_VOLATILE

Subscription count: 0""",
    ).replace("Publisher count: 1", "Publisher count: 2")
    with pytest.raises(gate.GateError):
        gate.validate_topic_owner(
            gate.parse_topic_info(duplicate),
            "/laser_mapping",
            "tf2_msgs/msg/TFMessage",
            "reliable",
            "volatile",
        )


def test_publisher_snapshot_rejects_unparsed_declared_publishers():
    gate = load_module(NODE_GATE, "stationary_snapshot_count_mismatch")
    malformed = {"type": "x", "publisher_count": 1, "endpoints": []}
    with pytest.raises(gate.GateError, match="publisher endpoint count"):
        gate.publisher_snapshot({"/cmd_vel": malformed})
    with pytest.raises(gate.GateError):
        gate.validate_topic_owner(
            gate.parse_topic_info(TOPIC_INFO),
            "/laser_mapping",
            "tf2_msgs/msg/TFMessage",
            "best_effort",
            "volatile",
        )


def test_tf_gate_proves_sampled_edge_owner_from_unique_endpoint():
    gate = load_module(NODE_GATE, "stationary_capture_tf_gate")
    tf_yaml = """\
transforms:
- header:
    frame_id: camera_init
  child_frame_id: body
"""

    result = gate.validate_tf_edge_owner(
        tf_yaml,
        gate.parse_topic_info(TOPIC_INFO),
        parent="camera_init",
        child="body",
        expected_node="/laser_mapping",
        reliability="reliable",
        durability="volatile",
    )

    assert result["edge"] == ["camera_init", "body"]
    assert result["owner"]["node"] == "/laser_mapping"
    assert result["owner"]["gid"] == "01.02.03.04"


def test_structured_tf_edge_probe_requires_target_count_and_full_window_rate():
    probe = load_module(RATE_PROBE, "stationary_tf_edge_probe")
    valid = probe.summarize_tf_edge(
        [0, 100_000_000, 200_000_000],
        [("camera_init", "body"), ("odom", "base_link")],
        "camera_init", "body", 3, 5.0, 0.3,
    )
    stalled = probe.summarize_tf_edge(
        [0, 100_000_000], [("camera_init", "body")],
        "camera_init", "body", 2, 5.0, 5.0,
    )
    assert valid["valid"] is True
    assert valid["edge"] == ["camera_init", "body"]
    assert stalled["valid"] is False and "rate" in stalled["failed_constraints"]
    malformed = probe.summarize_tf_edge(
        [0], [("", "body"), ("body", "body")],
        "camera_init", "body", 1, 0.0, 1.0,
    )
    assert malformed["valid"] is False and "format" in malformed["failed_constraints"]


def install_fake_probe_runtime(
    probe, monkeypatch, schedule, message_factory, spin_overshoot_s=0.0,
):
    class Clock:
        def __init__(self):
            self.now = 0.0
            self.events = list(schedule)
            self.callback = None

        def monotonic(self):
            return self.now

        def monotonic_ns(self):
            return round(self.now * 1_000_000_000)

        def spin_once(self, node, timeout_sec):
            deadline = self.now + timeout_sec
            if self.events and self.events[0][0] <= deadline + spin_overshoot_s:
                self.now, payload = self.events.pop(0)
                self.callback(message_factory(payload))
            else:
                self.now = deadline

    clock = Clock()

    class Node:
        def create_subscription(self, message_class, topic, callback, qos):
            clock.callback = callback
            return object()

        def destroy_subscription(self, subscription):
            pass

        def destroy_node(self):
            pass

    fake_rclpy = types.ModuleType("rclpy")
    fake_rclpy.init = lambda args=None: None
    fake_rclpy.create_node = lambda name: Node()
    fake_rclpy.spin_once = clock.spin_once
    fake_rclpy.ok = lambda: True
    fake_rclpy.shutdown = lambda: None
    fake_qos = types.ModuleType("rclpy.qos")
    fake_qos.QoSProfile = lambda depth: types.SimpleNamespace(depth=depth)
    fake_qos.QoSReliabilityPolicy = types.SimpleNamespace(
        RELIABLE="reliable", BEST_EFFORT="best_effort"
    )
    fake_qos.QoSDurabilityPolicy = types.SimpleNamespace(
        TRANSIENT_LOCAL="transient_local", VOLATILE="volatile"
    )
    fake_utilities = types.ModuleType("rosidl_runtime_py.utilities")
    fake_utilities.get_message = lambda name: object
    monkeypatch.setitem(sys.modules, "rclpy", fake_rclpy)
    monkeypatch.setitem(sys.modules, "rclpy.qos", fake_qos)
    monkeypatch.setitem(sys.modules, "rosidl_runtime_py.utilities", fake_utilities)
    monkeypatch.setattr(probe.time, "monotonic", clock.monotonic)
    monkeypatch.setattr(probe.time, "monotonic_ns", clock.monotonic_ns)
    return clock


def run_fake_image_probe(
    monkeypatch, capsys, schedule, module_name, ready_timeout=10,
    spin_overshoot_s=0.0,
):
    probe = load_module(RATE_PROBE, module_name)
    clock = install_fake_probe_runtime(
        probe, monkeypatch, schedule,
        lambda frame: types.SimpleNamespace(
            header=types.SimpleNamespace(frame_id=frame)
        ),
        spin_overshoot_s,
    )

    rc = probe.main([
        "--topic", "/camera/aligned_depth_to_color/image_raw",
        "--type", "sensor_msgs/msg/Image", "--duration", "5",
        "--min-count", "2", "--min-rate", "10",
        "--expected-frame", "camera_color_optical_frame",
        "--topic-ready-timeout", str(ready_timeout),
    ])
    return rc, json.loads(capsys.readouterr().out), clock.now


def test_image_probe_excludes_delayed_first_valid_frame_from_full_window(monkeypatch, capsys):
    schedule = [(1.0, "wrong_frame"), (2.7, "camera_color_optical_frame")]
    schedule.extend(
        (2.7 + (index + 1) / 13.0, "camera_color_optical_frame")
        for index in range(65)
    )

    rc, result, elapsed = run_fake_image_probe(
        monkeypatch, capsys, schedule, "stationary_image_ready_delayed"
    )

    assert rc == 0 and result["valid"] is True
    assert result["readiness_duration_s"] == pytest.approx(2.7)
    assert result["readiness_observed_frames"] == ["camera_color_optical_frame", "wrong_frame"]
    assert result["count"] == 65 and result["rate_hz"] == pytest.approx(13.0)
    assert result["wall_duration_s"] == pytest.approx(5.0)
    assert elapsed == pytest.approx(7.7)


def test_image_probe_filters_callback_delivered_just_after_window(monkeypatch, capsys):
    frame = "camera_color_optical_frame"
    schedule = [(0.1, frame)]
    schedule.extend((0.2 + index * 0.098, frame) for index in range(50))
    schedule.append((5.1005, frame))

    rc, result, elapsed = run_fake_image_probe(
        monkeypatch, capsys, schedule, "stationary_image_callback_after_window",
        spin_overshoot_s=0.001,
    )

    assert rc == 0 and result["valid"] is True
    assert result["count"] == 50 and result["rate_hz"] == pytest.approx(10.0)
    assert result["outside_before_count"] == 0
    assert result["outside_after_count"] == 1
    assert result["trailing_gap_s"] == pytest.approx(0.098)
    assert elapsed == pytest.approx(5.1005)


def test_odometry_probe_ignores_motion_callback_delivered_after_window(monkeypatch, capsys):
    probe = load_module(RATE_PROBE, "stationary_odometry_after_window")

    def odometry(moving):
        vector = lambda x=0.0: types.SimpleNamespace(x=x, y=0.0, z=0.0)
        return types.SimpleNamespace(
            header=types.SimpleNamespace(frame_id="camera_init"),
            pose=types.SimpleNamespace(pose=types.SimpleNamespace(
                position=vector(10.0 if moving else 0.0),
                orientation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
            )),
            twist=types.SimpleNamespace(twist=types.SimpleNamespace(
                linear=vector(10.0 if moving else 0.0), angular=vector(),
            )),
        )

    schedule = [(0.1, False)]
    schedule.extend((0.2 + index * 0.098, False) for index in range(50))
    schedule.append((5.1005, True))
    clock = install_fake_probe_runtime(
        probe, monkeypatch, schedule, odometry, spin_overshoot_s=0.001,
    )
    rc = probe.main([
        "--topic", "/Odometry", "--type", "nav_msgs/msg/Odometry",
        "--duration", "5", "--min-count", "2", "--min-rate", "10",
        "--expected-frame", "camera_init", "--topic-ready-timeout", "10",
        "--max-linear-speed", "0.1", "--max-angular-speed", "0.1",
        "--max-position-drift", "0.1", "--max-yaw-drift", "0.1",
    ])
    result = json.loads(capsys.readouterr().out)

    assert rc == 0 and result["valid"] is True
    assert result["outside_after_count"] == 1
    assert result["stationary"]["sample_count"] == 50
    assert result["stationary"]["valid"] is True
    assert clock.now == pytest.approx(5.1005)


def test_image_probe_rejects_terminal_stall_after_readiness(monkeypatch, capsys):
    schedule = [(2.7, "camera_color_optical_frame")]
    schedule.extend(
        (2.7 + (index + 1) / 13.0, "camera_color_optical_frame")
        for index in range(13)
    )

    rc, result, elapsed = run_fake_image_probe(
        monkeypatch, capsys, schedule, "stationary_image_ready_terminal_stall"
    )

    assert rc == 1 and result["valid"] is False
    assert "continuity" in result["failed_constraints"]
    assert elapsed == pytest.approx(7.7)


def test_image_probe_times_out_when_expected_frame_never_appears(monkeypatch, capsys):
    schedule = [(0.5 + index * 0.5, "wrong_frame") for index in range(20)]

    rc, result, elapsed = run_fake_image_probe(
        monkeypatch, capsys, schedule, "stationary_image_ready_timeout"
    )

    assert rc == 1 and result["valid"] is False
    assert result["failed_constraints"] == ["readiness"]
    assert result["readiness_observed_frames"] == ["wrong_frame"]
    assert elapsed == pytest.approx(10.0)


def run_fake_fast_cloud_probe(monkeypatch, capsys, schedule, module_name):
    probe = load_module(RATE_PROBE, module_name)
    clock = install_fake_probe_runtime(
        probe, monkeypatch, schedule,
        lambda frame: types.SimpleNamespace(
            header=types.SimpleNamespace(frame_id=frame)
        ),
    )
    rc = probe.main([
        "--topic", "/cloud_registered",
        "--type", "sensor_msgs/msg/PointCloud2", "--duration", "5",
        "--min-count", "2", "--min-rate", "5",
        "--expected-frame", "camera_init", "--reliability", "reliable",
        "--topic-ready-timeout", "10",
    ])
    return rc, json.loads(capsys.readouterr().out), clock.now


def test_fast_probe_excludes_delayed_discovery_from_full_window(monkeypatch, capsys):
    schedule = [(1.4, "camera_init")]
    schedule.extend(
        (1.4 + (index + 1) / 10.0, "camera_init")
        for index in range(50)
    )

    rc, result, elapsed = run_fake_fast_cloud_probe(
        monkeypatch, capsys, schedule, "stationary_fast_ready_delayed",
    )

    assert rc == 0 and result["valid"] is True
    assert result["readiness_duration_s"] == pytest.approx(1.4)
    assert result["count"] == 50 and result["rate_hz"] == pytest.approx(10.0)
    assert result["wall_duration_s"] == pytest.approx(5.0)
    assert elapsed == pytest.approx(6.4)


def test_fast_probe_wrong_frame_never_becomes_ready(monkeypatch, capsys):
    schedule = [(0.5 + index * 0.5, "wrong_frame") for index in range(20)]

    rc, result, elapsed = run_fake_fast_cloud_probe(
        monkeypatch, capsys, schedule, "stationary_fast_ready_wrong_frame",
    )

    assert rc == 1 and result["valid"] is False
    assert result["failed_constraints"] == ["readiness"]
    assert result["readiness_observed_frames"] == ["wrong_frame"]
    assert elapsed == pytest.approx(10.0)


def test_fast_probe_without_messages_times_out(monkeypatch, capsys):
    rc, result, elapsed = run_fake_fast_cloud_probe(
        monkeypatch, capsys, [], "stationary_fast_ready_timeout",
    )

    assert rc == 1 and result["valid"] is False
    assert result["failed_constraints"] == ["readiness"]
    assert result["readiness_observed_frames"] == []
    assert elapsed == pytest.approx(10.0)


@pytest.mark.parametrize("value", ("0", "nan", "inf"))
def test_image_probe_requires_positive_finite_readiness_timeout(value):
    probe = load_module(RATE_PROBE, "stationary_image_ready_limit_" + value)
    with pytest.raises(SystemExit, match="readiness timeout"):
        probe.main([
            "--topic", "/camera/color/image_raw",
            "--type", "sensor_msgs/msg/Image", "--duration", "5",
            "--min-rate", "10", "--topic-ready-timeout", value,
        ])


def run_fake_tf_probe(
    monkeypatch, capsys, schedule, module_name,
    duration=5, min_count=2, min_rate=5,
    parent="camera_init", child="body",
    spin_overshoot_s=0.0,
):
    probe = load_module(RATE_PROBE, module_name)
    def tf_message(edges):
        return types.SimpleNamespace(transforms=[
            types.SimpleNamespace(
                header=types.SimpleNamespace(frame_id=edge_parent),
                child_frame_id=edge_child,
            )
            for edge_parent, edge_child in edges
        ])

    clock = install_fake_probe_runtime(
        probe, monkeypatch, schedule, tf_message, spin_overshoot_s
    )

    rc = probe.main([
        "--topic", "/tf", "--type", "tf2_msgs/msg/TFMessage",
        "--duration", str(duration), "--min-count", str(min_count),
        "--min-rate", str(min_rate),
        "--reliability", "reliable", "--durability", "volatile",
        "--tf-edge-parent", parent, "--tf-edge-child", child,
        "--tf-edge-ready-timeout", "10",
    ])
    return rc, json.loads(capsys.readouterr().out), clock.now


def test_tf_edge_probe_excludes_dds_discovery_from_fresh_observation_window(monkeypatch, capsys):
    target = [("camera_init", "body")]
    schedule = [
        (0.5, [("wrong", "edge")]),
        (1.0, target * 2),
        (2.0, target),
    ]
    schedule.extend((2.1 + index * 0.1, target) for index in range(50))

    rc, result, elapsed = run_fake_tf_probe(
        monkeypatch, capsys, schedule, "stationary_tf_edge_ready_delayed"
    )

    assert rc == 0 and result["valid"] is True
    assert result["readiness_duration_s"] == pytest.approx(2.0)
    assert result["wall_duration_s"] == pytest.approx(5.0)
    assert result["leading_gap_s"] == pytest.approx(0.1)
    assert result["trailing_gap_s"] == pytest.approx(0.0)
    assert elapsed == pytest.approx(7.0)


def test_tf_edge_probe_rejects_terminal_stall_after_readiness(monkeypatch, capsys):
    target = [("camera_init", "body")]
    schedule = [(2.0, target)]
    schedule.extend((2.1 + index * 0.1, target) for index in range(10))

    rc, result, elapsed = run_fake_tf_probe(
        monkeypatch, capsys, schedule, "stationary_tf_edge_terminal_stall"
    )

    assert rc == 1 and result["valid"] is False
    assert "continuity" in result["failed_constraints"]
    assert result["trailing_gap_s"] == pytest.approx(4.0)
    assert elapsed == pytest.approx(7.0)


def test_tf_edge_probe_ignores_malformed_callback_after_window(monkeypatch, capsys):
    target = [("camera_init", "body")]
    schedule = [(0.1, target)]
    schedule.extend((0.2 + index * 0.2, target) for index in range(25))
    schedule.append((5.1005, [("", "body")]))

    rc, result, elapsed = run_fake_tf_probe(
        monkeypatch, capsys, schedule, "stationary_tf_malformed_after_window",
        spin_overshoot_s=0.001,
    )

    assert rc == 0 and result["valid"] is True
    assert result["count"] == 25 and result["rate_hz"] == pytest.approx(5.0)
    assert result["format_errors"] == []
    assert result["outside_after_count"] == 0
    assert elapsed == pytest.approx(5.1005)

    inside_schedule = [(0.1, target)]
    inside_schedule.extend((0.2 + index * 0.2, target) for index in range(25))
    inside_schedule.insert(10, (2.05, [("", "body")]))
    inside_rc, inside, _ = run_fake_tf_probe(
        monkeypatch, capsys, inside_schedule, "stationary_tf_malformed_inside_window",
    )
    assert inside_rc == 1 and inside["valid"] is False
    assert "format" in inside["failed_constraints"]


def test_tf_edge_probe_times_out_when_exact_edge_never_appears(monkeypatch, capsys):
    schedule = [
        (0.5 + index * 0.5, [("wrong", "edge")])
        for index in range(20)
    ]

    rc, result, elapsed = run_fake_tf_probe(
        monkeypatch, capsys, schedule, "stationary_tf_edge_ready_timeout"
    )

    assert rc == 1 and result["valid"] is False
    assert result["failed_constraints"] == ["readiness"]
    assert result["readiness_observed_edges"] == [["wrong", "edge"]]
    assert elapsed == pytest.approx(10.0)


@pytest.mark.parametrize(
    ("option", "value"),
    (
        ("--duration", "inf"),
        ("--min-rate", "nan"),
        ("--tf-edge-ready-timeout", "inf"),
    ),
)
def test_tf_edge_probe_rejects_nonfinite_window_limits(option, value):
    probe = load_module(RATE_PROBE, "stationary_tf_edge_nonfinite_" + option[2:])
    arguments = [
        "--topic", "/tf", "--type", "tf2_msgs/msg/TFMessage",
        "--duration", "5", "--min-count", "2", "--min-rate", "5",
        "--tf-edge-parent", "camera_init", "--tf-edge-child", "body",
        "--tf-edge-ready-timeout", "10",
    ]
    arguments[arguments.index(option) + 1] = value

    with pytest.raises(SystemExit, match="finite"):
        probe.main(arguments)


def test_static_tf_edge_probe_keeps_single_transient_local_sample(monkeypatch, capsys):
    rc, result, elapsed = run_fake_tf_probe(
        monkeypatch,
        capsys,
        [(0.1, [("camera_link", "camera_depth_frame")])],
        "stationary_static_tf_single_sample",
        duration=1,
        min_count=1,
        min_rate=0,
        parent="camera_link",
        child="camera_depth_frame",
    )

    assert rc == 0 and result["valid"] is True
    assert result["count"] == 1
    assert elapsed == pytest.approx(1.0)


def test_d435_identity_gate_compares_every_supplied_field():
    gate = load_module(NODE_GATE, "stationary_capture_d435_gate")
    expected = {
        "vid": "8086",
        "pid": "0b3a",
        "sdk_serial": "000000000001",
        "asic_serial": "000000000002",
        "firmware": "05.15.01.55",
        "usb_path": "9-9-9",
        "depth_profile": "424,240,15",
        "color_profile": "424,240,15",
        "global_time_enabled": True,
    }

    assert gate.validate_d435_identity(dict(expected), expected) == expected
    for key in expected:
        observed = dict(expected)
        observed[key] = False if expected[key] is True else "wrong"
        with pytest.raises(gate.GateError, match=key):
            gate.validate_d435_identity(observed, expected)


def test_jetson_rs_enumerate_evidence_supports_both_424x240_15_profiles():
    evidence = RS_ENUMERATE_424.read_text(encoding="utf-8")
    assert re.search(r"(?m)^\s*Depth\s+424x240\s+@ 15Hz\s+Z16\s*$", evidence)
    assert re.search(r"(?m)^\s*Color\s+424x240\s+@ 15Hz\s+RGB8\s*$", evidence)


def make_sqlite_bag(tmp_path):
    bag = tmp_path / "bag"
    bag.mkdir()
    database = bag / "bag_0.db3"
    connection = sqlite3.connect(database)
    connection.execute("CREATE TABLE evidence (value TEXT)")
    connection.commit()
    connection.close()
    (bag / "metadata.yaml").write_text(
        """rosbag2_bagfile_information:
  relative_file_paths:
    - bag_0.db3
""",
        encoding="utf-8",
    )
    return bag


def test_bag_integrity_binds_safe_metadata_and_sqlite(tmp_path):
    gate = load_module(NODE_GATE, "stationary_capture_bag_gate")
    bag = make_sqlite_bag(tmp_path)

    result = gate.validate_bag_integrity(bag)

    assert result["metadata_verified"] is True
    assert result["relative_file_paths"] == ["bag_0.db3"]
    assert result["files"][0]["integrity_check"] == "ok"
    assert len(result["files"][0]["sha256"]) == 64


def test_bag_integrity_rejects_traversal_and_extra_fragment(tmp_path):
    gate = load_module(NODE_GATE, "stationary_capture_bag_gate_fail")
    bag = make_sqlite_bag(tmp_path)
    (bag / "extra.db3").write_bytes((bag / "bag_0.db3").read_bytes())
    with pytest.raises(gate.GateError, match="extra"):
        gate.validate_bag_integrity(bag)

    (bag / "extra.db3").unlink()
    (bag / "metadata.yaml").write_text(
        """rosbag2_bagfile_information:
  relative_file_paths:
    - ../bag_0.db3
""",
        encoding="utf-8",
    )
    with pytest.raises(gate.GateError, match="traversal"):
        gate.validate_bag_integrity(bag)


def make_raw_livox_bag(tmp_path, lidar_timestamps=None, imu_timestamps=None):
    lidar_timestamps = lidar_timestamps or [index * 100_000_000 for index in range(61)]
    imu_timestamps = imu_timestamps or [index * 5_000_000 for index in range(1201)]
    bag = tmp_path / "raw-livox"
    bag.mkdir()
    database = bag / "raw-livox_0.db3"
    connection = sqlite3.connect(database)
    connection.executescript(
        """
        CREATE TABLE topics(
          id INTEGER PRIMARY KEY, name TEXT NOT NULL, type TEXT NOT NULL,
          serialization_format TEXT NOT NULL, offered_qos_profiles TEXT NOT NULL
        );
        CREATE TABLE messages(
          id INTEGER PRIMARY KEY, topic_id INTEGER NOT NULL,
          timestamp INTEGER NOT NULL, data BLOB NOT NULL
        );
        """
    )
    topics = (
        (1, "/livox/lidar", "livox_ros_driver2/msg/CustomMsg", "cdr", "reliable"),
        (2, "/livox/imu", "sensor_msgs/msg/Imu", "cdr", "reliable"),
    )
    connection.executemany("INSERT INTO topics VALUES(?,?,?,?,?)", topics)
    message_id = 1
    for topic_id, timestamps in ((1, lidar_timestamps), (2, imu_timestamps)):
        for timestamp in timestamps:
            connection.execute(
                "INSERT INTO messages VALUES(?,?,?,?)",
                (message_id, topic_id, timestamp, b"livox_frame"),
            )
            message_id += 1
    connection.commit()
    connection.close()
    total = len(lidar_timestamps) + len(imu_timestamps)
    (bag / "metadata.yaml").write_text(
        f"""rosbag2_bagfile_information:
  relative_file_paths:
    - raw-livox_0.db3
  message_count: {total}
  topics_with_message_count:
    - topic_metadata:
        name: /livox/lidar
        type: livox_ros_driver2/msg/CustomMsg
      message_count: {len(lidar_timestamps)}
    - topic_metadata:
        name: /livox/imu
        type: sensor_msgs/msg/Imu
      message_count: {len(imu_timestamps)}
""",
        encoding="utf-8",
    )
    return bag


def livox_raw_rate_specifications():
    return [
        {"name": "/livox/lidar", "type": "livox_ros_driver2/msg/CustomMsg",
         "frame": "livox_frame", "min_rate_hz": 5.0},
        {"name": "/livox/imu", "type": "sensor_msgs/msg/Imu",
         "frame": "livox_frame", "min_rate_hz": 20.0},
    ]


def test_raw_livox_bag_gate_uses_sqlite_timing_and_offline_frame_coverage(tmp_path):
    gate = load_module(NODE_GATE, "stationary_capture_raw_livox_gate")
    bag = make_raw_livox_bag(tmp_path)

    result = gate.validate_raw_bag_rates(
        bag, livox_raw_rate_specifications(), minimum_duration_s=5.0,
        window_start_ns=0, window_end_ns=6_000_000_000,
        frame_extractor=lambda payload, _message_type: payload.decode("ascii"),
    )

    assert result["valid"] is True
    assert result["integrity"]["metadata_verified"] is True
    lidar = result["topics"]["/livox/lidar"]
    assert lidar["count"] == 61
    assert lidar["bag_count"] == 61
    assert lidar["duration_s"] == 6.0
    assert lidar["window_duration_s"] == 6.0
    assert lidar["rate_hz"] == pytest.approx(61 / 6)
    assert lidar["max_gap_s"] == pytest.approx(0.1)
    assert lidar["frame"] == "livox_frame"
    assert lidar["type"] == "livox_ros_driver2/msg/CustomMsg"
    assert result["topics"]["/livox/imu"]["count"] == 1201
    assert result["topics"]["/livox/imu"]["rate_hz"] == pytest.approx(1201 / 6)
    assert result["topics"]["/livox/lidar"]["leading_gap_s"] == 0.0
    assert result["topics"]["/livox/lidar"]["trailing_gap_s"] == 0.0


def test_raw_bag_default_frame_extractor_deserializes_the_recorded_type(monkeypatch):
    gate = load_module(NODE_GATE, "stationary_capture_raw_frame_deserializer")
    observed = {}
    serialization = types.ModuleType("rclpy.serialization")
    serialization.deserialize_message = lambda payload, message_class: (
        observed.update(payload=payload, message_class=message_class)
        or types.SimpleNamespace(header=types.SimpleNamespace(frame_id="livox_frame"))
    )
    utilities = types.ModuleType("rosidl_runtime_py.utilities")
    utilities.get_message = lambda message_type: "class:" + message_type
    monkeypatch.setitem(sys.modules, "rclpy", types.ModuleType("rclpy"))
    monkeypatch.setitem(sys.modules, "rclpy.serialization", serialization)
    monkeypatch.setitem(sys.modules, "rosidl_runtime_py", types.ModuleType("rosidl_runtime_py"))
    monkeypatch.setitem(sys.modules, "rosidl_runtime_py.utilities", utilities)

    frame = gate._deserialize_header_frame(
        b"serialized", "livox_ros_driver2/msg/CustomMsg",
    )

    assert frame == "livox_frame"
    assert observed == {
        "payload": b"serialized",
        "message_class": "class:livox_ros_driver2/msg/CustomMsg",
    }


def test_raw_livox_bag_gate_allows_extra_topics_only_for_full_bag(tmp_path):
    gate = load_module(NODE_GATE, "stationary_capture_full_bag_livox_gate")
    bag = make_raw_livox_bag(tmp_path)
    connection = sqlite3.connect(bag / "raw-livox_0.db3")
    connection.execute(
        "INSERT INTO topics VALUES(?,?,?,?,?)",
        (3, "/Odometry", "nav_msgs/msg/Odometry", "cdr", "reliable"),
    )
    connection.execute(
        "INSERT INTO messages VALUES(?,?,?,?)",
        (1263, 3, 1_000_000_000, b"camera_init"),
    )
    connection.commit()
    connection.close()
    metadata = (bag / "metadata.yaml").read_text(encoding="utf-8")
    metadata = metadata.replace("message_count: 1262", "message_count: 1263", 1)
    metadata += """    - topic_metadata:
        name: /Odometry
        type: nav_msgs/msg/Odometry
      message_count: 1
"""
    (bag / "metadata.yaml").write_text(metadata, encoding="utf-8")

    with pytest.raises(gate.GateError, match="unexpected topic"):
        gate.validate_raw_bag_rates(
            bag, livox_raw_rate_specifications(), minimum_duration_s=5.0,
            window_start_ns=0, window_end_ns=6_000_000_000,
            frame_extractor=lambda payload, _message_type: payload.decode("ascii"),
        )
    result = gate.validate_raw_bag_rates(
        bag, livox_raw_rate_specifications(), minimum_duration_s=5.0,
        window_start_ns=0, window_end_ns=6_000_000_000,
        frame_extractor=lambda payload, _message_type: payload.decode("ascii"),
        allow_extra_topics=True,
    )
    assert result["valid"] is True
    assert set(result["topics"]) == {"/livox/lidar", "/livox/imu"}


def test_raw_livox_bag_gate_rejects_nonfinite_constraints(tmp_path):
    gate = load_module(NODE_GATE, "stationary_capture_raw_livox_nonfinite")
    bag = make_raw_livox_bag(tmp_path)
    specifications = livox_raw_rate_specifications()
    specifications[0]["min_rate_hz"] = float("nan")
    with pytest.raises(gate.GateError, match="constraints"):
        gate.validate_raw_bag_rates(bag, specifications, 5.0, 0, 6_000_000_000)
    with pytest.raises(gate.GateError, match="duration"):
        gate.validate_raw_bag_rates(
            bag, livox_raw_rate_specifications(), float("inf"), 0, 6_000_000_000,
        )


def test_raw_livox_bag_gate_rejects_terminal_stall_against_window_end(tmp_path):
    gate = load_module(NODE_GATE, "stationary_capture_raw_livox_terminal_stall")
    bag = make_raw_livox_bag(tmp_path)
    with pytest.raises(gate.GateError, match="trailing gap"):
        gate.validate_raw_bag_rates(
            bag, livox_raw_rate_specifications(), minimum_duration_s=5.0,
            window_start_ns=0, window_end_ns=9_000_000_000,
            frame_extractor=lambda payload, _message_type: payload.decode("ascii"),
        )


def test_raw_livox_bag_gate_accepts_samples_inside_exact_minimum_window(tmp_path):
    gate = load_module(NODE_GATE, "stationary_capture_raw_livox_exact_window")
    lidar = [index * 100_000_000 for index in range(1, 50)]
    bag = make_raw_livox_bag(tmp_path, lidar_timestamps=lidar)
    result = gate.validate_raw_bag_rates(
        bag, livox_raw_rate_specifications(), minimum_duration_s=5.0,
        window_start_ns=0, window_end_ns=5_000_000_000,
        frame_extractor=lambda payload, _message_type: payload.decode("ascii"),
    )
    assert result["topics"]["/livox/lidar"]["duration_s"] == pytest.approx(4.8)
    assert result["topics"]["/livox/lidar"]["leading_gap_s"] == pytest.approx(0.1)
    assert result["topics"]["/livox/lidar"]["trailing_gap_s"] == pytest.approx(0.1)


def test_raw_livox_bag_gate_rejects_short_observation_window(tmp_path):
    gate = load_module(NODE_GATE, "stationary_capture_raw_livox_short_window")
    bag = make_raw_livox_bag(tmp_path)
    with pytest.raises(gate.GateError, match="window duration"):
        gate.validate_raw_bag_rates(
            bag, livox_raw_rate_specifications(), minimum_duration_s=5.0,
            window_start_ns=0, window_end_ns=4_000_000_000,
            frame_extractor=lambda payload, _message_type: payload.decode("ascii"),
        )


@pytest.mark.parametrize(
    ("mutation", "error"),
    [
        ("low-rate", "rate"),
        ("short-duration", "trailing gap"),
        ("large-gap", "maximum gap"),
        ("time-regression", "regression"),
        ("wrong-type", "type mismatch"),
        ("wrong-serialization", "serialization format"),
        ("wrong-frame", "frame"),
        ("metadata-count", "metadata"),
    ],
)
def test_raw_livox_bag_gate_fails_closed(tmp_path, mutation, error):
    gate = load_module(NODE_GATE, "stationary_capture_raw_livox_gate_" + mutation)
    lidar = [index * 100_000_000 for index in range(61)]
    if mutation == "low-rate":
        lidar = [index * 300_000_000 for index in range(21)]
    elif mutation == "short-duration":
        lidar = [index * 100_000_000 for index in range(41)]
    elif mutation == "large-gap":
        lidar = [index * 100_000_000 for index in range(30)]
        lidar += [4_000_000_000 + index * 100_000_000 for index in range(21)]
    elif mutation == "time-regression":
        lidar[30] = lidar[29] - 1
    bag = make_raw_livox_bag(tmp_path, lidar_timestamps=lidar)
    if mutation in {"wrong-type", "wrong-serialization"}:
        connection = sqlite3.connect(bag / "raw-livox_0.db3")
        if mutation == "wrong-type":
            connection.execute(
                "UPDATE topics SET type=? WHERE name=?",
                ("sensor_msgs/msg/PointCloud2", "/livox/lidar"),
            )
        else:
            connection.execute(
                "UPDATE topics SET serialization_format=? WHERE name=?",
                ("not-cdr", "/livox/lidar"),
            )
        connection.commit()
        connection.close()
    elif mutation == "wrong-frame":
        connection = sqlite3.connect(bag / "raw-livox_0.db3")
        connection.execute("UPDATE messages SET data=? WHERE id=10", (b"wrong",))
        connection.commit()
        connection.close()
    elif mutation == "metadata-count":
        metadata = (bag / "metadata.yaml").read_text(encoding="utf-8")
        (bag / "metadata.yaml").write_text(
            metadata.replace("message_count: 1262", "message_count: 1263", 1),
            encoding="utf-8",
        )

    with pytest.raises(gate.GateError, match=error):
        gate.validate_raw_bag_rates(
            bag, livox_raw_rate_specifications(), minimum_duration_s=5.0,
            window_start_ns=0, window_end_ns=6_000_000_000,
            frame_extractor=lambda payload, _message_type: payload.decode("ascii"),
        )


def partial_validator_result():
    categories = {
        "missing": [],
        "stale": [],
        "time_regressions": [],
        "frame_check_errors": [],
        "type_mismatches": [],
        "qos_mismatches": [],
        "duration_constraints": [],
        "provenance_constraints": [],
        "recorder_time_regressions": [],
        "clock_skew": [],
    }
    return {
        "valid": False,
        "frames": ["tf_static"],
        **categories,
        "topics": {
            "fast_lio_odom": {"valid": True},
            "cloud_registered": {"valid": True},
            "cloud_registered_body": {"valid": True},
            "tf": {"valid": True},
            "d435_depth": {"valid": True},
            "tf_static": {
                "valid": False,
                "reasons": [
                    "required TF edge group lidar_extrinsic is absent",
                    "required TF edge group d435_extrinsic is absent",
                ],
                "edge_groups": {
                    "lidar_extrinsic": {"valid": False},
                    "d435_extrinsic": {"valid": False},
                },
            },
        },
    }


def test_validator_classification_accepts_only_exact_fusion_incomplete():
    gate = load_module(NODE_GATE, "stationary_capture_validator_gate")

    partial = gate.classify_validator_result(partial_validator_result(), exit_code=1)
    complete = gate.classify_validator_result(
        {"valid": True, "topics": {}, "frames": []}, exit_code=0
    )

    assert partial == {
        "raw_success": True,
        "fusion_complete": False,
        "validator_valid": False,
        "failed_edge_groups": ["d435_extrinsic", "lidar_extrinsic"],
    }
    assert complete["raw_success"] is True
    assert complete["fusion_complete"] is True


def test_validator_classification_rejects_any_non_extrinsic_failure():
    gate = load_module(NODE_GATE, "stationary_capture_validator_gate_fail")
    invalid = partial_validator_result()
    invalid["qos_mismatches"] = ["d435_depth"]

    result = gate.classify_validator_result(invalid, exit_code=1)

    assert result["raw_success"] is False
    assert result["fusion_complete"] is False


def test_validator_classification_rejects_missing_contract_topics():
    gate = load_module(NODE_GATE, "stationary_validator_missing_topics")
    payload = partial_validator_result()
    payload["topics"] = {"tf_static": payload["topics"]["tf_static"]}
    expected = [
        "fast_lio_odom", "cloud_registered", "cloud_registered_body",
        "tf", "tf_static", "d435_depth",
    ]
    result = gate.classify_validator_result(payload, 1, expected)
    assert result["raw_success"] is False


def test_phase_evidence_appends_raw_json_without_overwrite(tmp_path):
    gate = load_module(NODE_GATE, "stationary_capture_phase_gate")
    phases = tmp_path / "phase-status.jsonl"

    gate.append_phase(phases, "initialization", "start", 0, "begin", timestamp="t1")
    gate.append_phase(phases, "initialization", "pass", 0, "ready", timestamp="t2")

    lines = [json.loads(line) for line in phases.read_text(encoding="utf-8").splitlines()]
    assert lines == [
        {"timestamp": "t1", "phase": "initialization", "state": "start", "exit_code": 0, "reason": "begin"},
        {"timestamp": "t2", "phase": "initialization", "state": "pass", "exit_code": 0, "reason": "ready"},
    ]


def test_capture_script_requires_every_safety_input_and_has_usage_fail_before_write(tmp_path):
    assert CAPTURE.is_file(), f"missing production script: {CAPTURE}"
    text = CAPTURE.read_text(encoding="utf-8")
    required = (
        "--foxy-setup", "--livox-setup", "--fast-setup", "--rosbag-setup", "--fast-binary",
        "--fast-params", "--realsense-setup", "--librealsense-lib-dir",
        "--rs-enumerate-devices", "--realsense-source-root",
        "--unitree-setup", "--d435-sdk-serial", "--d435-vid", "--d435-pid",
        "--d435-asic-serial", "--d435-firmware", "--d435-usb-path",
        "--d435-depth-profile", "--d435-color-profile",
        "--d435-global-time-enabled", "--max-linear-speed",
        "--max-angular-speed", "--max-position-drift", "--max-yaw-drift",
        "--fast-reliability",
        "--output-root", "--duration", "--validator", "--contract",
        "--preflight-init-only",
    )
    for value in required:
        assert value in text

    bash = find_bash()
    if bash:
        result = subprocess.run(
            [bash, "--noprofile", "--norc", CAPTURE.as_posix()],
            cwd=ROOT,
            capture_output=True,
            text=True,
            check=False,
        )
        assert result.returncode == 2
        assert "Usage:" in result.stderr
        assert list(tmp_path.iterdir()) == []


def test_capture_script_rejects_invalid_fast_reliability_before_path_or_output_access():
    bash = find_bash()
    if not bash:
        pytest.skip("Bash unavailable")
    arguments = [
        "--foxy-setup", "/missing", "--livox-setup", "/missing",
        "--fast-setup", "/missing", "--rosbag-setup", "/missing", "--fast-binary", "/missing",
        "--fast-params", "/missing", "--realsense-setup", "/missing",
        "--librealsense-lib-dir", "/missing", "--rs-enumerate-devices", "/missing",
        "--realsense-source-root", "/missing",
        "--unitree-setup", "/missing", "--d435-sdk-serial", "sdk",
        "--d435-vid", "8086", "--d435-pid", "0b3a",
        "--d435-asic-serial", "asic", "--d435-firmware", "fw",
        "--d435-usb-path", "2-2", "--d435-depth-profile", "424,240,15",
        "--d435-color-profile", "424,240,15", "--d435-global-time-enabled", "true",
        "--max-linear-speed", "0.1", "--max-angular-speed", "0.1",
        "--max-position-drift", "0.1", "--max-yaw-drift", "0.1",
        "--fast-reliability", "invalid", "--rate-observe-seconds", "5",
        "--livox-lidar-min-rate", "5", "--livox-imu-min-rate", "20",
        "--fast-min-rate", "5", "--d435-min-rate", "10",
        "--d435-tf-parent", "camera_link", "--d435-tf-child", "camera_depth_frame",
        "--output-root", "/missing", "--duration", "20",
        "--validator", "/missing", "--contract", "/missing",
    ]
    result = subprocess.run(
        [bash, "--noprofile", "--norc", to_bash_path(bash, CAPTURE), *arguments],
        capture_output=True, text=True, check=False,
    )
    assert result.returncode == 2
    assert result.stderr.strip() == "Invalid FAST reliability"


@pytest.mark.parametrize(
    ("depth_profile", "color_profile"),
    (
        ("640,480,15", "424,240,15"),
        ("424,240,15", "640,480,15"),
        ("640,480,15", "640,480,15"),
    ),
)
def test_capture_rejects_non_low_load_d435_profiles_before_path_access(
    depth_profile, color_profile,
):
    bash = find_bash()
    if not bash:
        pytest.skip("Bash unavailable")
    arguments = [
        "--foxy-setup", "/missing", "--livox-setup", "/missing",
        "--fast-setup", "/missing", "--rosbag-setup", "/missing", "--fast-binary", "/missing",
        "--fast-params", "/missing", "--realsense-setup", "/missing",
        "--librealsense-lib-dir", "/missing", "--rs-enumerate-devices", "/missing",
        "--realsense-source-root", "/missing", "--unitree-setup", "/missing",
        "--d435-sdk-serial", "sdk", "--d435-vid", "8086", "--d435-pid", "0b3a",
        "--d435-asic-serial", "asic", "--d435-firmware", "fw",
        "--d435-usb-path", "2-2", "--d435-depth-profile", depth_profile,
        "--d435-color-profile", color_profile, "--d435-global-time-enabled", "true",
        "--max-linear-speed", "0.1", "--max-angular-speed", "0.1",
        "--max-position-drift", "0.1", "--max-yaw-drift", "0.1",
        "--fast-reliability", "reliable", "--rate-observe-seconds", "5",
        "--livox-lidar-min-rate", "5", "--livox-imu-min-rate", "20",
        "--fast-min-rate", "5", "--d435-min-rate", "10",
        "--d435-tf-parent", "camera_link", "--d435-tf-child", "camera_depth_frame",
        "--output-root", "/missing", "--duration", "20",
        "--validator", "/missing", "--contract", "/missing",
    ]
    result = subprocess.run(
        [bash, "--noprofile", "--norc", to_bash_path(bash, CAPTURE), *arguments],
        capture_output=True, text=True, check=False,
    )
    assert result.returncode == 2
    assert result.stderr.strip() == "D435 capture profiles must both be 424,240,15"


def test_capture_pins_low_load_profiles_and_preserves_alignment_calibration_topics():
    text = CAPTURE.read_text(encoding="utf-8")
    assert 'D435_CAPTURE_PROFILE="424,240,15"' in text
    launch = text[
        text.index('start_ros_process "d435"'):
        text.index('REALSENSE_RUNTIME_STARTED=true')
    ]
    assert '"depth_module.profile:=${D435_DEPTH_PROFILE}"' in launch
    assert '"rgb_camera.profile:=${D435_COLOR_PROFILE}"' in launch
    assert "align_depth.enable:=true" in launch
    for topic in (
        "/camera/aligned_depth_to_color/image_raw",
        "/camera/depth/camera_info",
        "/camera/color/camera_info",
    ):
        assert topic in text

    manifest = extract_shell_function(text, "write_final_manifest")
    assert '"d435_profiles"' in manifest
    assert "d435-params.json" in manifest
    assert 'observed["depth_profile"]' in manifest
    assert 'observed["color_profile"]' in manifest


def test_preflight_assigns_private_run_before_source_and_cannot_launch():
    assert CAPTURE.is_file(), f"missing production script: {CAPTURE}"
    text = CAPTURE.read_text(encoding="utf-8")
    assignment = text.index('RUN_TMP="$(mktemp')
    source_call = text.index("controlled_source_preflight", assignment)
    preflight_branch = text.index('if test "${PREFLIGHT_ONLY}" = true')
    first_launch = text.index("start_ros_process", preflight_branch)

    assert assignment < source_call < preflight_branch < first_launch
    assert "ros2 " not in text[source_call:preflight_branch]
    assert "livox_ros_driver2_node" not in text[:first_launch]
    assert "fastlio_mapping" not in text[:first_launch]
    assert "realsense2_camera_node" not in text[:first_launch]
    assert "ros2 bag record" not in text[:first_launch]
    assert 'source "${FOXY_SETUP}"' in text
    assert 'source "${LIVOX_SETUP}"' in text
    assert 'source "${FAST_SETUP}"' in text
    assert 'source "${REALSENSE_SETUP}"' in text
    assert 'source "${UNITREE_SETUP}"' in text
    assert "/install/setup.bash" not in text


def test_controlled_source_preflight_runs_with_empty_environment_in_order(tmp_path):
    assert CAPTURE.is_file(), f"missing production script: {CAPTURE}"
    bash = find_bash()
    if not bash:
        pytest.skip("Bash unavailable")
    text = CAPTURE.read_text(encoding="utf-8")
    function = extract_shell_function(text, "controlled_source_preflight")
    trace = tmp_path / "source-trace.txt"
    setups = []
    for label in ("foxy", "livox", "fast", "realsense", "unitree"):
        setup = tmp_path / (label + ".bash")
        setup.write_text(
            'test "${CAPTURE_ASSIGNED:-}" = 1\n'
            'test -z "${INHERITED_SENTINEL:-}"\n'
            'printf "%s\\n" "' + label + '" >> "${SOURCE_TRACE}"\n',
            encoding="utf-8",
        )
        setups.append(setup.as_posix())
    private_home = tmp_path / "private-home"
    private_home.mkdir()
    evidence = tmp_path / "source-environment.txt"
    shell = f"""set -euo pipefail
{function}
FOXY_SETUP={setups[0]!r}
LIVOX_SETUP={setups[1]!r}
FAST_SETUP={setups[2]!r}
REALSENSE_SETUP={setups[3]!r}
UNITREE_SETUP={setups[4]!r}
PRIVATE_HOME={private_home.as_posix()!r}
SOURCE_TRACE={trace.as_posix()!r}
INHERITED_SENTINEL=must-not-leak
controlled_source_preflight {evidence.as_posix()!r}
"""
    result = subprocess.run(
        [bash, "--noprofile", "--norc", "-c", shell],
        cwd=ROOT,
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 0, result.stderr
    assert trace.read_text(encoding="utf-8").splitlines() == [
        "foxy", "livox", "fast", "realsense", "unitree"
    ]
    assert "CAPTURE_ASSIGNED=1" in evidence.read_text(encoding="utf-8")


def test_preflight_mode_runs_real_state_machine_without_launching(tmp_path):
    bash = find_bash()
    if not bash:
        pytest.skip("Bash unavailable")
    python_check = subprocess.run(
        [bash, "--noprofile", "--norc", "-c", "test -x /usr/bin/python3"],
        check=False,
    )
    if python_check.returncode != 0:
        pytest.skip("production /usr/bin/python3 unavailable in this Bash runtime")
    system_extensions = list(Path("/opt/ros/foxy/lib/python3.8/site-packages/rosbag2_transport").glob(
        "_rosbag2_transport_py*.so"
    ))
    system_transport = Path("/opt/ros/foxy/lib/librosbag2_transport.so")
    if len(system_extensions) != 1 or not system_transport.is_file():
        pytest.skip("Foxy rosbag2 runtime unavailable")
    setup_paths = []
    for label in ("foxy", "livox", "fast", "realsense", "unitree"):
        directory = tmp_path / label
        directory.mkdir()
        setup = directory / ("local_setup.bash" if label in {"livox", "fast"} else "setup.bash")
        setup.write_text(f'printf "%s\\n" {label!r} >> "${{SOURCE_TRACE}}"\n', encoding="utf-8")
        setup_paths.append(setup)
    rosbag_artifact = tmp_path / "rosbag-private"
    rosbag_prefix = rosbag_artifact / "install"
    rosbag_python = rosbag_prefix / "lib/python3.8/site-packages/rosbag2_transport"
    rosbag_python.mkdir(parents=True)
    (rosbag_prefix / "lib").mkdir(exist_ok=True)
    shutil.copy2(system_extensions[0], rosbag_python / system_extensions[0].name)
    shutil.copy2(system_transport, rosbag_prefix / "lib/librosbag2_transport.so")
    package_share = rosbag_prefix / "share/rosbag2_transport"
    package_share.mkdir(parents=True)
    (package_share / "package.xml").write_text(
        "<package><name>rosbag2_transport</name><version>0.3.11</version></package>\n",
        encoding="utf-8",
    )
    resource = rosbag_prefix / "share/ament_index/resource_index/packages/rosbag2_transport"
    resource.parent.mkdir(parents=True)
    resource.write_text("", encoding="utf-8")
    rosbag_setup = rosbag_prefix / "local_setup.bash"
    rosbag_setup.write_text(
        f'export AMENT_PREFIX_PATH={rosbag_prefix.as_posix()!r}${{AMENT_PREFIX_PATH:+:${{AMENT_PREFIX_PATH}}}}\n'
        f'export PYTHONPATH={(rosbag_prefix / "lib/python3.8/site-packages").as_posix()!r}${{PYTHONPATH:+:${{PYTHONPATH}}}}\n'
        f'export LD_LIBRARY_PATH={(rosbag_prefix / "lib").as_posix()!r}${{LD_LIBRARY_PATH:+:${{LD_LIBRARY_PATH}}}}\n',
        encoding="utf-8",
    )
    rosbag_module = rosbag_python / system_extensions[0].name
    rosbag_transport = rosbag_prefix / "lib/librosbag2_transport.so"
    rosbag_builder = ROOT / "scripts/3d_nav/build_rosbag2_capture_staging.sh"
    digest = lambda path: hashlib.sha256(path.read_bytes()).hexdigest()
    (rosbag_artifact / "manifest.txt").write_text("\n".join((
        "status=success",
        "upstream_commit=77f5a51b4d5cd70ea6a78d53cffe964e3b9afaf7",
        "patch_sha256=561807cf455c71b45e8ed03fcb6d41be65a0186f8a9306cdda079f9ff82d5bcc",
        f"builder_sha256={digest(rosbag_builder)}",
        f"install_setup={rosbag_setup}",
        f"install_setup_sha256={digest(rosbag_setup)}",
        f"transport_library={rosbag_transport}",
        f"transport_library_sha256={digest(rosbag_transport)}",
        f"python_extension={rosbag_module}",
        f"python_extension_sha256={digest(rosbag_module)}",
    )) + "\n", encoding="utf-8")
    regular_files = {}
    for name in ("fast-binary", "fast-params", "rs-enumerate", "validator", "contract"):
        path = tmp_path / name
        path.write_text("{}\n", encoding="utf-8")
        regular_files[name] = path
    librealsense = tmp_path / "librealsense"
    librealsense.mkdir()
    realsense_source = tmp_path / "realsense-source"
    realsense_camera = realsense_source / "realsense2_camera"
    (realsense_camera / "include").mkdir(parents=True)
    (realsense_camera / "src").mkdir()
    (realsense_camera / "package.xml").write_text(
        "<package><name>realsense2_camera</name><version>4.0.1</version></package>\n",
        encoding="utf-8",
    )
    (realsense_camera / "include" / "constants.h").write_text(
        "#define REALSENSE_ROS_VERSION_STR \"4.1.0\"\n", encoding="utf-8"
    )
    (realsense_camera / "src" / "ros_utils.cpp").write_text(
        'mapping["Align (SSE3)"] = "Align Depth";\n', encoding="utf-8"
    )
    subprocess.run(["git", "init", "-q", realsense_source], check=True)
    subprocess.run(["git", "-C", realsense_source, "add", "."], check=True)
    subprocess.run([
        "git", "-C", realsense_source, "-c", "user.name=Capture Test",
        "-c", "user.email=capture@example.invalid", "commit", "-qm", "fixture",
    ], check=True)
    subprocess.run(["git", "-C", realsense_source, "tag", "4.0.1"], check=True)
    output = tmp_path / "output"
    output.mkdir()
    os.chmod(output, 0o700)

    values = [
        "--foxy-setup", setup_paths[0], "--livox-setup", setup_paths[1],
        "--fast-setup", setup_paths[2], "--rosbag-setup", rosbag_setup,
        "--fast-binary", regular_files["fast-binary"],
        "--fast-params", regular_files["fast-params"], "--realsense-setup", setup_paths[3],
        "--librealsense-lib-dir", librealsense, "--rs-enumerate-devices", regular_files["rs-enumerate"],
        "--realsense-source-root", realsense_source,
        "--unitree-setup", setup_paths[4], "--d435-sdk-serial", "sdk",
        "--d435-vid", "8086", "--d435-pid", "0b3a", "--d435-asic-serial", "asic",
        "--d435-firmware", "fw", "--d435-usb-path", "2-2", "--d435-depth-profile", "424,240,15",
        "--d435-color-profile", "424,240,15", "--d435-global-time-enabled", "true",
        "--max-linear-speed", "0.1", "--max-angular-speed", "0.1",
        "--max-position-drift", "0.1", "--max-yaw-drift", "0.1",
        "--fast-reliability", "reliable",
        "--rate-observe-seconds", "1", "--livox-lidar-min-rate", "1",
        "--livox-imu-min-rate", "1", "--fast-min-rate", "1", "--d435-min-rate", "1",
        "--d435-tf-parent", "camera_link", "--d435-tf-child", "camera_depth_frame",
        "--output-root", output, "--duration", "20", "--validator", regular_files["validator"],
        "--contract", regular_files["contract"], "--preflight-init-only",
    ]
    command = [bash, "--noprofile", "--norc", to_bash_path(bash, CAPTURE)]
    command.extend(to_bash_path(bash, value) if isinstance(value, Path) else value for value in values)
    result = subprocess.run(command, cwd=ROOT, capture_output=True, text=True, check=False)
    assert result.returncode == 0, result.stderr
    run_root = Path(result.stdout.strip())
    if os.name == "nt":
        translated = subprocess.run(
            [bash, "--noprofile", "--norc", "-c", 'cygpath -w "$1"', "_", result.stdout.strip()],
            capture_output=True, text=True, check=True,
        ).stdout.strip()
        run_root = Path(translated)
    manifest = json.loads((run_root / "manifest.json").read_text(encoding="utf-8"))
    assert manifest["preflight_only"] is True
    assert manifest["fast_reliability"] == "reliable"
    assert manifest["d435_profiles"] == {
        "requested": {"depth": "424,240,15", "color": "424,240,15"},
        "observed": None,
    }
    assert manifest["realsense_provenance"] == {
        "align_enabled": None,
        "align_parameter": "align.enable",
        "banner_equals_package_version": None,
        "build_banner": None,
        "package_version": "4.0.1",
        "source_head": subprocess.run(
            ["git", "-C", realsense_source, "rev-parse", "HEAD"],
            check=True, capture_output=True, text=True,
        ).stdout.strip(),
        "source_root": str(realsense_source.resolve()),
        "source_tag": "4.0.1",
        "status": "source-observed-runtime-not-started",
    }
    assert not list((run_root / "evidence").glob("command-*.txt"))


def test_artifact_state_machine_is_private_locked_and_atomic():
    assert CAPTURE.is_file(), f"missing production script: {CAPTURE}"
    text = CAPTURE.read_text(encoding="utf-8")
    for value in (
        "umask 077",
        'test "$(stat -Lc \'%a\' -- "${OUTPUT_ROOT}")" = 700',
        'LOCK_DIR="${OUTPUT_ROOT}/.stationary-capture.lock"',
        'mkdir --mode=700 -- "${LOCK_DIR}"',
        'mktemp -d --tmpdir="${OUTPUT_ROOT}" ".stationary-capture.',
        "phase-status.jsonl",
        "manifest.json",
        "mv -T --no-clobber",
        "verify_output_parent_identity",
        "release_lock",
    ):
        assert value in text
    assert '"fast_reliability"' in extract_shell_function(text, "write_final_manifest")
    emergency = extract_shell_function(text, "write_emergency_manifest")
    assert '"fast_reliability"' in emergency
    assert "/usr/bin/python3" not in emergency
    assert text.count("write_final_manifest") == 2
    assert text.count("publish_run_directory") == 2


def test_rate_summary_silent_watchdog_fails_on_first_message():
    probe = load_module(RATE_PROBE, "stationary_control_watchdog")
    quiet = probe.summarize_rate([], [], "geometry_msgs/msg/Twist", "geometry_msgs/msg/Twist", None, 0, 0.0, 5.0, max_count=0)
    message = probe.summarize_rate([1], [], "geometry_msgs/msg/Twist", "geometry_msgs/msg/Twist", None, 0, 0.0, 0.1, max_count=0)
    assert quiet["valid"] is True
    assert message["valid"] is False
    assert message["failed_constraints"] == ["max_count"]


def test_publisher_snapshots_are_sorted_and_must_remain_exact():
    gate = load_module(NODE_GATE, "stationary_publisher_snapshot")
    parsed = gate.parse_topic_info(TOPIC_INFO)
    before = gate.publisher_snapshot({"/tf": parsed, "/cmd_vel": None})
    after = json.loads(json.dumps(before))

    assert before == {
        "/cmd_vel": [],
        "/tf": [{
            "gid": "01.02.03.04",
            "node": "/laser_mapping",
            "qos": {"durability": "volatile", "reliability": "reliable"},
            "type": "tf2_msgs/msg/TFMessage",
        }],
    }
    assert gate.compare_publisher_snapshots(before, after) is True
    after["/tf"][0]["gid"] = "changed"
    with pytest.raises(gate.GateError, match="changed"):
        gate.compare_publisher_snapshots(before, after)


def test_node_graph_snapshots_are_sorted_unique_and_must_remain_exact():
    gate = load_module(NODE_GATE, "stationary_node_graph_snapshot")
    before = gate.node_graph_snapshot(["/z", "/a", "/a", ""])
    assert before == ["/a", "/z"]
    assert gate.compare_node_graphs(before, list(before)) is True
    with pytest.raises(gate.GateError, match="node graph changed"):
        gate.compare_node_graphs(before, ["/a"])


def test_node_graph_convergence_allows_only_dead_registered_helpers_to_expire():
    gate = load_module(NODE_GATE, "stationary_node_graph_convergence")
    before = ["/ambient"]
    registered = {
        "control_api": 111,
        "tf_dynamic_watchdog": 222,
    }

    pending = gate.classify_node_graph_convergence(
        before,
        ["/ambient", "/stationary_topic_probe_111",
         "/stationary_owner_monitor_222"],
        registered,
        alive_pids=set(),
    )
    assert pending == {
        "converged": False,
        "pending": True,
        "pending_nodes": [
            "/stationary_owner_monitor_222",
            "/stationary_topic_probe_111",
        ],
    }
    assert gate.classify_node_graph_convergence(
        before, list(before), registered, alive_pids=set(),
    ) == {"converged": True, "pending": False, "pending_nodes": []}


@pytest.mark.parametrize(
    ("after", "registered", "alive", "reason"),
    (
        (["/ambient", "/stationary_topic_probe_999"], {"control_api": 111}, set(), "not registered"),
        (["/ambient", "/stationary_owner_monitor_111"], {"control_api": 111}, set(), "not registered"),
        (["/ambient", "/stationary_topic_probe_111"], {"control_api": 111}, {111}, "still alive"),
        (["/ambient", "/spoof"], {"control_api": 111}, set(), "not registered"),
        (["/ambient", "/new_ambient"], {"control_api": 111}, set(), "not registered"),
        ([], {"control_api": 111}, set(), "removed"),
    ),
)
def test_node_graph_convergence_rejects_spoof_drift_or_live_helpers(
    after, registered, alive, reason,
):
    gate = load_module(NODE_GATE, "stationary_node_graph_convergence_fail_" + reason.replace(" ", "_"))
    with pytest.raises(gate.GateError, match=reason):
        gate.classify_node_graph_convergence(
            ["/ambient"], after, registered, alive_pids=alive,
        )


def test_runtime_waits_bounded_for_task_owned_node_graph_convergence():
    text = CAPTURE.read_text(encoding="utf-8")
    waiter = extract_shell_function(text, "wait_for_node_graph_convergence")
    assert "snapshot_node_graph after" in waiter
    assert "node-graph-convergence" in waiter
    assert 'case "${rc}" in' in waiter and "3)" in waiter
    assert "seq 1 30" in waiter
    assert "sleep 1" in waiter
    shutdown = text[text.index("begin_phase shutdown-and-publisher-audit"):]
    assert "wait_for_node_graph_convergence" in shutdown
    assert "compare-node-graphs" not in shutdown[:shutdown.index("begin_phase bag-validation")]
    assert 'create_node("stationary_topic_probe_{}".format(os.getpid()))' in RATE_PROBE.read_text(encoding="utf-8")
    assert 'create_node("stationary_owner_monitor_{}".format(os.getpid()))' in NODE_GATE.read_text(encoding="utf-8")
    for role in (
        "control_cmd", "control_manual", "control_api", "stationary_monitor",
        "tf_dynamic_watchdog", "tf_static_watchdog",
    ):
        assert f'--process "{role}=${{RUN_TMP}}/evidence/process-{role}.txt"' in waiter


def test_node_graph_convergence_cli_uses_pending_exit_code_and_exact_process_evidence(tmp_path):
    gate = load_module(NODE_GATE, "stationary_node_graph_convergence_cli")
    before = tmp_path / "before.json"
    after = tmp_path / "after.json"
    process = tmp_path / "process-control_api.txt"
    before.write_text('{"nodes":["/ambient"]}\n', encoding="utf-8")
    after.write_text(
        '{"nodes":["/ambient","/stationary_topic_probe_99999999"]}\n',
        encoding="utf-8",
    )
    process.write_text("pid=99999999\npgid=99999999\n", encoding="utf-8")

    assert gate.main([
        "node-graph-convergence", "--before", str(before), "--after", str(after),
        "--process", "control_api=" + str(process),
    ]) == 3
    process.write_text("pid=99999999\npgid=1\n", encoding="utf-8")
    assert gate.main([
        "node-graph-convergence", "--before", str(before), "--after", str(after),
        "--process", "control_api=" + str(process),
    ]) == 2


def test_d435_observation_parser_binds_usb_sdk_profile_and_global_time():
    gate = load_module(NODE_GATE, "stationary_d435_observation")
    lsusb = "Bus 002 Device 005: ID 8086:0b3a Intel RealSense D435i\n"
    udev = "ID_SERIAL_SHORT=000000000002\n"
    realsense = """\
Device Name: Intel RealSense D435I
Serial Number : 000000000001
Firmware Version : 05.15.01.55
Physical Port : 9-9-9
Product Id : 0B3A
Usb Type Descriptor : 3.2
Asic Serial Number : 000000000002
"""
    params = {
        "depth_profile": "424,240,15",
        "color_profile": "424,240,15",
        "depth_global_time_enabled": True,
        "color_global_time_enabled": True,
    }

    result = gate.parse_d435_observation(lsusb, udev, realsense, params)

    assert result == {
        "vid": "8086", "pid": "0b3a", "sdk_serial": "000000000001",
        "asic_serial": "000000000002", "firmware": "05.15.01.55",
        "usb_path": "9-9-9", "depth_profile": "424,240,15",
        "color_profile": "424,240,15", "global_time_enabled": True,
    }


def test_runtime_contract_uses_explicit_rates_and_starts_in_fixed_order():
    text = CAPTURE.read_text(encoding="utf-8")
    for value in (
        "--rate-observe-seconds", "--livox-lidar-min-rate",
        "--livox-imu-min-rate", "--fast-min-rate", "--d435-min-rate",
    ):
        assert value in text
    runtime = text[text.index('if test "${PREFLIGHT_ONLY}" = true'):]
    starts = [runtime.index('start_ros_process "' + name + '"') for name in ("livox", "fast", "d435", "bag")]
    assert starts == sorted(starts)


def test_livox_rate_gate_uses_raw_rosbag_and_final_bag_reuses_same_algorithm():
    text = CAPTURE.read_text(encoding="utf-8")
    livox = text[text.index("begin_phase livox-start"):text.index("begin_phase fast-start")]
    assert 'start_ros_process "livox_rate_bag" bag ros2 bag record' in livox
    assert "--storage sqlite3" in livox
    assert "/livox/lidar /livox/imu" in livox
    assert "livox-raw-rate-qos.yaml" in livox
    assert "reliability: reliable" in livox
    assert "sleep 2" in livox
    assert 'sleep "${RATE_OBSERVE_SECONDS}"' in livox
    assert "LIVOX_RATE_WINDOW_START_NS" in livox
    assert "LIVOX_RATE_WINDOW_END_NS" in livox
    assert "--window-start-ns" in livox and "--window-end-ns" in livox
    assert livox.index('stop_process "livox_rate_bag"') < livox.index("raw-bag-rates")
    assert "run_rate_probe /livox/lidar" not in livox
    assert "run_rate_probe /livox/imu" not in livox
    assert "--allow-extra-topics" not in livox
    assert text.count("raw-bag-rates") == 2
    final_stop = text.index('stop_process "bag" || fail_runtime bag-recorder-stop-failed')
    final_raw = text.index("raw-bag-rates", final_stop)
    full_validator = text.index('"${VALIDATOR}" --config', final_raw)
    assert final_stop < final_raw < full_validator
    assert "--allow-extra-topics" in text[final_raw:full_validator]
    assert "BAG_RATE_WINDOW_START_NS" in text[final_stop - 1600:final_raw]
    assert "BAG_RATE_WINDOW_END_NS" in text[final_stop - 1600:final_raw]
    assert 'stop_process "livox_rate_bag"' in extract_shell_function(text, "cleanup_processes")


def test_runtime_never_publishes_motion_or_static_extrinsics():
    text = CAPTURE.read_text(encoding="utf-8")
    forbidden = (
        "ros2 topic pub", "static_transform_publisher", "go2_control_gateway",
        "go2_motion_gateway", "cmd_vel_udp_sender", "nav2", "rviz2",
    )
    for value in forbidden:
        assert value not in text


def test_runtime_control_watchdogs_cover_all_topics_before_and_during_capture():
    text = CAPTURE.read_text(encoding="utf-8")
    for topic, message_type in (
        ("/cmd_vel", "geometry_msgs/msg/Twist"),
        ("/go2/manual_cmd_vel", "geometry_msgs/msg/Twist"),
        ("/api/sport/request", "unitree_api/msg/Request"),
    ):
        assert text.count(topic) >= 2
        assert message_type in text
    assert "--max-count 0" in text
    assert "--fail-on-first-message" in text
    assert "--ready-file" in text
    assert "control-watchdog-ready" in text
    assert "wait_ready_file" in text
    assert 'start_safety_supervisor "safety_supervisor"' in text
    assert 'stop_process "safety_supervisor"' in extract_shell_function(text, "cleanup_processes")
    assert "snapshot_control_publishers before" in text
    assert "snapshot_control_publishers after" in text
    assert "compare-publishers" in text
    runtime = text[text.index("begin_phase prelaunch-safety"):]
    last_watchdog = runtime.index("start_control_watchdog control_api")
    first_silence = runtime.index("run_silence_probe /cmd_vel")
    assert last_watchdog < first_silence
    assert "control-watchdog-exited-during-silence" in runtime
    assert "CAPTURE_DURATION + 300" in text
    supervisor = extract_shell_function(text, "start_safety_supervisor")
    assert "process-*.txt" in supervisor
    assert 'kill -TERM -- "-${observed_pgid}"' in supervisor


def test_runtime_gates_fast_no_write_node_topics_and_tf_edge_owner():
    text = CAPTURE.read_text(encoding="utf-8")
    for value in (
        "unique-node",
        '"${RUN_TMP}/evidence/fast-node-list.txt"',
        "/laser_mapping",
        "runtime_pos_log_enable",
        "publish.path_en",
        "publish.effect_map_en",
        "publish.map_en",
        "pcd_save.pcd_save_en",
        "tf-edge-owner",
        "camera_init",
        "body",
        "topic-owner",
        "--reliability",
        "--durability",
    ):
        assert value in text
    assert "/laserMapping" in NODE_GATE.read_text(encoding="utf-8")
    assert "require_zero_publishers /tf" in text
    assert "require_zero_publishers /tf_static" in text
    assert "isolated-capture" in text
    assert "ros2 topic echo --once" not in text
    assert "tf-edge-probe" in text
    tf_probe = extract_shell_function(text, "run_tf_edge_probe")
    assert "--tf-edge-ready-timeout 10" in tf_probe
    for label in ("fast-odometry", "fast-cloud-registered", "fast-cloud-body"):
        match = re.search(
            r"wait_for_topic_owner .*?" + label +
            r'.*?\$\{FAST_RELIABILITY\}" volatile', text, re.S,
        )
        assert match
    assert 'case "${FAST_RELIABILITY}" in reliable|best_effort)' in text
    assert 'die "Invalid FAST reliability"' in text
    assert '--reliability "${FAST_RELIABILITY}"' in text
    assert 'start_tf_owner_watchdog "tf_dynamic_watchdog" /tf' in text
    assert 'start_tf_owner_watchdog "tf_static_watchdog" /tf_static' in text
    assert "bag livox fast d435 tf_dynamic_watchdog tf_static_watchdog" in text
    assert "require_fresh_file" in text
    tf_watchdog = extract_shell_function(text, "start_tf_owner_watchdog")
    assert "topic-owner-watch" in tf_watchdog
    assert '--expected-owner "${expected_owner}"' in tf_watchdog
    assert "ros2 topic info" not in tf_watchdog
    assert (
        '"${RUN_TMP}/evidence/topic-post-d435-tf-owner.json"'
        in text
    )
    assert (
        '"${RUN_TMP}/evidence/topic-post-d435-tf-static-owner.json"'
        in text
    )


def test_watchdog_readiness_is_bounded_and_checks_process_liveness():
    text = CAPTURE.read_text(encoding="utf-8")
    wait_ready = extract_shell_function(text, "wait_ready_file")
    assert "assert_process_alive" in wait_ready
    assert "timeout_seconds" in wait_ready
    assert 'wait_ready_file "${name}" "${ready}" 30' in text


def test_runtime_d435_is_identity_pinned_and_disables_imu_and_pointcloud():
    text = CAPTURE.read_text(encoding="utf-8")
    for value in (
        "--rs-enumerate-devices",
        "serial_no:=_", "enable_depth:=true", "enable_color:=true",
        "align_depth.enable:=true", "enable_gyro:=false", "enable_accel:=false",
        "pointcloud.enable:=false", "tf_publish_rate:=0.0",
        "depth_module.global_time_enabled", "rgb_camera.global_time_enabled",
        "d435-identity",
    ):
        assert value in text
    assert "--hide-type" in text
    assert "/camera/infra1/image_rect_raw" in text
    assert "/camera/infra2/image_rect_raw" in text


def test_runtime_d435_uses_arm_align_parameter_and_gates_observed_value():
    text = CAPTURE.read_text(encoding="utf-8")
    config = text[
        text.index('D435_QOS_CONFIG="${RUN_TMP}/evidence/d435-qos.yaml"'):
        text.index('start_ros_process "d435"')
    ]
    assert "align.enable: true" in config
    assert "align_depth.enable:=true" in text
    assert "get_parameter_value /camera/camera align.enable" in text
    assert "d435-param-align-enable.txt" in text
    assert "d435-align-filter.json" in text
    assert "d435-align-filter-not-enabled" in text
    d435_start = text.index('start_ros_process "d435"')
    first_owner_gate = text.index("wait_for_topic_owner /camera/color/image_raw", d435_start)
    runtime_started = text.index("REALSENSE_RUNTIME_STARTED=true", d435_start)
    assert d435_start < runtime_started < first_owner_gate


def test_realsense_provenance_records_source_identity_and_runtime_banner():
    text = CAPTURE.read_text(encoding="utf-8")
    for value in (
        "--realsense-source-root", "realsense-source-head.txt",
        "realsense-source-toplevel.txt", "realsense-source-tag.txt",
        "realsense-package-version.txt",
        "realsense-build-banner.txt", '"realsense_provenance"',
        '"align_parameter":"align.enable"',
    ):
        assert value in text
    assert "status --short" in text
    assert "rev-parse --show-toplevel" in text
    assert "realsense-source-dirty" in text
    assert "source-observed-runtime-banner-unavailable" in text
    emergency = extract_shell_function(text, "write_emergency_manifest")
    assert '"realsense_provenance":{"status":"unavailable"}' in emergency


def test_runtime_d435_explicitly_sets_image_and_camera_info_qos_contracts():
    text = CAPTURE.read_text(encoding="utf-8")
    launch = text[
        text.index('start_ros_process "d435"'):
        text.index('if ! wait_for_topic_owner /camera/color/image_raw')
    ]
    config = text[
        text.index('D435_QOS_CONFIG="${RUN_TMP}/evidence/d435-qos.yaml"'):
        text.index('start_ros_process "d435"')
    ]
    for parameter in (
        "depth_qos: SENSOR_DATA",
        "color_qos: SENSOR_DATA",
        "depth_info_qos: DEFAULT",
        "color_info_qos: DEFAULT",
    ):
        assert parameter in config
    assert "/camera/camera:" in config
    assert "\"config_file:='${D435_QOS_CONFIG}'\"" in launch

    owner_gates = text[
        text.index('if ! wait_for_topic_owner /camera/color/image_raw'):
        text.index('DEPTH_PROFILE_OBSERVED=')
    ]
    for label in ("d435-color", "d435-depth", "d435-aligned"):
        assert re.search(r"wait_for_topic_owner .*?" + label + r".*?best_effort volatile", owner_gates, re.S)
    for label in ("d435-color-info", "d435-depth-info"):
        assert re.search(r"wait_for_topic_owner .*?" + label + r".*?reliable volatile", owner_gates, re.S)


def test_rate_gates_use_bounded_topic_readiness():
    text = CAPTURE.read_text(encoding="utf-8")
    d435_rates = text[
        text.index("if ! run_rate_probe /camera/color/image_raw"):
        text.index("if ! run_tf_edge_probe /tf_static d435")
    ]
    fast_rates = text[
        text.index("if ! run_rate_probe /Odometry"):
        text.index("if ! run_tf_edge_probe /tf fast")
    ]
    manual_rates = text[
        text.index("MANUAL_BAG_TOPIC=(/unitree/odom)"):
        text.index('start_ros_process "bag"')
    ]

    assert d435_rates.count("--topic-ready-timeout 10") == 3
    assert fast_rates.count("--topic-ready-timeout 10") == 3
    assert manual_rates.count("--topic-ready-timeout 10") == 1
    assert text.count("--topic-ready-timeout 10") == 7


def test_recorder_topics_qos_flush_integrity_and_cleanup_order():
    text = CAPTURE.read_text(encoding="utf-8")
    for topic in (
        "/livox/lidar", "/livox/imu", "/Odometry", "/cloud_registered",
        "/cloud_registered_body", "/tf", "/tf_static",
        "/camera/color/image_raw", "/camera/color/camera_info",
        "/camera/depth/image_rect_raw", "/camera/depth/camera_info",
        "/camera/aligned_depth_to_color/image_raw",
    ):
        assert topic in text
    assert "--qos-profile-overrides-path" in text
    assert "transient_local" in text and "reliable" in text
    cleanup = extract_shell_function(text, "cleanup_processes")
    order = [cleanup.index('stop_process "' + name + '"') for name in ("bag", "d435", "fast", "livox")]
    assert order == sorted(order)
    assert cleanup.index('stop_process "bag"') < cleanup.index("bag-integrity") < cleanup.index('stop_process "d435"')
    stop = extract_shell_function(text, "stop_process")
    assert 'kill -INT -- "-${pgid}"' in stop
    assert 'kill -TERM -- "-${pgid}"' in stop
    assert 'kill -KILL -- "-${pgid}"' in stop


def test_runtime_manifest_preserves_raw_and_fusion_status_and_first_error():
    text = CAPTURE.read_text(encoding="utf-8")
    for value in (
        '"raw_success"', '"fusion_complete"', '"validator_valid"',
        '"fast_reliability"',
        '"failed_edge_groups"', "FIRST_ERROR_PHASE", "FIRST_ERROR_REASON",
        "bag-integrity.json", "bag-validation.json", "validator-classification.json",
    ):
        assert value in text
    assert 'if run_ros_cli /usr/bin/python3 "${VALIDATOR}"' in text
    assert 'if /usr/bin/python3 "${NODE_GATE}" validator' in text


def test_final_validator_controlled_wrapper_preserves_raw_exit_code(tmp_path):
    bash = find_bash()
    if bash is None:
        pytest.skip("bash is unavailable")
    text = CAPTURE.read_text(encoding="utf-8")
    functions = "\n".join(
        extract_shell_function(text, name)
        for name in ("environment_script", "controlled_environment", "run_ros_cli")
    )
    root = to_bash_path(bash, tmp_path)
    for name in ("foxy", "livox", "fast", "realsense", "unitree"):
        (tmp_path / f"{name}.bash").write_text(":\n", encoding="utf-8")
    script = f"""\
set -u
{functions}
PRIVATE_HOME={root!r}/home
RUN_TMP={root!r}/run
FOXY_SETUP={root!r}/foxy.bash
LIVOX_SETUP={root!r}/livox.bash
FAST_SETUP={root!r}/fast.bash
REALSENSE_SETUP={root!r}/realsense.bash
UNITREE_SETUP={root!r}/unitree.bash
ROSBAG_SETUP={root!r}/fast.bash
LIBREALSENSE_LIB_DIR={root!r}/lib
mkdir -p "$PRIVATE_HOME/.ros" "$RUN_TMP/logs/ros" "$LIBREALSENSE_LIB_DIR"
VALIDATOR_EXIT=0
if run_ros_cli /bin/bash --noprofile --norc -c 'exit 7'; then
  VALIDATOR_EXIT=0
else
  VALIDATOR_EXIT=$?
fi
test "$VALIDATOR_EXIT" -eq 7
"""
    result = subprocess.run(
        [bash, "--noprofile", "--norc", "-c", script],
        capture_output=True, text=True,
    )
    assert result.returncode == 0, result.stderr


def test_controlled_ros_environment_supplies_rclpy_when_ambient_python_cannot(tmp_path):
    bash = find_bash()
    if bash is None:
        pytest.skip("bash is unavailable")
    python = (
        "/usr/bin/python3" if Path("/usr/bin/python3").is_file()
        else to_bash_path(bash, Path(sys.executable))
    )
    text = CAPTURE.read_text(encoding="utf-8")
    functions = "\n".join(
        extract_shell_function(text, name)
        for name in ("environment_script", "controlled_environment", "run_ros_cli")
    )
    overlay = tmp_path / "overlay"
    overlay.mkdir()
    (overlay / "rclpy.py").write_text("CONTROLLED = True\n", encoding="utf-8")
    validator = tmp_path / "validator.py"
    validator.write_text("import rclpy\nassert rclpy.CONTROLLED\n", encoding="utf-8")
    setup = tmp_path / "setup.bash"
    root = to_bash_path(bash, tmp_path)
    overlay_path = root + "/overlay"
    validator_path = root + "/validator.py"
    setup.write_text(f"export PYTHONPATH={overlay_path!r}\n", encoding="utf-8")
    script = f"""\
set -u
{functions}
PRIVATE_HOME={root!r}/home
RUN_TMP={root!r}/run
FOXY_SETUP={str(setup)!r}
LIVOX_SETUP={str(setup)!r}
FAST_SETUP={str(setup)!r}
REALSENSE_SETUP={str(setup)!r}
UNITREE_SETUP={str(setup)!r}
ROSBAG_SETUP={str(setup)!r}
LIBREALSENSE_LIB_DIR={root!r}/lib
mkdir -p "$PRIVATE_HOME/.ros" "$RUN_TMP/logs/ros" "$LIBREALSENSE_LIB_DIR"
if /usr/bin/env -i PATH=/usr/bin:/bin PYTHONDONTWRITEBYTECODE=1 \
    {python!r} {validator_path!r} >/dev/null 2>&1; then
  exit 91
fi
run_ros_cli {python!r} {validator_path!r}
"""
    result = subprocess.run(
        [bash, "--noprofile", "--norc", "-c", script],
        capture_output=True, text=True,
    )
    assert result.returncode == 0, result.stderr


def test_full_recording_has_stationary_monitor_and_graph_drift_gate():
    text = CAPTURE.read_text(encoding="utf-8")
    for value in (
        'start_ros_process "stationary_monitor"',
        '"${MAX_LINEAR_SPEED}"', '"${MAX_ANGULAR_SPEED}"',
        '"${MAX_POSITION_DRIFT}"', '"${MAX_YAW_DRIFT}"',
        "snapshot_node_graph before", "snapshot_node_graph after",
        "node-graph-convergence",
    ):
        assert value in text
    bag_start = text.index('start_ros_process "bag"')
    monitor_start = text.index('start_ros_process "stationary_monitor"')
    monitor_result = text.index('collect_process_result "stationary_monitor"')
    assert monitor_start < bag_start < monitor_result


def test_local_declarations_do_not_expand_names_assigned_earlier_on_same_command():
    text = CAPTURE.read_text(encoding="utf-8")
    failures = []
    assignment = re.compile(r"(?<![A-Za-z0-9_])([A-Za-z_][A-Za-z0-9_]*)=")
    for line_number, line in enumerate(text.splitlines(), start=1):
        if not re.match(r"\s*(?:local|declare|typeset)\s", line):
            continue
        matches = list(assignment.finditer(line))
        for index, match in enumerate(matches):
            rhs_end = matches[index + 1].start() if index + 1 < len(matches) else len(line)
            rhs = line[match.end():rhs_end]
            for earlier in (item.group(1) for item in matches[:index]):
                if re.search(rf"\$(?:{re.escape(earlier)}\b|\{{{re.escape(earlier)}(?:\b|[}}:/]))", rhs):
                    failures.append((line_number, earlier, line.strip()))
    assert failures == []


def test_snapshot_node_graph_runs_under_set_u_and_propagates_ros_cli_failure(tmp_path):
    bash = find_bash()
    if not bash:
        pytest.skip("Bash unavailable")
    text = CAPTURE.read_text(encoding="utf-8")
    function = extract_shell_function(text, "snapshot_node_graph")
    python_bin = to_bash_path(bash, Path(sys.executable))
    function = function.replace("/usr/bin/python3", python_bin)
    run_tmp = to_bash_path(bash, tmp_path)
    node_gate = to_bash_path(bash, NODE_GATE)
    shell = f'''set -u
{function}
RUN_TMP={run_tmp!r}
NODE_GATE={node_gate!r}
mkdir -p "${{RUN_TMP}}/evidence"
run_ros_cli() {{ printf '%s\n' /ambient_node; }}
snapshot_node_graph before
test -s "${{RUN_TMP}}/evidence/node-graph-before.txt"
test -s "${{RUN_TMP}}/evidence/node-graph-before.json"
grep -Fq '"/ambient_node"' "${{RUN_TMP}}/evidence/node-graph-before.json"
run_ros_cli() {{ return 42; }}
snapshot_node_graph after
rc=$?
test "$rc" -eq 42
test ! -e "${{RUN_TMP}}/evidence/node-graph-after.json"
'''
    result = subprocess.run(
        [bash, "--noprofile", "--norc", "-c", shell],
        capture_output=True, text=True, check=False, timeout=15,
    )
    assert result.returncode == 0, result.stderr


def test_require_zero_publishers_runs_under_set_u_and_fails_closed(tmp_path):
    bash = find_bash()
    if not bash:
        pytest.skip("Bash unavailable")
    text = CAPTURE.read_text(encoding="utf-8")
    function = extract_shell_function(text, "require_zero_publishers")
    python_bin = to_bash_path(bash, Path(sys.executable))
    function = function.replace("/usr/bin/python3", python_bin)
    run_tmp = to_bash_path(bash, tmp_path)
    node_gate = to_bash_path(bash, NODE_GATE)
    shell = f'''set -u
{function}
RUN_TMP={run_tmp!r}
NODE_GATE={node_gate!r}
mkdir -p "${{RUN_TMP}}/evidence"
run_ros_cli() {{ printf "%s\n" "Unknown topic '/tf'"; return 1; }}
require_zero_publishers /tf tf-dynamic
grep -Fq '"publisher_count": 0' "${{RUN_TMP}}/evidence/isolated-tf-dynamic-zero-publishers.json"
run_ros_cli() {{ printf '%s\n' unexpected-error; return 42; }}
require_zero_publishers /tf_static tf-static
rc=$?
test "$rc" -ne 0
test ! -e "${{RUN_TMP}}/evidence/isolated-tf-static-zero-publishers.json"
'''
    result = subprocess.run(
        [bash, "--noprofile", "--norc", "-c", shell],
        capture_output=True, text=True, check=False, timeout=15,
    )
    assert result.returncode == 0, result.stderr


def test_d435_forbidden_stream_topics_are_rejected_and_capture_does_not_write_pyc():
    text = CAPTURE.read_text(encoding="utf-8")
    assert "PYTHONDONTWRITEBYTECODE=1" in text
    assert "PYTHONDONTWRITEBYTECODE=1" in extract_shell_function(text, "controlled_source_preflight")
    assert "PYTHONDONTWRITEBYTECODE=1" in extract_shell_function(text, "controlled_environment")
    assert "PYTHONDONTWRITEBYTECODE=1" in extract_shell_function(text, "start_ros_process")
    for topic in (
        "/camera/gyro/sample", "/camera/accel/sample",
        "/camera/depth/color/points",
    ):
        assert topic in text
    assert "d435-forbidden-topic-detected" in text


def test_inputs_are_hashed_and_finalize_status_is_decided_after_final_gates():
    text = CAPTURE.read_text(encoding="utf-8")
    assert "input-sha256.tsv" in text
    finalize = extract_shell_function(text, "finalize")
    status_decision = finalize.rindex("target_status=")
    assert status_decision > finalize.index("release_lock")
    assert status_decision > finalize.rindex("verify_output_parent_identity")
    assert 'RUN_ROOT="${OUTPUT_ROOT}/stationary-capture-${RUN_TOKEN}-${target_status}"' in finalize
    assert "20 <= duration <= 30" in text
    assert text.index("trap finalize") < text.index("input-sha256.tsv")
    assert "cleanup_bootstrap_failure" in text
    stop = extract_shell_function(text, "stop_process")
    assert 'kill -0 -- "-${pgid}"' in stop
    assert "wait_for_group_exit" in stop
    start = extract_shell_function(text, "start_process")
    assert start.index('PROCESS_PGID["${name}"]="${pgid}"') < start.index("sleep 1")
    finalize = extract_shell_function(text, "finalize")
    assert "safety-supervisor-trigger.txt" in finalize
    assert "control-safety-watchdog-triggered" in finalize
    assert "signal-or-unhandled-exit" in finalize
    for reason in (
        "output-parent-identity-changed", "lock-release-failed",
        "manifest-write-failed", "promotion-failed",
    ):
        assert "remember_first_error" in finalize[finalize.index(reason) - 120:finalize.index(reason) + 160]


def test_stop_process_escalates_against_group_not_only_leader(tmp_path):
    bash = find_bash()
    if not bash:
        pytest.skip("Bash unavailable")
    text = CAPTURE.read_text(encoding="utf-8")
    function = extract_shell_function(text, "stop_process")
    run_tmp = to_bash_path(bash, tmp_path)
    shell = f"""set -u
{function}
declare -A PROCESS_PID=() PROCESS_PGID=()
RUN_TMP={run_tmp!r}
mkdir -p "${{RUN_TMP}}/evidence"
GROUP_WAITS=0
kill() {{ printf '%s\\n' "$*" >> "${{RUN_TMP}}/kill.log"; return 0; }}
wait() {{ return 0; }}
wait_for_group_exit() {{ GROUP_WAITS=$((GROUP_WAITS + 1)); test "$GROUP_WAITS" -ge 3; }}
PROCESS_PID[probe]=111
PROCESS_PGID[probe]=222
stop_process probe
grep -Fxq -- '-0 -- -222' "${{RUN_TMP}}/kill.log"
grep -Fxq -- '-INT -- -222' "${{RUN_TMP}}/kill.log"
grep -Fxq -- '-TERM -- -222' "${{RUN_TMP}}/kill.log"
grep -Fxq -- '-KILL -- -222' "${{RUN_TMP}}/kill.log"
"""
    result = subprocess.run(
        [bash, "--noprofile", "--norc", "-c", shell],
        capture_output=True, text=True, check=False, timeout=15,
    )
    assert result.returncode == 0, result.stderr
