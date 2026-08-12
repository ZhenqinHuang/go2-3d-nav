import json
from pathlib import Path
import sys

import pytest


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_ROOT))


def load_policy():
    from go2_web_console import readonly_rosbridge

    return readonly_rosbridge


def test_allows_and_normalizes_only_allowlisted_subscriptions():
    module = load_policy()
    raw = json.dumps(
        {
            "op": "subscribe",
            "id": "subscribe:/go2_3d_nav/initial_path:123",
            "topic": "/go2_3d_nav/initial_path",
            "type": "nav_msgs/Path",
            "compression": "cbor-raw",
            "throttle_rate": 999999,
            "queue_length": 999,
            "fragment_size": 4096,
            "unknown": "drop-me",
        }
    )

    result = module.filter_client_message(raw)

    assert result == {
        "op": "subscribe",
        "id": "subscribe:/go2_3d_nav/initial_path:123",
        "topic": "/go2_3d_nav/initial_path",
        "type": "nav_msgs/Path",
        "compression": "none",
        "throttle_rate": 10000,
        "queue_length": 100,
    }


def test_allows_normalized_unsubscribe():
    module = load_policy()

    result = module.filter_client_message(
        '{"op":"unsubscribe","id":"sub-1","topic":"/tf","extra":true}'
    )

    assert result == {"op": "unsubscribe", "id": "sub-1", "topic": "/tf"}


@pytest.mark.parametrize(
    "payload",
    [
        "not-json",
        "[]",
        '{"op":"publish","topic":"/cmd_vel","msg":{}}',
        '{"op":"advertise","topic":"/scan"}',
        '{"op":"call_service","service":"/rosapi/topics"}',
        '{"op":"send_action_goal","action":"/navigate_to_pose"}',
        '{"op":"publish","topic":"/lowcmd","msg":{}}',
        '{"op":"call_service","service":"/api/sport/request"}',
        '{"op":"call_action","action":"/navigate_through_poses"}',
        '{"op":"fragment","id":"x"}',
        '{"op":"subscribe","topic":"/cmd_vel"}',
        '{"op":"subscribe","topic":"/initialpose"}',
        '{"op":"subscribe","topic":"/scan/../cmd_vel"}',
        '{"op":"subscribe","topic":"*"}',
        '{"op":"subscribe","topic":"/scan","id":""}',
    ],
)
def test_rejects_control_dynamic_and_malformed_messages(payload):
    module = load_policy()

    with pytest.raises(module.RosbridgePolicyError):
        module.filter_client_message(payload)


def test_default_allowlist_is_visualization_only():
    module = load_policy()

    assert {"/tf", "/tf_static", "/odom"} <= (
        module.DEFAULT_TOPIC_ALLOWLIST
    )
    assert "/cmd_vel" not in module.DEFAULT_TOPIC_ALLOWLIST
    assert "/goal_pose" not in module.DEFAULT_TOPIC_ALLOWLIST
    assert "/initialpose" not in module.DEFAULT_TOPIC_ALLOWLIST
    assert {
        "/go2_3d_nav/initial_path",
        "/go2_3d_nav/planning/bspline",
        "/go2_3d_nav/execution_frozen",
        "/cloud_registered",
        "/odom",
        "/tf",
        "/tf_static",
    } <= module.DEFAULT_TOPIC_ALLOWLIST
    for forbidden in (
        "/lowcmd",
        "/api/sport/request",
        "/navigate_to_pose/_action/status",
        "/navigate_through_poses/_action/status",
    ):
        assert forbidden not in module.DEFAULT_TOPIC_ALLOWLIST
