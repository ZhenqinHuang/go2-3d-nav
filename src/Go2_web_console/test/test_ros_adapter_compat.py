import json
from pathlib import Path
import sys
import threading
from types import SimpleNamespace

import pytest


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_ROOT))

import go2_web_console.ros_adapter as adapter_module
from go2_web_console.ros_adapter import _with_gateway_freshness


class FakePath:
    def __init__(self):
        self.header = SimpleNamespace(frame_id="", stamp=None)
        self.poses = []


class FakePoseStamped:
    def __init__(self):
        self.header = SimpleNamespace(frame_id="", stamp=None)
        self.pose = SimpleNamespace(
            position=SimpleNamespace(x=0.0, y=0.0, z=0.0),
            orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=0.0),
        )


class FakeString:
    def __init__(self):
        self.data = ""


class FakeBool:
    def __init__(self):
        self.data = False


class Publisher:
    def __init__(self, name, events):
        self.name = name
        self.events = events
        self.messages = []

    def publish(self, message):
        self.messages.append(message)
        self.events.append((self.name, message))


def make_adapter(monkeypatch, *, now=10.0, tf_at=10.0):
    monkeypatch.setattr(adapter_module, "Path", FakePath, raising=False)
    monkeypatch.setattr(adapter_module, "PoseStamped", FakePoseStamped, raising=False)
    monkeypatch.setattr(adapter_module, "String", FakeString, raising=False)
    monkeypatch.setattr(adapter_module, "Bool", FakeBool, raising=False)
    monkeypatch.setattr(adapter_module.time, "monotonic", lambda: now)
    events = []
    adapter = adapter_module.RclpyRosAdapter.__new__(adapter_module.RclpyRosAdapter)
    adapter._lock = threading.RLock()
    adapter._node = SimpleNamespace(
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(to_msg=lambda: 123456)
        )
    )
    adapter._state = {"localization_ready": True}
    adapter._map_to_odom_at = tf_at
    adapter._gateway_status_at = now
    adapter._scan_status_at = None
    adapter._bspline_at = None
    adapter._published_goal_id = None
    adapter._published_bundle_sha = None
    adapter._navigation_authorized = False
    adapter._scan_frozen = True
    adapter._pct_path_publisher = Publisher("path", events)
    adapter._freeze_publisher = Publisher("freeze", events)
    adapter._navigation_authorization_publisher = Publisher("authorization", events)
    return adapter, events


def test_publish_pct_path_emits_finite_stamped_map_poses(monkeypatch):
    adapter, _events = make_adapter(monkeypatch)

    assert adapter.publish_pct_path(
        "goal-7", [[0.0, 0.0, 0.2], [1.0, 0.5, 0.4]], "a" * 64
    )

    message = adapter._pct_path_publisher.messages[-1]
    assert message.header.frame_id == "map"
    assert message.header.stamp == 123456
    assert len(message.poses) == 2
    assert [(p.pose.position.x, p.pose.position.y, p.pose.position.z) for p in message.poses] == [
        (0.0, 0.0, 0.2),
        (1.0, 0.5, 0.4),
    ]
    assert all(p.header.frame_id == "map" and p.header.stamp == 123456 for p in message.poses)
    assert all(p.pose.orientation.w == 1.0 for p in message.poses)


def test_freeze_is_published_before_navigation_is_revoked(monkeypatch):
    adapter, events = make_adapter(monkeypatch)
    adapter._navigation_authorized = True

    assert adapter.set_scan_frozen(True)

    assert [name for name, _message in events] == ["freeze", "authorization"]
    assert events[0][1].data is True
    assert json.loads(events[1][1].data) == {"action": "revoke"}
    assert not adapter._navigation_authorized


def test_authorization_is_fixed_and_bound_to_published_goal_and_bundle(monkeypatch):
    adapter, _events = make_adapter(monkeypatch)
    assert adapter.publish_pct_path(
        "goal-current", [[0.0, 0.0, 0.2], [1.0, 0.0, 0.2]], "a" * 64
    )

    assert not adapter.authorize_navigation("goal-stale", "a" * 64)
    assert not adapter.authorize_navigation("goal-current", "b" * 64)
    assert adapter.authorize_navigation("goal-current", "a" * 64)
    payload = json.loads(adapter._navigation_authorization_publisher.messages[-1].data)
    assert payload == {
        "action": "authorize",
        "goal_id": "goal-current",
        "bundle_sha": "a" * 64,
        "ttl_sec": 0.5,
    }

    assert adapter.heartbeat_navigation("goal-current", "a" * 64)
    assert json.loads(adapter._navigation_authorization_publisher.messages[-1].data)[
        "action"
    ] == "heartbeat"
    adapter.revoke_navigation()
    assert json.loads(adapter._navigation_authorization_publisher.messages[-1].data) == {
        "action": "revoke"
    }


@pytest.mark.parametrize(
    "goal_id,points,bundle_sha",
    [
        ("", [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]], "a" * 64),
        ("goal-1", [], "a" * 64),
        ("goal-1", [[0.0, 0.0, 0.0], [float("nan"), 0.0, 0.0]], "a" * 64),
        ("goal-1", [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]], "wrong"),
    ],
)
def test_publish_pct_path_rejects_invalid_inputs(
    monkeypatch, goal_id, points, bundle_sha
):
    adapter, _events = make_adapter(monkeypatch)

    assert not adapter.publish_pct_path(goal_id, points, bundle_sha)
    assert adapter._pct_path_publisher.messages == []


def test_publish_pct_path_rejects_missing_or_stale_tf(monkeypatch):
    adapter, _events = make_adapter(monkeypatch, now=10.0, tf_at=None)
    assert not adapter.publish_pct_path(
        "goal-1", [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]], "a" * 64
    )

    adapter._map_to_odom_at = 8.9
    assert not adapter.publish_pct_path(
        "goal-1", [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]], "a" * 64
    )


def test_adapter_has_no_nav2_action_client():
    source = Path(adapter_module.__file__).read_text(encoding="utf-8")

    assert "nav2" not in source.lower()
    for forbidden in (
        "NavigateToPose",
        "NavigateThroughPoses",
        "FollowWaypoints",
        "ActionClient",
        "/navigate_to_pose",
        "/navigate_through_poses",
    ):
        assert forbidden not in source


def test_gateway_and_scan_callbacks_expose_preflight_health(monkeypatch):
    adapter, _events = make_adapter(monkeypatch)
    gateway = FakeString()
    gateway.data = json.dumps(
        {
            "control_ready": True,
            "gateway_link": "online",
            "nav_publisher_count": 1,
        }
    )
    adapter._gateway_status_callback(gateway)
    adapter._freeze_callback(SimpleNamespace(data=True))

    state = adapter.get_state()
    assert state["nav_publisher_count"] == 1
    assert state["scan_healthy"] is True
    assert state["bspline_fresh"] is False


def test_stale_gateway_status_fails_closed_without_mutating_live_state():
    live = {
        "gateway_link": "online",
        "control_ready": True,
        "block_reason": None,
    }

    stale = _with_gateway_freshness(
        live, status_at=10.0, now=11.1, timeout_sec=1.0
    )

    assert stale == {
        "gateway_link": "offline",
        "control_ready": False,
        "block_reason": "gateway_status_stale",
    }
    assert live["gateway_link"] == "online"
