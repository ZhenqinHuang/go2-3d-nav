import asyncio
import hashlib
import json
from pathlib import Path
import sys

import pytest


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_ROOT))

from go2_web_console.navigation_service import (  # noqa: E402
    NavigationError,
    NavigationManager,
)


class FakeClock:
    def __init__(self):
        self.value = 10.0

    def __call__(self):
        return self.value

    def advance(self, seconds):
        self.value += seconds


class FakeProcess:
    next_pid = 5000

    def __init__(self, returncode=None):
        self.returncode = returncode
        self.pid = FakeProcess.next_pid
        FakeProcess.next_pid += 1

    def poll(self):
        return self.returncode


class FakeRos:
    def __init__(self):
        self.state = {
            "control_ready": True,
            "gateway_link": "online",
            "last_ack_age_sec": 0.05,
            "estop_latched": False,
            "localization_ready": True,
            "tf_ready": True,
            "scan_healthy": True,
            "nav_publisher_count": 1,
            "velocity": {"vx": 0.0, "vy": 0.0, "vyaw": 0.0},
        }
        self.events = []
        self.frozen = True
        self.navigation_authorized = False
        self.published_path = None
        self.authorization_ok = True

    def get_state(self):
        return dict(self.state)

    def publish_pct_path(self, goal_id, points, bundle_sha):
        self.events.append(("path", goal_id, bundle_sha))
        self.published_path = type(
            "PublishedPath", (), {"goal_id": goal_id, "points": points}
        )()
        return True

    def authorize_navigation(self, goal_id, bundle_sha):
        self.events.append(("authorize", goal_id, bundle_sha))
        self.navigation_authorized = self.authorization_ok
        return self.authorization_ok

    def heartbeat_navigation(self, goal_id, bundle_sha):
        self.events.append(("heartbeat", goal_id, bundle_sha))
        return self.authorization_ok

    def revoke_navigation(self):
        self.events.append(("revoke",))
        self.navigation_authorized = False

    def set_scan_frozen(self, frozen):
        self.events.append(("freeze", bool(frozen)))
        self.frozen = bool(frozen)
        return not (not frozen and not self.navigation_authorized)

    def manual_command(self, vx, vy, vyaw):
        self.events.append(("zero", vx, vy, vyaw))
        return True


def create_bundle(tmp_path, bundle_id="site-001"):
    maps = tmp_path / "maps"
    root = maps / "bundles" / bundle_id
    root.mkdir(parents=True)
    (root / "MID360.pcd").write_bytes(b"pcd")
    manifest = root / "bundle_manifest.json"
    manifest.write_text(
        json.dumps({"schema_version": 2, "bundle_id": bundle_id}),
        encoding="utf-8",
    )
    digest = hashlib.sha256(manifest.read_bytes()).hexdigest()
    (maps / "active.json").write_text(
        json.dumps({"active_bundle": bundle_id}), encoding="utf-8"
    )
    return maps, digest


async def reachable_planner(start, target, bundle):
    return {
        "status": "reachable",
        "bundle_sha256": bundle["sha256"],
        "route": {
            "points": [list(start), list(target)],
            "sha256": "c" * 64,
        },
    }


def manager_for(tmp_path, *, planner=reachable_planner, lease=True, timeout=0.1):
    maps, digest = create_bundle(tmp_path)
    ros = FakeRos()
    clock = FakeClock()
    lease_state = [lease]
    manager = NavigationManager(
        maps_dir=maps,
        runtime_dir=tmp_path / "runtime",
        ros_adapter=ros,
        planner=planner,
        lease_check=lambda: lease_state[0],
        clock=clock,
        planner_timeout_sec=timeout,
        process_launcher=lambda name, command: FakeProcess(),
    )
    return manager, ros, clock, lease_state, digest


def ready_manager(tmp_path, **kwargs):
    manager, ros, clock, lease, digest = manager_for(tmp_path, **kwargs)
    asyncio.run(manager.start(active_bundle="site-001"))
    manager.mark_localized(digest)
    manager.mark_scan_healthy()
    assert manager.status()["phase"] == "NAV_READY"
    return manager, ros, clock, lease, digest


def test_happy_path_is_frozen_until_exact_preview_confirmation(tmp_path):
    manager, ros, _clock, _lease, digest = manager_for(tmp_path)
    assert manager.status()["phase"] == "IDLE"

    started = asyncio.run(manager.start(active_bundle="site-001"))
    assert started["phase"] == "STARTING_3D_STACK"
    assert set(started["processes"]) == {"localization", "scan"}
    manager.mark_localized(digest)
    manager.mark_scan_healthy()
    assert manager.status()["phase"] == "NAV_READY"

    preview = asyncio.run(manager.preview_goal([1.0, 2.0, 0.5]))
    assert preview["phase"] == "GOAL_DRAFT"
    assert preview["route_sha256"] == "c" * 64
    assert ros.frozen and not ros.navigation_authorized
    assert ros.published_path is None

    goal = asyncio.run(
        manager.confirm_goal(
            preview["route_id"], preview["route_sha256"], preview["bundle_sha256"]
        )
    )
    assert goal["phase"] == "NAVIGATING"
    assert ros.published_path.goal_id == goal["goal_id"]
    assert ros.navigation_authorized and not ros.frozen

    arrived = manager.mark_arrived(goal["goal_id"])
    assert arrived["phase"] == "ARRIVED"
    assert ros.frozen and not ros.navigation_authorized


@pytest.mark.parametrize(
    "mutation,code",
    [
        (lambda ros, lease: lease.__setitem__(0, False), "control_lease_required"),
        (lambda ros, lease: ros.state.__setitem__("estop_latched", True), "estop_latched"),
        (lambda ros, lease: ros.state.__setitem__("last_ack_age_sec", 2.0), "stale_ack"),
        (lambda ros, lease: ros.state.__setitem__("tf_ready", False), "localization_stale"),
        (lambda ros, lease: ros.state.__setitem__("nav_publisher_count", 2), "duplicate_cmd_vel_publisher"),
        (lambda ros, lease: ros.state["velocity"].__setitem__("vx", 0.1), "robot_not_stopped"),
    ],
)
def test_preview_rejects_failed_motion_gate(tmp_path, mutation, code):
    manager, ros, _clock, lease, _digest = ready_manager(tmp_path)
    mutation(ros, lease)

    with pytest.raises(NavigationError) as captured:
        asyncio.run(manager.preview_goal([1.0, 2.0, 0.5]))

    assert captured.value.code == code
    assert ros.frozen and not ros.navigation_authorized


def test_wrong_map_sha_and_stale_scan_never_reach_nav_ready(tmp_path):
    manager, _ros, _clock, _lease, _digest = manager_for(tmp_path / "wrong-map")
    asyncio.run(manager.start(active_bundle="site-001"))

    with pytest.raises(NavigationError) as captured:
        manager.mark_localized("b" * 64)
    assert captured.value.code == "map_changed"

    manager, _ros, clock, _lease, _digest = ready_manager(tmp_path / "stale-scan")
    clock.advance(1.01)
    with pytest.raises(NavigationError) as captured:
        asyncio.run(manager.preview_goal([1.0, 2.0, 0.5]))
    assert captured.value.code == "scan_stale"


def test_pct_timeout_and_unreachable_leave_navigation_frozen(tmp_path):
    async def slow(*_args):
        await asyncio.sleep(0.05)

    manager, ros, _clock, _lease, _digest = ready_manager(
        tmp_path / "timeout", planner=slow, timeout=0.01
    )
    with pytest.raises(NavigationError) as captured:
        asyncio.run(manager.preview_goal([1.0, 2.0, 0.5]))
    assert captured.value.code == "pct_timeout"
    assert manager.status()["phase"] == "NAV_READY"
    assert ros.frozen and not ros.navigation_authorized

    async def unreachable(_start, _target, bundle):
        return {"status": "unreachable", "bundle_sha256": bundle["sha256"], "route": None}

    manager, ros, _clock, _lease, _digest = ready_manager(
        tmp_path / "unreachable", planner=unreachable
    )
    with pytest.raises(NavigationError) as captured:
        asyncio.run(manager.preview_goal([1.0, 2.0, 0.5]))
    assert captured.value.code == "goal_unreachable"
    assert ros.published_path is None


def test_late_plan_after_cancel_is_visible_but_never_executable(tmp_path):
    release = asyncio.Event()

    async def controlled(start, target, bundle):
        await release.wait()
        return await reachable_planner(start, target, bundle)

    async def scenario():
        manager, ros, _clock, _lease, digest = manager_for(tmp_path, planner=controlled)
        await manager.start(active_bundle="site-001")
        manager.mark_localized(digest)
        manager.mark_scan_healthy()
        pending = asyncio.create_task(manager.preview_goal([1.0, 2.0, 0.5]))
        await asyncio.sleep(0)
        assert manager.status()["phase"] == "PREVIEWING"
        await manager.cancel()
        release.set()
        result = await pending
        assert result["valid"] is False
        assert result["code"] == "preview_invalidated"
        assert ros.published_path is None
        assert ros.frozen and not ros.navigation_authorized

    asyncio.run(scenario())


def test_preview_is_invalidated_when_control_lease_moves_to_another_session(tmp_path):
    release = asyncio.Event()
    lease_identity = ["session-a"]

    async def controlled(start, target, bundle):
        await release.wait()
        return await reachable_planner(start, target, bundle)

    async def scenario():
        manager, ros, _clock, _lease, digest = manager_for(tmp_path, planner=controlled)
        manager._lease_check = lambda: lease_identity[0]
        await manager.start(active_bundle="site-001")
        manager.mark_localized(digest)
        manager.mark_scan_healthy()
        pending = asyncio.create_task(manager.preview_goal([1.0, 2.0, 0.5]))
        await asyncio.sleep(0)
        lease_identity[0] = "session-b"
        release.set()
        result = await pending
        assert result["valid"] is False
        assert manager.status()["phase"] == "SAFE_STOP"
        assert ros.frozen and not ros.navigation_authorized

    asyncio.run(scenario())


@pytest.mark.parametrize(
    "mutation",
    [
        lambda manager, ros, lease: lease.__setitem__(0, False),
        lambda manager, ros, lease: ros.state.__setitem__("estop_latched", True),
        lambda manager, ros, lease: ros.state.__setitem__("control_ready", False),
        lambda manager, ros, lease: manager.mark_localization_lost(),
        lambda manager, ros, lease: manager.mark_scan_stale(),
        lambda manager, ros, lease: manager.invalidate_active_bundle(),
        lambda manager, ros, lease: manager.invalidate_state(),
    ],
)
def test_state_change_during_preview_invalidates_late_result(tmp_path, mutation):
    release = asyncio.Event()

    async def controlled(start, target, bundle):
        await release.wait()
        return await reachable_planner(start, target, bundle)

    async def scenario():
        manager, ros, _clock, lease, digest = manager_for(tmp_path, planner=controlled)
        await manager.start(active_bundle="site-001")
        manager.mark_localized(digest)
        manager.mark_scan_healthy()
        pending = asyncio.create_task(manager.preview_goal([1.0, 2.0, 0.5]))
        await asyncio.sleep(0)
        mutation(manager, ros, lease)
        release.set()
        result = await pending
        assert result["valid"] is False
        assert manager.status()["phase"] == "SAFE_STOP"
        assert ros.published_path is None
        assert ros.frozen and not ros.navigation_authorized

    asyncio.run(scenario())


def _replace_active_bundle(manager, _ros, _lease):
    (manager.maps_dir / "active.json").write_text(
        json.dumps({"active_bundle": "other-site"}), encoding="utf-8"
    )


@pytest.mark.parametrize(
    "mutation,code",
    [
        (lambda manager, ros, lease: lease.__setitem__(0, False), "control_lease_required"),
        (lambda manager, ros, lease: ros.state.__setitem__("estop_latched", True), "estop_latched"),
        (lambda manager, ros, lease: ros.state.__setitem__("control_ready", False), "stale_ack"),
        (lambda manager, ros, lease: manager.mark_localization_lost(), "localization_stale"),
        (lambda manager, ros, lease: manager.mark_scan_stale(), "scan_stale"),
        (_replace_active_bundle, "map_changed"),
        (lambda manager, ros, lease: manager.invalidate_state(), "state_changed"),
    ],
)
def test_confirmation_race_revokes_and_remains_zero(tmp_path, mutation, code):
    async def scenario():
        manager, ros, _clock, lease, digest = manager_for(tmp_path)
        await manager.start(active_bundle="site-001")
        manager.mark_localized(digest)
        manager.mark_scan_healthy()
        preview = await manager.preview_goal([1.0, 2.0, 0.5])
        pending = asyncio.create_task(
            manager.confirm_goal(
                preview["route_id"], preview["route_sha256"], preview["bundle_sha256"]
            )
        )
        await asyncio.sleep(0)
        mutation(manager, ros, lease)
        with pytest.raises(NavigationError) as captured:
            await pending
        assert captured.value.code == code
        assert manager.status()["phase"] == "SAFE_STOP"
        assert ros.frozen and not ros.navigation_authorized
        assert ("zero", 0.0, 0.0, 0.0) in ros.events

    asyncio.run(scenario())


def test_heartbeat_failure_manual_takeover_and_process_death_fail_closed(tmp_path):
    manager, ros, _clock, _lease, _digest = ready_manager(tmp_path / "heartbeat")
    preview = asyncio.run(manager.preview_goal([1.0, 2.0, 0.5]))
    goal = asyncio.run(
        manager.confirm_goal(
            preview["route_id"], preview["route_sha256"], preview["bundle_sha256"]
        )
    )
    ros.authorization_ok = False
    assert not manager.refresh_navigation_authorization()
    assert manager.status()["phase"] == "SAFE_STOP"

    manager, ros, _clock, _lease, _digest = ready_manager(tmp_path / "manual")
    manager.manual_takeover()
    assert manager.status()["phase"] == "SAFE_STOP"
    assert ros.frozen and not ros.navigation_authorized


def test_navigation_health_failure_stops_before_refreshing_authorization(tmp_path):
    manager, ros, _clock, _lease, _digest = ready_manager(tmp_path)
    preview = asyncio.run(manager.preview_goal([1.0, 2.0, 0.5]))
    asyncio.run(
        manager.confirm_goal(
            preview["route_id"], preview["route_sha256"], preview["bundle_sha256"]
        )
    )
    ros.state["scan_healthy"] = False

    assert not manager.refresh_navigation_authorization()
    assert manager.status()["phase"] == "SAFE_STOP"
    assert ros.frozen and not ros.navigation_authorized

    manager, ros, _clock, _lease, _digest = ready_manager(tmp_path / "process")
    manager._processes["scan"].returncode = 1
    assert manager.status()["phase"] == "FAULT"
    assert ros.frozen and not ros.navigation_authorized


def test_cancel_uses_cancelling_phase_and_stops_only_owned_processes(tmp_path):
    async def scenario():
        manager, ros, _clock, _lease, digest = manager_for(tmp_path)
        await manager.start(active_bundle="site-001")
        manager.mark_localized(digest)
        manager.mark_scan_healthy()
        observed = []

        async def terminate():
            observed.append(manager.status()["phase"])
            manager._processes.clear()

        manager._terminate_owned = terminate
        result = await manager.stop()
        assert observed == ["CANCELLING"]
        assert result["phase"] == "IDLE"
        assert ros.events[-3:] == [
            ("revoke",),
            ("freeze", True),
            ("zero", 0.0, 0.0, 0.0),
        ] or ros.events[-4:] == [
            ("revoke",),
            ("freeze", True),
            ("revoke",),
            ("zero", 0.0, 0.0, 0.0),
        ]

    asyncio.run(scenario())


def test_manager_source_has_no_nav2_or_long_running_service_control():
    source = Path(sys.modules[NavigationManager.__module__].__file__).read_text(
        encoding="utf-8"
    )
    for forbidden in (
        "nav2",
        "NavigateToPose",
        "pointcloud_to_laserscan",
        "go2-motion-sender.service",
        "livox_ros_driver2",
        "pkill",
    ):
        assert forbidden.lower() not in source.lower()
