import asyncio
from functools import wraps
import importlib
import importlib.util
import inspect
from pathlib import Path
import sys

from aiohttp import CookieJar, WSServerHandshakeError
from aiohttp.test_utils import TestClient, TestServer
import pytest


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_ROOT))

from go2_web_console.console_core import (  # noqa: E402
    ConsolePolicy,
    ConsolePolicyConfig,
    hash_password,
)
from go2_web_console.navigation_service import NavigationError  # noqa: E402


class FakeClock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


class FakeRosAdapter:
    def __init__(self):
        self.state_data = {
            "battery_percent": 76,
            "control_ready": True,
            "gateway_link": "online",
            "motion_mode": "idle",
            "velocity": {"vx": 0.0, "vy": 0.0, "vyaw": 0.0},
            "odometry": {"x": 1.0, "y": 2.0, "z": 0.2, "yaw": 0.3},
            "localization_ready": True,
            "tf_ready": True,
            "scan_healthy": True,
            "nav_publisher_count": 1,
            "active_source": "idle",
            "estop_latched": False,
            "posture": "unknown",
            "block_reason": None,
        }
        self.calls = []

    def get_state(self):
        return dict(self.state_data)

    async def stand_up(self):
        self.calls.append(("stand_up",))
        return True

    async def stand_down(self):
        self.calls.append(("stand_down",))
        return True

    async def recovery_stand(self):
        self.calls.append(("recovery_stand",))
        return True

    async def emergency_stop(self):
        self.calls.append(("emergency_stop",))
        self.state_data["estop_latched"] = True
        return True

    async def reset_emergency_stop(self):
        self.calls.append(("reset_emergency_stop",))
        self.state_data["estop_latched"] = False
        return True

    async def set_posture(self, posture):
        self.calls.append(("set_posture", posture))
        self.state_data["posture"] = "standing" if posture == "stand" else "lying"
        return True

    async def manual_command(self, vx, vy, vyaw):
        self.calls.append(("manual", vx, vy, vyaw))
        self.state_data["velocity"] = {"vx": vx, "vy": vy, "vyaw": vyaw}
        return True

    async def cancel_navigation(self):
        self.calls.append(("cancel_navigation",))
        return True

    async def set_initial_pose(self, x, y, yaw):
        self.calls.append(("set_initial_pose", x, y, yaw))
        return True


class FakeMappingManager:
    def __init__(self):
        self.calls = []
        self._navigation_start = lambda _bundle: None
        self.state = {
            "mapping_running": False,
            "mapping_owned": False,
            "lidar_running": True,
            "session_pcd": None,
            "last_pcd": None,
            "message": "ready",
            "pointclouds": [],
            "maps": [],
            "active_bundle": None,
        }

    def status(self):
        self.calls.append(("status",))
        return dict(self.state)

    async def start(self, *, nav_active=False):
        self.calls.append(("start", nav_active))
        self.state["mapping_running"] = True
        self.state["mapping_owned"] = True
        self.state["session_pcd"] = "map.pcd"
        return dict(self.state)

    async def stop_build_and_activate(self):
        self.calls.append(("stop_build_and_activate",))
        self.state.update(
            mapping_running=False,
            mapping_owned=False,
            active_bundle="site-001",
            phase="nav_ready_pending",
        )
        result = self._navigation_start("site-001")
        if inspect.isawaitable(result):
            await result
        return dict(self.state)

    def map_bundle(self, map_name):
        self.calls.append(("map_bundle", map_name))
        return b"PK-map-bundle"


class FakeNavigationManager:
    def __init__(self):
        self.calls = []
        self.state = {
            "phase": "NAV_READY",
            "running": False,
            "ready": True,
            "stack_ready": True,
            "localized": True,
            "active_bundle": "site-001",
            "bundle_sha256": "a" * 64,
            "processes": {"localization": True, "scan": True},
            "last_error": None,
        }
        self.preview = {
            "phase": "GOAL_DRAFT",
            "valid": True,
            "route_id": "route-1",
            "route_sha256": "c" * 64,
            "bundle_sha256": "a" * 64,
            "target": [1.0, 2.0, 0.4],
            "points": [[0.0, 0.0, 0.2], [1.0, 2.0, 0.4]],
        }

    def status(self):
        return dict(self.state)

    def require_ready(self):
        if not self.state["ready"]:
            raise NavigationError(
                "3D navigation is not ready", code="navigation_not_ready"
            )

    def require_stack_ready(self):
        if not self.state["stack_ready"]:
            raise NavigationError("3D stack is not ready", code="navigation_not_ready")

    def mark_localized(self, bundle_sha):
        self.calls.append(("mark_localized", bundle_sha))
        self.state["localized"] = True
        self.state["ready"] = True
        return dict(self.state)

    def mark_scan_healthy(self):
        self.calls.append(("mark_scan_healthy",))
        if self.state["localized"]:
            self.state.update(phase="NAV_READY", ready=True)
        return dict(self.state)

    async def start(self, active_bundle):
        self.calls.append(("start", active_bundle))
        self.state["phase"] = "STARTING_3D_STACK"
        self.state["running"] = True
        self.state["ready"] = False
        self.state["active_bundle"] = active_bundle
        return dict(self.state)

    async def preview_goal(self, target):
        self.calls.append(("preview_goal", target))
        self.state["phase"] = "GOAL_DRAFT"
        return dict(self.preview)

    async def confirm_goal(self, route_id, route_sha, bundle_sha):
        self.calls.append(("confirm_goal", route_id, route_sha, bundle_sha))
        if (route_id, route_sha, bundle_sha) != (
            self.preview["route_id"],
            self.preview["route_sha256"],
            self.preview["bundle_sha256"],
        ):
            raise NavigationError("Preview confirmation is stale", code="stale_preview")
        self.state["phase"] = "NAVIGATING"
        return {
            "phase": "NAVIGATING",
            "goal_id": "goal-1",
            "route_sha256": route_sha,
            "bundle_sha256": bundle_sha,
        }

    async def cancel(self):
        self.calls.append(("cancel",))
        self.state["phase"] = "NAV_READY"
        return dict(self.state)

    def manual_takeover(self):
        self.calls.append(("manual_takeover",))
        self.state["phase"] = "SAFE_STOP"
        return dict(self.state)

    def refresh_navigation_authorization(self):
        self.calls.append(("refresh_navigation_authorization",))
        return True

    async def stop(self):
        self.calls.append(("stop",))
        self.state["phase"] = "IDLE"
        self.state["running"] = False
        self.state["ready"] = False
        return dict(self.state)


def load_server():
    spec = importlib.util.find_spec("go2_web_console.console_server")
    if spec is None:
        pytest.fail("console_server module is missing")
    return importlib.import_module("go2_web_console.console_server")


def async_test(function):
    @wraps(function)
    def run():
        return asyncio.run(function())

    return run


def make_app(
    module,
    *,
    clock=None,
    ros=None,
    mapping=None,
    navigation=None,
    rate_limit=100,
    max_body=4096,
):
    clock = clock or FakeClock()
    ros = ros or FakeRosAdapter()
    navigation = navigation or FakeNavigationManager()
    policy = ConsolePolicy(
        config=ConsolePolicyConfig(
            username="operator",
            password_hash=hash_password(
                "test-password-123",
                salt=b"0123456789abcdef",
                n=1024,
            ),
            session_idle_timeout_sec=60.0,
            session_absolute_timeout_sec=120.0,
            lease_timeout_sec=2.0,
            manual_timeout_sec=0.2,
        ),
        clock=clock,
        token_source=iter(
            [
                "session-one-opaque-value",
                "csrf-one-opaque-value",
                "session-two-opaque-value",
                "csrf-two-opaque-value",
            ]
        ).__next__,
    )
    config = module.ConsoleServerConfig(
        api_rate_limit=rate_limit,
        api_rate_window_sec=1.0,
        max_request_body_bytes=max_body,
        watchdog_interval_sec=60.0,
        websocket_state_interval_sec=0.01,
    )
    app = module.create_app(
        policy=policy,
        ros_adapter=ros,
        config=config,
        mapping_manager=mapping,
        navigation_manager=navigation,
    )
    return app, ros, clock


async def login(client, *, username="operator", password="test-password-123"):
    response = await client.post(
        "/api/login",
        json={"username": username, "password": password},
    )
    data = await response.json()
    if response.status < 400 and set(data) == {"ok", "code", "message", "data"}:
        return response, data["data"]
    return response, data


@async_test
async def test_unauthenticated_api_and_websocket_are_rejected():
    module = load_server()
    app, _ros, _clock = make_app(module)
    async with TestClient(TestServer(app), cookie_jar=CookieJar(unsafe=True)) as client:
        response = await client.get("/api/state")
        assert response.status == 401
        with pytest.raises(WSServerHandshakeError) as error:
            await client.ws_connect("/ws/state")
        assert error.value.status == 401
        with pytest.raises(WSServerHandshakeError) as ros_error:
            await client.ws_connect("/ws/ros")
        assert ros_error.value.status == 401


@async_test
async def test_readonly_ros_websocket_rejects_cross_origin_before_upstream():
    module = load_server()
    app, _ros, _clock = make_app(module)
    async with TestClient(TestServer(app), cookie_jar=CookieJar(unsafe=True)) as client:
        await login(client)
        with pytest.raises(WSServerHandshakeError) as error:
            await client.ws_connect(
                "/ws/ros", headers={"Origin": "http://malicious.example"}
            )
        assert error.value.status == 403


@async_test
async def test_login_is_generic_and_sets_http_only_strict_cookie():
    module = load_server()
    app, _ros, _clock = make_app(module)
    async with TestClient(TestServer(app), cookie_jar=CookieJar(unsafe=True)) as client:
        bad_user, bad_user_data = await login(client, username="wrong")
        bad_password, bad_password_data = await login(client, password="wrong")
        assert bad_user.status == bad_password.status == 401
        assert bad_user_data == bad_password_data == {
            "ok": False,
            "code": "authentication_required",
            "message": "invalid credentials",
            "data": {},
        }

        response, data = await login(client)
        cookie = response.headers["Set-Cookie"]
        assert response.status == 200
        assert data["csrf_token"]
        assert "HttpOnly" in cookie
        assert "SameSite=Strict" in cookie
        assert "Secure" not in cookie


@async_test
async def test_state_changes_require_csrf_token():
    module = load_server()
    app, _ros, _clock = make_app(module)
    async with TestClient(TestServer(app), cookie_jar=CookieJar(unsafe=True)) as client:
        _response, data = await login(client)
        missing = await client.post("/api/control/acquire")
        wrong = await client.post(
            "/api/control/acquire", headers={"X-CSRF-Token": "wrong"}
        )
        correct = await client.post(
            "/api/control/acquire",
            headers={"X-CSRF-Token": data["csrf_token"]},
        )
        assert missing.status == wrong.status == 403
        assert correct.status == 200


@async_test
async def test_single_control_lease_conflicts_and_can_be_released():
    module = load_server()
    app, _ros, _clock = make_app(module)
    server = TestServer(app)
    first = TestClient(server, cookie_jar=CookieJar(unsafe=True))
    second = TestClient(server, cookie_jar=CookieJar(unsafe=True))
    await first.start_server()
    await second.start_server()
    try:
        _, first_login = await login(first)
        _, second_login = await login(second)
        first_headers = {"X-CSRF-Token": first_login["csrf_token"]}
        second_headers = {"X-CSRF-Token": second_login["csrf_token"]}

        assert (await first.post("/api/control/acquire", headers=first_headers)).status == 200
        assert (await second.post("/api/control/acquire", headers=second_headers)).status == 409
        assert (await first.post("/api/control/release", headers=first_headers)).status == 200
        assert (await second.post("/api/control/acquire", headers=second_headers)).status == 200
    finally:
        await first.close()
        await second.close()


@async_test
async def test_arm_endpoints_are_removed_and_cancel_navigation_remains():
    module = load_server()
    navigation = FakeNavigationManager()
    app, _ros, _clock = make_app(module, navigation=navigation)
    async with TestClient(TestServer(app), cookie_jar=CookieJar(unsafe=True)) as client:
        _, data = await login(client)
        headers = {"X-CSRF-Token": data["csrf_token"]}
        await client.post("/api/control/acquire", headers=headers)

        assert (await client.post("/api/arm", headers=headers)).status == 405
        assert (await client.post("/api/disarm", headers=headers)).status == 405
        assert (
            await client.post("/api/navigation/cancel", headers=headers)
        ).status == 200
        assert ("cancel",) in navigation.calls


@async_test
async def test_normalized_control_api_uses_gateway_services_and_removes_recovery():
    module = load_server()
    app, ros, _clock = make_app(module)
    async with TestClient(TestServer(app), cookie_jar=CookieJar(unsafe=True)) as client:
        _, login_data = await login(client)
        headers = {"X-CSRF-Token": login_data["csrf_token"]}
        await client.post("/api/control/acquire", headers=headers)

        stand = await client.post(
            "/api/control/posture", headers=headers, json={"posture": "stand"}
        )
        lie = await client.post(
            "/api/control/posture",
            headers=headers,
            json={"posture": "lie", "confirm": True},
        )
        emergency = await client.post(
            "/api/control/emergency-stop", headers=headers
        )

        assert stand.status == lie.status == emergency.status == 200
        assert set((await stand.json())) == {"ok", "code", "message", "data"}
        assert [call for call in ros.calls if call[0] != "manual"][-3:] == [
            ("set_posture", "stand"),
            ("set_posture", "lie"),
            ("emergency_stop",),
        ]
        for removed in (
            "/api/stand-up",
            "/api/stand-down",
            "/api/recovery-stand",
            "/api/emergency-stop",
            "/api/manual",
        ):
            assert (await client.post(removed, headers=headers)).status == 405


@async_test
async def test_emergency_stop_and_navigation_cancel_need_auth_but_not_control_lease():
    module = load_server()
    navigation = FakeNavigationManager()
    app, ros, _clock = make_app(module, navigation=navigation)
    async with TestClient(TestServer(app), cookie_jar=CookieJar(unsafe=True)) as client:
        _, login_data = await login(client)
        headers = {"X-CSRF-Token": login_data["csrf_token"]}

        stopped = await client.post(
            "/api/control/emergency-stop", headers=headers
        )
        canceled = await client.post("/api/navigation/cancel", headers=headers)

        assert stopped.status == canceled.status == 200
        assert ("emergency_stop",) in ros.calls
        assert navigation.calls.count(("cancel",)) >= 2


@async_test
async def test_server_rejects_motion_when_gateway_or_localization_is_not_ready():
    module = load_server()
    app, ros, _clock = make_app(module)
    async with TestClient(TestServer(app), cookie_jar=CookieJar(unsafe=True)) as client:
        _, login_data = await login(client)
        headers = {"X-CSRF-Token": login_data["csrf_token"]}
        await client.post("/api/control/acquire", headers=headers)

        cases = (
            ("gateway_link", "offline", "gateway_offline"),
            ("control_ready", False, "control_not_ready"),
            ("localization_ready", False, "localization_not_ready"),
            ("estop_latched", True, "estop_latched"),
        )
        for field, value, expected_code in cases:
            ros.state_data.update(
                gateway_link="online",
                control_ready=True,
                localization_ready=True,
                estop_latched=False,
                block_reason=None,
            )
            ros.state_data[field] = value
            response = await client.post(
                "/api/control/manual",
                headers=headers,
                json={"vx": 0.1, "vy": 0.0, "vyaw": 0.0},
            )
            body = await response.json()
            assert response.status == 409
            assert body["ok"] is False
            assert body["code"] == expected_code


@async_test
async def test_lie_requires_confirmation_and_estop_reset_has_server_gates():
    module = load_server()
    app, ros, _clock = make_app(module)
    async with TestClient(TestServer(app), cookie_jar=CookieJar(unsafe=True)) as client:
        _, login_data = await login(client)
        headers = {"X-CSRF-Token": login_data["csrf_token"]}
        await client.post("/api/control/acquire", headers=headers)

        unconfirmed = await client.post(
            "/api/control/posture", headers=headers, json={"posture": "lie"}
        )
        assert unconfirmed.status == 409
        assert (await unconfirmed.json())["code"] == "confirmation_required"

        ros.state_data["estop_latched"] = True
        navigation = app[module.NAVIGATION_MANAGER_KEY]
        navigation.state["phase"] = "NAVIGATING"
        blocked = await client.post(
            "/api/control/reset-emergency-stop", headers=headers
        )
        assert blocked.status == 409

        navigation.state["phase"] = "NAV_READY"
        reset = await client.post(
            "/api/control/reset-emergency-stop", headers=headers
        )
        assert reset.status == 200
        assert ros.calls[-1] == ("reset_emergency_stop",)


@async_test
async def test_navigation_active_yields_to_manual_and_browser_timeout_sends_zero():
    module = load_server()
    navigation = FakeNavigationManager()
    app, ros, clock = make_app(module, navigation=navigation)
    async with TestClient(TestServer(app), cookie_jar=CookieJar(unsafe=True)) as client:
        _, data = await login(client)
        headers = {"X-CSRF-Token": data["csrf_token"]}
        await client.post("/api/control/acquire", headers=headers)
        navigation.state["phase"] = "NAVIGATING"

        blocked = await client.post(
            "/api/control/manual",
            headers=headers,
            json={"vx": 0.2, "vy": 0.0, "vyaw": 0.0},
        )
        assert blocked.status == 200
        assert ("manual_takeover",) in navigation.calls

        navigation.state["phase"] = "NAV_READY"
        moving = await client.post(
            "/api/control/manual",
            headers=headers,
            json={"vx": 0.2, "vy": 0.0, "vyaw": 0.1},
        )
        assert moving.status == 200
        clock.advance(0.21)
        await app[module.CONSOLE_CONTROLLER_KEY].watchdog_once()
        assert ros.calls[-1] == ("manual", 0.0, 0.0, 0.0)


@async_test
async def test_navigation_and_localization_require_auth_csrf_and_control_lease():
    module = load_server()
    app, _ros, _clock = make_app(module)
    async with TestClient(TestServer(app), cookie_jar=CookieJar(unsafe=True)) as client:
        payload = {"x": 1.0, "y": 2.0, "z": 0.3, "layer": 1}
        endpoint = "/api/navigation/goal/preview"
        assert (await client.post(endpoint, json=payload)).status == 401

        _, data = await login(client)
        assert (await client.post(endpoint, json=payload)).status == 403
        headers = {"X-CSRF-Token": data["csrf_token"]}
        assert (
            await client.post(
                endpoint, headers=headers, json=payload
            )
        ).status == 409
        await client.post("/api/control/acquire", headers=headers)
        assert (
            await client.post(
                endpoint, headers=headers, json=payload
            )
        ).status == 200


@async_test
async def test_mapping_status_requires_login_and_actions_require_control_lease():
    module = load_server()
    mapping = FakeMappingManager()
    app, _ros, _clock = make_app(module, mapping=mapping)
    async with TestClient(TestServer(app), cookie_jar=CookieJar(unsafe=True)) as client:
        assert (await client.get("/api/mapping/status")).status == 401

        _, data = await login(client)
        status = await client.get("/api/mapping/status")
        assert status.status == 200
        assert (await status.json())["data"]["lidar_running"] is True

        assert (await client.post("/api/mapping/start")).status == 403
        headers = {"X-CSRF-Token": data["csrf_token"]}
        assert (await client.post("/api/mapping/start", headers=headers)).status == 409
        await client.post("/api/control/acquire", headers=headers)
        assert (await client.post("/api/mapping/start", headers=headers)).status == 200
        assert (await client.post("/api/mapping/stop", headers=headers)).status == 200
        assert ("start", False) in mapping.calls
        assert ("stop_build_and_activate",) in mapping.calls


@async_test
async def test_mapping_start_refuses_active_navigation_before_manager_action():
    module = load_server()
    navigation = FakeNavigationManager()
    navigation.state.update(phase="NAVIGATING", running=True)
    mapping = FakeMappingManager()
    app, _ros, _clock = make_app(
        module, mapping=mapping, navigation=navigation
    )
    async with TestClient(TestServer(app), cookie_jar=CookieJar(unsafe=True)) as client:
        _, data = await login(client)
        headers = {"X-CSRF-Token": data["csrf_token"]}
        await client.post("/api/control/acquire", headers=headers)
        response = await client.post("/api/mapping/start", headers=headers)
        assert response.status == 409
        assert mapping.calls == []


@async_test
async def test_navigation_system_status_start_and_stop_use_fixed_api():
    module = load_server()
    mapping = FakeMappingManager()
    navigation = FakeNavigationManager()
    app, _ros, _clock = make_app(
        module, mapping=mapping, navigation=navigation
    )
    async with TestClient(TestServer(app), cookie_jar=CookieJar(unsafe=True)) as client:
        assert (await client.get("/api/navigation/system/status")).status == 401
        _, data = await login(client)
        status = await client.get("/api/navigation/system/status")
        assert status.status == 200
        assert (await status.json())["data"]["active_bundle"] == "site-001"

        bundle_id = "site-001"
        assert (
            await client.post(
                "/api/navigation/system/start", json={"active_bundle": bundle_id}
            )
        ).status == 403
        headers = {"X-CSRF-Token": data["csrf_token"]}
        await client.post("/api/control/acquire", headers=headers)
        started = await client.post(
            "/api/navigation/system/start",
            headers=headers,
            json={"active_bundle": bundle_id},
        )
        assert started.status == 200
        stopped = await client.post(
            "/api/navigation/system/stop", headers=headers
        )
        assert stopped.status == 200
        assert ("start", bundle_id) in navigation.calls
        assert ("stop",) in navigation.calls


@async_test
async def test_removed_2d_navigation_speed_api_is_not_available():
    module = load_server()
    navigation = FakeNavigationManager()
    app, _ros, _clock = make_app(module, navigation=navigation)
    async with TestClient(TestServer(app), cookie_jar=CookieJar(unsafe=True)) as client:
        assert (await client.get("/api/navigation/system/speed")).status == 404
        assert (await client.post("/api/navigation/system/speed", json={})).status in {
            404,
            405,
        }


@async_test
async def test_navigation_system_refuses_mapping_and_goal_reports_readiness():
    module = load_server()
    mapping = FakeMappingManager()
    mapping.state["mapping_running"] = True
    navigation = FakeNavigationManager()
    navigation.state["ready"] = False
    app, _ros, _clock = make_app(
        module, mapping=mapping, navigation=navigation
    )
    async with TestClient(TestServer(app), cookie_jar=CookieJar(unsafe=True)) as client:
        _, data = await login(client)
        headers = {"X-CSRF-Token": data["csrf_token"]}
        await client.post("/api/control/acquire", headers=headers)
        response = await client.post(
            "/api/navigation/system/start",
            headers=headers,
            json={"active_bundle": "site-001"},
        )
        assert response.status == 409
        assert (await response.json())["code"] == "mapping_active"
        assert navigation.calls == []

        goal = await client.post(
            "/api/navigation/goal/preview",
            headers=headers,
            json={"x": 1.0, "y": 2.0, "z": 0.2, "layer": 1},
        )
        assert goal.status == 409
        assert (await goal.json())["code"] == "navigation_not_ready"


@async_test
async def test_mapping_start_refuses_running_navigation_system():
    module = load_server()
    mapping = FakeMappingManager()
    navigation = FakeNavigationManager()
    navigation.state["running"] = True
    app, _ros, _clock = make_app(
        module, mapping=mapping, navigation=navigation
    )
    async with TestClient(TestServer(app), cookie_jar=CookieJar(unsafe=True)) as client:
        _, data = await login(client)
        headers = {"X-CSRF-Token": data["csrf_token"]}
        await client.post("/api/control/acquire", headers=headers)
        response = await client.post("/api/mapping/start", headers=headers)
        assert response.status == 409
        assert "3D stack" in (await response.json())["message"]
        assert mapping.calls == []


@async_test
async def test_web_generated_map_bundle_requires_login_and_uses_fixed_map_name():
    module = load_server()
    mapping = FakeMappingManager()
    app, _ros, _clock = make_app(module, mapping=mapping)
    path = "/api/mapping/maps/MID360_web_20260803_103915_map.yaml/bundle"
    async with TestClient(TestServer(app), cookie_jar=CookieJar(unsafe=True)) as client:
        assert (await client.get(path)).status == 401
        await login(client)

        response = await client.get(path)

        assert response.status == 200
        assert response.content_type == "application/zip"
        assert await response.read() == b"PK-map-bundle"
        assert "MID360_web_20260803_103915_map.zip" in response.headers[
            "Content-Disposition"
        ]
        assert mapping.calls == [
            ("map_bundle", "MID360_web_20260803_103915_map.yaml")
        ]


@async_test
async def test_confirmed_route_waypoint_and_initialpose_operations():
    module = load_server()
    app, ros, _clock = make_app(module)
    async with TestClient(TestServer(app), cookie_jar=CookieJar(unsafe=True)) as client:
        _, data = await login(client)
        headers = {"X-CSRF-Token": data["csrf_token"]}
        await client.post("/api/control/acquire", headers=headers)

        route = {
            "route_id": "route-1",
            "route_sha256": "c" * 64,
            "bundle_sha256": "a" * 64,
        }
        assert (
            await client.post(
                "/api/navigation/waypoints",
                headers=headers,
                json={"routes": [route]},
            )
        ).status == 200
        navigation = app[module.NAVIGATION_MANAGER_KEY]
        navigation.state.update(phase="NAV_READY", ready=True)
        assert (
            await client.post(
                "/api/localization/initialpose",
                headers=headers,
                json={"x": 1.25, "y": -0.5, "yaw": 1.2},
            )
        ).status == 200
        assert ("confirm_goal", "route-1", "c" * 64, "a" * 64) in navigation.calls
        assert ("set_initial_pose", 1.25, -0.5, 1.2) in ros.calls


@async_test
async def test_3d_goal_and_confirmed_route_validation_rejects_bad_values():
    module = load_server()
    app, _ros, _clock = make_app(module)
    async with TestClient(TestServer(app), cookie_jar=CookieJar(unsafe=True)) as client:
        _, data = await login(client)
        headers = {"X-CSRF-Token": data["csrf_token"]}
        await client.post("/api/control/acquire", headers=headers)

        invalid_goals = (
            {"x": "nan", "y": 0.0, "z": 0.0, "layer": 0},
            {"x": 0.0, "y": 0.0, "z": float("inf"), "layer": 0},
            {"x": 0.0, "y": 0.0, "z": 0.0, "layer": -1},
        )
        for payload in invalid_goals:
            response = await client.post(
                "/api/navigation/goal/preview", headers=headers, json=payload
            )
            assert response.status == 400

        empty = await client.post(
            "/api/navigation/waypoints",
            headers=headers,
            json={"routes": []},
        )
        oversized = await client.post(
            "/api/navigation/waypoints",
            headers=headers,
            json={"routes": [{}, {}]},
        )
        assert empty.status == oversized.status == 400


@async_test
async def test_logout_and_websocket_disconnect_release_and_stop():
    module = load_server()
    app, ros, _clock = make_app(module)
    async with TestClient(TestServer(app), cookie_jar=CookieJar(unsafe=True)) as client:
        _, data = await login(client)
        headers = {"X-CSRF-Token": data["csrf_token"]}
        await client.post("/api/control/acquire", headers=headers)
        websocket = await client.ws_connect("/ws/state")
        await websocket.receive_json()
        await websocket.close()
        await asyncio.sleep(0.02)
        await app[module.CONSOLE_CONTROLLER_KEY].watchdog_once()
        assert ros.calls[-1] == ("manual", 0.0, 0.0, 0.0)

        # Log in again because disconnect releases control, but not authentication.
        await client.post("/api/control/acquire", headers=headers)
        response = await client.post("/api/logout", headers=headers)
        assert response.status == 200
        await app[module.CONSOLE_CONTROLLER_KEY].watchdog_once()
        assert ros.calls[-1] == ("manual", 0.0, 0.0, 0.0)


@async_test
async def test_api_rate_and_request_body_limits():
    module = load_server()
    app, _ros, _clock = make_app(module, rate_limit=2, max_body=512)
    async with TestClient(TestServer(app), cookie_jar=CookieJar(unsafe=True)) as client:
        first = await client.get("/api/state")
        second = await client.get("/api/state")
        limited = await client.get("/api/state")
        assert first.status == second.status == 401
        assert limited.status == 429

    app2, _ros2, _clock2 = make_app(module, max_body=128)
    async with TestClient(TestServer(app2), cookie_jar=CookieJar(unsafe=True)) as client:
        oversized = await client.post(
            "/api/login",
            data="x" * 1024,
            headers={"Content-Type": "application/json"},
        )
        assert oversized.status == 413


@async_test
async def test_pct_preview_and_exact_confirmation_require_auth_csrf_and_lease():
    module = load_server()
    navigation = FakeNavigationManager()
    app, ros, _clock = make_app(module, navigation=navigation)
    async with TestClient(TestServer(app), cookie_jar=CookieJar(unsafe=True)) as client:
        payload = {"x": 1.0, "y": 2.0, "z": 0.4, "layer": 2}
        assert (await client.post("/api/navigation/goal/preview", json=payload)).status == 401
        _, login_data = await login(client)
        headers = {"X-CSRF-Token": login_data["csrf_token"]}
        assert (await client.post("/api/navigation/goal/preview", json=payload)).status == 403
        assert (
            await client.post(
                "/api/navigation/goal/preview", headers=headers, json=payload
            )
        ).status == 409

        await client.post("/api/control/acquire", headers=headers)
        preview_response = await client.post(
            "/api/navigation/goal/preview", headers=headers, json=payload
        )
        assert preview_response.status == 200
        preview_body = await preview_response.json()
        assert preview_body["code"] == "goal_preview_ready"
        preview = preview_body["data"]
        assert preview["layer"] == 2
        assert navigation.calls[-1] == ("preview_goal", [1.0, 2.0, 0.4])
        assert not any(call[0] in {"publish", "authorize", "unfreeze"} for call in ros.calls)

        stale = await client.post(
            "/api/navigation/goal",
            headers=headers,
            json={
                "route_id": preview["route_id"],
                "route_sha256": "d" * 64,
                "bundle_sha256": preview["bundle_sha256"],
            },
        )
        assert stale.status == 409
        assert (await stale.json())["code"] == "stale_preview"

        confirmed = await client.post(
            "/api/navigation/goal",
            headers=headers,
            json={
                "route_id": preview["route_id"],
                "route_sha256": preview["route_sha256"],
                "bundle_sha256": preview["bundle_sha256"],
            },
        )
        assert confirmed.status == 200
        assert (await confirmed.json())["code"] == "navigation_started"


@async_test
async def test_mapping_stop_builds_activates_and_starts_3d_stack_without_convert_api():
    module = load_server()
    mapping = FakeMappingManager()
    navigation = FakeNavigationManager()
    app, _ros, _clock = make_app(
        module, mapping=mapping, navigation=navigation
    )
    async with TestClient(TestServer(app), cookie_jar=CookieJar(unsafe=True)) as client:
        _, login_data = await login(client)
        headers = {"X-CSRF-Token": login_data["csrf_token"]}
        await client.post("/api/control/acquire", headers=headers)

        stopped = await client.post("/api/mapping/stop", headers=headers)
        assert stopped.status == 200
        assert (await stopped.json())["code"] == "navigation_ready"
        assert ("stop_build_and_activate",) in mapping.calls
        assert ("start", "site-001") in navigation.calls
        await app[module.CONSOLE_CONTROLLER_KEY].watchdog_once()
        assert ("mark_localized", "a" * 64) in navigation.calls
        assert ("mark_scan_healthy",) in navigation.calls
        assert navigation.state["phase"] == "NAV_READY"
        assert (await client.post("/api/mapping/convert", headers=headers)).status in {
            404,
            405,
        }


@async_test
async def test_logout_and_expired_lease_cancel_navigation_to_safe_stop():
    module = load_server()
    navigation = FakeNavigationManager()
    navigation.state["phase"] = "NAVIGATING"
    app, _ros, clock = make_app(module, navigation=navigation)
    async with TestClient(TestServer(app), cookie_jar=CookieJar(unsafe=True)) as client:
        _, login_data = await login(client)
        headers = {"X-CSRF-Token": login_data["csrf_token"]}
        await client.post("/api/control/acquire", headers=headers)
        response = await client.post("/api/logout", headers=headers)
        assert response.status == 200
        assert ("cancel",) in navigation.calls

    navigation = FakeNavigationManager()
    navigation.state["phase"] = "NAVIGATING"
    app, _ros, clock = make_app(module, navigation=navigation)
    async with TestClient(TestServer(app), cookie_jar=CookieJar(unsafe=True)) as client:
        _, login_data = await login(client)
        headers = {"X-CSRF-Token": login_data["csrf_token"]}
        await client.post("/api/control/acquire", headers=headers)
        clock.advance(2.01)
        await app[module.CONSOLE_CONTROLLER_KEY].watchdog_once()
        assert ("cancel",) in navigation.calls


@async_test
async def test_non_holder_disconnect_does_not_cancel_another_sessions_navigation():
    module = load_server()
    navigation = FakeNavigationManager()
    navigation.state["phase"] = "NAVIGATING"
    app, _ros, _clock = make_app(module, navigation=navigation)
    policy = app[module.CONSOLE_POLICY_KEY]
    holder = policy.login("operator", "test-password-123")
    observer = policy.login("operator", "test-password-123")
    policy.acquire_control(holder.session_id)

    await app[module.CONSOLE_CONTROLLER_KEY].disconnect(observer.session_id)

    assert policy.holds_control(holder.session_id)
    assert ("cancel",) not in navigation.calls
