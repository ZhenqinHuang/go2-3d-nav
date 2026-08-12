"""Authenticated aiohttp backend for the trusted-LAN Go2 console."""

from __future__ import annotations

import argparse
import asyncio
from collections import defaultdict, deque
from dataclasses import dataclass
import inspect
import json
import math
import os
from pathlib import Path
import time
from typing import Callable, Optional

from aiohttp import ClientSession, WSMsgType, web

from .console_core import (
    AuthenticationError,
    ConsolePolicy,
    ConsolePolicyConfig,
    ControlLeaseError,
    ManualControlError,
)
from .readonly_rosbridge import RosbridgePolicyError, filter_client_message
from .mapping_service import MappingError, MappingManager
from .navigation_service import NavigationError, NavigationManager


class CsrfError(PermissionError):
    pass


class ControlSafetyError(PermissionError):
    def __init__(self, code: str, message: str) -> None:
        super().__init__(message)
        self.code = code


def _api_response(
    data=None,
    *,
    ok: bool = True,
    code: str = "ok",
    message: str = "",
    status: int = 200,
):
    return web.json_response(
        {
            "ok": bool(ok),
            "code": str(code),
            "message": str(message),
            "data": {} if data is None else data,
        },
        status=status,
    )


@dataclass(frozen=True)
class ConsoleServerConfig:
    bind_ip: str = "192.168.0.101"
    port: int = 8080
    cookie_name: str = "go2_session"
    api_rate_limit: int = 60
    api_rate_window_sec: float = 1.0
    max_request_body_bytes: int = 16 * 1024
    watchdog_interval_sec: float = 0.05
    websocket_state_interval_sec: float = 0.25
    rosbridge_url: str = "ws://127.0.0.1:9090"
    rosbridge_max_message_bytes: int = 32 * 1024 * 1024


class RateLimiter:
    def __init__(
        self,
        *,
        limit: int,
        window_sec: float,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.limit = max(1, int(limit))
        self.window_sec = float(window_sec)
        self._clock = clock
        self._requests: dict[str, deque[float]] = defaultdict(deque)

    def allow(self, key: str) -> bool:
        now = self._clock()
        requests = self._requests[key]
        while requests and now - requests[0] >= self.window_sec:
            requests.popleft()
        if len(requests) >= self.limit:
            return False
        requests.append(now)
        return True


async def _invoke(method, *args):
    if inspect.iscoroutinefunction(method):
        return await method(*args)
    loop = asyncio.get_running_loop()
    result = await loop.run_in_executor(None, method, *args)
    if inspect.isawaitable(result):
        return await result
    return result


class ConsoleController:
    def __init__(self, policy: ConsolePolicy, ros_adapter, navigation_manager) -> None:
        self.policy = policy
        self.ros_adapter = ros_adapter
        self.navigation_manager = navigation_manager
        self._last_sent_manual = (0.0, 0.0, 0.0)

    async def state(self) -> dict:
        ros_state = await _invoke(self.ros_adapter.get_state)
        navigation_state = await _invoke(self.navigation_manager.status)
        self._sync_nav_policy(navigation_state)
        return {**ros_state, **self.policy.public_state(), "navigation": navigation_state}

    async def posture(self, session_id: str, posture: str) -> bool:
        self.policy.authorize_control_action(session_id)
        state = await self._motion_state()
        self._require_motion_ready(state)
        if self._nav_active(state):
            raise ControlSafetyError(
                "navigation_active", "stop navigation before changing posture"
            )
        if not self._velocity_zero(state):
            raise ControlSafetyError(
                "robot_moving", "robot velocity must be zero before changing posture"
            )
        await self.force_stop()
        return bool(await _invoke(self.ros_adapter.set_posture, posture))

    async def emergency_stop(self, session_id: str) -> bool:
        self.policy.authorize_stop_action(session_id)
        await self.force_stop()
        try:
            await _invoke(self.navigation_manager.cancel)
        except Exception:
            pass
        self.policy.set_nav_active(False)
        return bool(await _invoke(self.ros_adapter.emergency_stop))

    async def reset_emergency_stop(self, session_id: str) -> bool:
        self.policy.authorize_control_action(session_id)
        state = await self._motion_state()
        self._require_gateway_online(state)
        if not bool(state.get("localization_ready", False)):
            raise ControlSafetyError(
                "localization_not_ready", "localization is not ready"
            )
        if self._nav_active(state):
            raise ControlSafetyError(
                "navigation_active", "stop navigation before resetting emergency stop"
            )
        if not self._velocity_zero(state):
            raise ControlSafetyError(
                "robot_moving", "robot velocity must be zero before resetting emergency stop"
            )
        if not bool(state.get("estop_latched", False)):
            raise ControlSafetyError(
                "estop_not_latched", "emergency stop is not latched"
            )
        return bool(await _invoke(self.ros_adapter.reset_emergency_stop))

    async def manual(
        self, session_id: str, vx: float, vy: float, vyaw: float
    ) -> bool:
        ros_state = await _invoke(self.ros_adapter.get_state)
        navigation_state = await _invoke(self.navigation_manager.status)
        self._sync_nav_policy(navigation_state)
        if any(abs(value) > 1e-9 for value in (vx, vy, vyaw)):
            self._require_motion_ready(ros_state)
            if self._nav_active(navigation_state):
                await _invoke(self.navigation_manager.manual_takeover)
                self.policy.set_nav_active(False)
        self.policy.submit_manual(session_id, vx, vy, vyaw)
        command = self.policy.current_manual_command()
        result = bool(await _invoke(self.ros_adapter.manual_command, *command))
        self._last_sent_manual = command
        return result

    async def cancel_navigation(self, session_id: str) -> bool:
        self.policy.authorize_stop_action(session_id)
        await _invoke(self.navigation_manager.cancel)
        self.policy.set_nav_active(False)
        return True

    async def preview_goal(self, session_id: str, target) -> dict:
        self.policy.heartbeat(session_id)
        await _invoke(self.navigation_manager.require_ready)
        result = await self.navigation_manager.preview_goal(target)
        self.policy.set_nav_active(False)
        return result

    async def confirm_goal(
        self, session_id: str, route_id: str, route_sha: str, bundle_sha: str
    ) -> dict:
        self.policy.heartbeat(session_id)
        result = await self.navigation_manager.confirm_goal(
            route_id, route_sha, bundle_sha
        )
        self.policy.set_nav_active(result.get("phase") == "NAVIGATING")
        return result

    async def set_initial_pose(
        self, session_id: str, x: float, y: float, yaw: float
    ) -> bool:
        self.policy.heartbeat(session_id)
        return bool(
            await _invoke(self.ros_adapter.set_initial_pose, x, y, yaw)
        )

    async def release(self, session_id: str, *, logout: bool = False) -> None:
        held_control = self.policy.holds_control(session_id)
        if logout:
            self.policy.logout(session_id)
        else:
            self.policy.release_control(session_id)
        if held_control:
            await _invoke(self.navigation_manager.cancel)
            self.policy.set_nav_active(False)
            await self.force_stop()

    async def disconnect(self, session_id: str) -> None:
        held_control = self.policy.holds_control(session_id)
        self.policy.disconnect(session_id)
        if held_control:
            await _invoke(self.navigation_manager.cancel)
            self.policy.set_nav_active(False)
            await self.force_stop()

    async def force_stop(self) -> None:
        await _invoke(self.ros_adapter.manual_command, 0.0, 0.0, 0.0)
        self._last_sent_manual = (0.0, 0.0, 0.0)

    async def watchdog_once(self) -> None:
        command = self.policy.current_manual_command()
        policy_state = self.policy.public_state()
        lease_held = bool(policy_state["control_lease_held"])
        navigation_state = await _invoke(self.navigation_manager.status)
        ros_state = await _invoke(self.ros_adapter.get_state)
        if navigation_state.get("phase") == "STARTING_3D_STACK":
            if (
                ros_state.get("localization_ready") is True
                and ros_state.get("tf_ready") is True
            ):
                await _invoke(
                    self.navigation_manager.mark_localized,
                    navigation_state.get("bundle_sha256"),
                )
            if ros_state.get("scan_healthy") is True:
                await _invoke(self.navigation_manager.mark_scan_healthy)
            navigation_state = await _invoke(self.navigation_manager.status)
        navigating = self._nav_active(navigation_state)
        if navigating and (
            ros_state.get("localization_ready") is not True
            or ros_state.get("tf_ready") is not True
        ):
            await _invoke(self.navigation_manager.mark_localization_lost)
            self.policy.set_nav_active(False)
        elif navigating and ros_state.get("scan_healthy") is not True:
            await _invoke(self.navigation_manager.mark_scan_stale)
            self.policy.set_nav_active(False)
        elif not lease_held and navigating:
            await _invoke(self.navigation_manager.cancel)
            self.policy.set_nav_active(False)
        elif lease_held and navigating:
            await _invoke(self.navigation_manager.mark_scan_healthy)
            await _invoke(self.navigation_manager.refresh_navigation_authorization)
        if command != self._last_sent_manual:
            await _invoke(self.ros_adapter.manual_command, *command)
            self._last_sent_manual = command

    def _sync_nav_policy(self, state: dict) -> None:
        self.policy.set_nav_active(self._nav_active(state))

    async def _motion_state(self) -> dict:
        state = await _invoke(self.ros_adapter.get_state)
        navigation_state = await _invoke(self.navigation_manager.status)
        self._sync_nav_policy(navigation_state)
        return {**state, "nav_active": self._nav_active(navigation_state)}

    @staticmethod
    def _require_gateway_online(state: dict) -> None:
        if str(state.get("gateway_link", "offline")) != "online":
            raise ControlSafetyError("gateway_offline", "control gateway is offline")

    @classmethod
    def _require_motion_ready(cls, state: dict) -> None:
        cls._require_gateway_online(state)
        if bool(state.get("estop_latched", False)):
            raise ControlSafetyError("estop_latched", "emergency stop is latched")
        if not bool(state.get("control_ready", False)):
            raise ControlSafetyError("control_not_ready", "control gateway is not ready")
        if not bool(state.get("localization_ready", False)):
            raise ControlSafetyError(
                "localization_not_ready", "localization is not ready"
            )

    @staticmethod
    def _nav_active(state: dict) -> bool:
        return bool(state.get("nav_active", False)) or str(
            state.get("phase", "IDLE")
        ).upper() in {"NAVIGATING", "CANCELLING"}

    @staticmethod
    def _velocity_zero(state: dict) -> bool:
        velocity = state.get("velocity") or {}
        return all(
            abs(float(velocity.get(axis, 0.0))) <= 1e-3
            for axis in ("vx", "vy", "vyaw")
        )


CONSOLE_CONTROLLER_KEY = web.AppKey("console_controller", ConsoleController)
CONSOLE_POLICY_KEY = web.AppKey("console_policy", ConsolePolicy)
CONSOLE_CONFIG_KEY = web.AppKey("console_config", ConsoleServerConfig)
MAPPING_MANAGER_KEY = web.AppKey("mapping_manager", MappingManager)
NAVIGATION_MANAGER_KEY = web.AppKey("navigation_manager", NavigationManager)


def create_app(
    *,
    policy: ConsolePolicy,
    ros_adapter,
    config: Optional[ConsoleServerConfig] = None,
    web_dir: Optional[Path] = None,
    mapping_manager: Optional[MappingManager] = None,
    navigation_manager: Optional[NavigationManager] = None,
) -> web.Application:
    config = config or ConsoleServerConfig()
    navigation_manager = navigation_manager or NavigationManager(
        ros_adapter=ros_adapter,
        lease_check=policy.control_lease_identity,
    )
    if mapping_manager is None:
        mapping_manager = MappingManager(navigation_start=navigation_manager.start)
    else:
        mapping_manager._navigation_start = navigation_manager.start
    controller = ConsoleController(policy, ros_adapter, navigation_manager)
    rate_limiter = RateLimiter(
        limit=config.api_rate_limit,
        window_sec=config.api_rate_window_sec,
        clock=policy._clock,
    )

    @web.middleware
    async def error_middleware(request, handler):
        try:
            return await handler(request)
        except AuthenticationError as exc:
            return _api_response(
                ok=False,
                code="authentication_required",
                message=str(exc),
                status=401,
            )
        except CsrfError as exc:
            return _api_response(
                ok=False, code="csrf_required", message=str(exc), status=403
            )
        except ControlSafetyError as exc:
            return _api_response(
                ok=False, code=exc.code, message=str(exc), status=409
            )
        except NavigationError as exc:
            return _api_response(
                ok=False, code=exc.code, message=str(exc), status=409
            )
        except (
            ControlLeaseError,
            ManualControlError,
            MappingError,
        ) as exc:
            return _api_response(
                ok=False,
                code="operation_rejected",
                message=str(exc),
                status=409,
            )
        except (json.JSONDecodeError, TypeError, ValueError) as exc:
            return _api_response(
                ok=False,
                code="invalid_request",
                message=f"invalid request: {exc}",
                status=400,
            )

    @web.middleware
    async def rate_limit_middleware(request, handler):
        if request.path.startswith("/api/"):
            peer = request.remote or "unknown"
            if not rate_limiter.allow(peer):
                return _api_response(
                    ok=False,
                    code="rate_limit_exceeded",
                    message="rate limit exceeded",
                    status=429,
                )
        return await handler(request)

    @web.middleware
    async def security_headers_middleware(request, handler):
        response = await handler(request)
        response.headers["X-Content-Type-Options"] = "nosniff"
        response.headers["X-Frame-Options"] = "DENY"
        response.headers["Referrer-Policy"] = "no-referrer"
        response.headers["Cache-Control"] = "no-store"
        response.headers[
            "Content-Security-Policy"
        ] = "default-src 'self'; connect-src 'self'; style-src 'self'; script-src 'self'"
        return response

    app = web.Application(
        middlewares=[
            error_middleware,
            rate_limit_middleware,
            security_headers_middleware,
        ],
        client_max_size=config.max_request_body_bytes,
    )
    app[CONSOLE_CONTROLLER_KEY] = controller
    app[CONSOLE_POLICY_KEY] = policy
    app[CONSOLE_CONFIG_KEY] = config
    app[MAPPING_MANAGER_KEY] = mapping_manager
    app[NAVIGATION_MANAGER_KEY] = navigation_manager

    def authenticated_session(request) -> str:
        session_id = request.cookies.get(config.cookie_name, "")
        policy.authenticate(session_id)
        return session_id

    def protected_session(request) -> str:
        session_id = authenticated_session(request)
        candidate = request.headers.get("X-CSRF-Token", "")
        if not policy.csrf_matches(session_id, candidate):
            raise CsrfError("valid CSRF token required")
        return session_id

    async def parse_json(request) -> dict:
        data = await request.json()
        if not isinstance(data, dict):
            raise ValueError("JSON body must be an object")
        return data

    def parse_pose(data: dict) -> tuple[float, float, float]:
        values = (
            float(data.get("x", 0.0)),
            float(data.get("y", 0.0)),
            float(data.get("yaw", 0.0)),
        )
        if not all(math.isfinite(value) for value in values):
            raise ValueError("pose values must be finite")
        x, y, yaw = values
        if abs(x) > 10000.0 or abs(y) > 10000.0:
            raise ValueError("pose position is out of range")
        if abs(yaw) > math.pi:
            raise ValueError("pose yaw must be within [-pi, pi]")
        return values

    def parse_3d_goal(data: dict) -> tuple[list[float], int]:
        target = [float(data[name]) for name in ("x", "y", "z")]
        if not all(math.isfinite(value) for value in target):
            raise ValueError("goal x, y and z must be finite")
        layer = data.get("layer")
        if type(layer) is not int or layer < 0:
            raise ValueError("goal layer must be a nonnegative integer")
        return target, layer

    def parse_route_binding(data: dict) -> tuple[str, str, str]:
        values = tuple(
            str(data.get(name, ""))
            for name in ("route_id", "route_sha256", "bundle_sha256")
        )
        if not values[0] or any(len(value) != 64 for value in values[1:]):
            raise ValueError("route_id, route SHA and bundle SHA are required")
        return values

    async def login(request):
        data = await parse_json(request)
        result = policy.login(
            str(data.get("username", "")),
            str(data.get("password", "")),
        )
        response = _api_response(
            {"csrf_token": result.csrf_token}, code="login_succeeded"
        )
        response.set_cookie(
            config.cookie_name,
            result.session_id,
            httponly=True,
            secure=False,
            samesite="Strict",
            path="/",
            max_age=int(policy.config.session_idle_timeout_sec),
        )
        return response

    async def logout(request):
        session_id = protected_session(request)
        await controller.release(session_id, logout=True)
        response = _api_response(code="logout_succeeded")
        response.del_cookie(config.cookie_name, path="/")
        return response

    async def state(request):
        authenticated_session(request)
        return _api_response(await controller.state())

    async def acquire_control(request):
        session_id = protected_session(request)
        policy.acquire_control(session_id)
        return _api_response(code="control_acquired")

    async def release_control(request):
        session_id = protected_session(request)
        await controller.release(session_id)
        return _api_response(code="control_released")

    async def manual(request):
        session_id = protected_session(request)
        data = await parse_json(request)
        success = await controller.manual(
            session_id,
            float(data.get("vx", 0.0)),
            float(data.get("vy", 0.0)),
            float(data.get("vyaw", 0.0)),
        )
        return _api_response(
            {"accepted": success},
            ok=success,
            code="manual_command_accepted" if success else "gateway_no_ack",
            message="manual command accepted" if success else "gateway did not acknowledge command",
            status=200 if success else 503,
        )

    async def cancel_navigation(request):
        session_id = protected_session(request)
        success = await controller.cancel_navigation(session_id)
        return _api_response(
            {"cancelled": success},
            ok=success,
            code="navigation_cancelled" if success else "navigation_cancel_failed",
            message="navigation cancel requested" if success else "navigation cancel failed",
            status=200 if success else 503,
        )

    async def posture(request):
        session_id = protected_session(request)
        data = await parse_json(request)
        requested = str(data.get("posture", "")).lower()
        if requested not in {"stand", "lie"}:
            raise ValueError("posture must be 'stand' or 'lie'")
        if requested == "lie" and data.get("confirm") is not True:
            raise ControlSafetyError(
                "confirmation_required", "lying down requires explicit confirmation"
            )
        success = await controller.posture(session_id, requested)
        return _api_response(
            {"posture": requested},
            ok=success,
            code="posture_acknowledged" if success else "gateway_no_ack",
            message=f"{requested} command acknowledged" if success else "gateway did not acknowledge posture command",
            status=200 if success else 503,
        )

    async def emergency_stop(request):
        session_id = protected_session(request)
        success = await controller.emergency_stop(session_id)
        return _api_response(
            {"estop_latched": success},
            ok=success,
            code="emergency_stop_latched" if success else "gateway_no_ack",
            message="emergency stop latched" if success else "gateway did not acknowledge emergency stop",
            status=200 if success else 503,
        )

    async def reset_emergency_stop(request):
        session_id = protected_session(request)
        success = await controller.reset_emergency_stop(session_id)
        return _api_response(
            {"estop_latched": not success},
            ok=success,
            code="emergency_stop_reset" if success else "gateway_no_ack",
            message="emergency stop reset" if success else "gateway did not acknowledge emergency stop reset",
            status=200 if success else 503,
        )

    async def preview_goal(request):
        session_id = protected_session(request)
        target, layer = parse_3d_goal(await parse_json(request))
        result = await controller.preview_goal(session_id, target)
        return _api_response(
            {**result, "layer": layer},
            code="goal_preview_ready",
        )

    async def confirm_goal(request):
        session_id = protected_session(request)
        data = await parse_json(request)
        result = await controller.confirm_goal(session_id, *parse_route_binding(data))
        return _api_response(
            result,
            code="navigation_started",
        )

    async def confirm_waypoints(request):
        session_id = protected_session(request)
        data = await parse_json(request)
        routes = data.get("routes")
        if not isinstance(routes, list) or len(routes) != 1 or not isinstance(routes[0], dict):
            raise ValueError("the first release accepts one confirmed route at a time")
        result = await controller.confirm_goal(
            session_id, *parse_route_binding(routes[0])
        )
        return _api_response(result, code="navigation_started")

    async def set_initial_pose(request):
        session_id = protected_session(request)
        await _invoke(navigation_manager.require_stack_ready)
        x, y, yaw = parse_pose(await parse_json(request))
        marker_method = getattr(ros_adapter, "localization_marker", None)
        marker = await _invoke(marker_method) if marker_method else None
        success = await controller.set_initial_pose(session_id, x, y, yaw)
        if success:
            wait_method = getattr(
                ros_adapter, "wait_for_localization_update", None
            )
            localized = (
                bool(await _invoke(wait_method, marker, 2.0))
                if wait_method
                else True
            )
            if localized:
                navigation_state = await _invoke(navigation_manager.status)
                await _invoke(
                    navigation_manager.mark_localized,
                    navigation_state.get("bundle_sha256"),
                )
            else:
                raise ControlSafetyError(
                    "localization_update_timeout",
                    "no fresh localization evidence after initial pose",
                )
        return _api_response(
            {"localized": success},
            ok=success,
            code="initial_pose_accepted" if success else "initial_pose_rejected",
            status=200 if success else 503,
        )

    async def mapping_status(request):
        authenticated_session(request)
        return _api_response(await _invoke(mapping_manager.status))

    async def mapping_start(request):
        session_id = protected_session(request)
        policy.heartbeat(session_id)
        state_data = await controller.state()
        if bool(state_data.get("nav_active", False)):
            raise MappingError("navigation is active; cancel it before mapping")
        navigation_state = await _invoke(navigation_manager.status)
        if bool(navigation_state.get("running", False)):
            raise MappingError("the 3D stack must be stopped before mapping")
        result = await mapping_manager.start(nav_active=False)
        return _api_response(result, code="mapping_started")

    async def mapping_stop(request):
        session_id = protected_session(request)
        policy.heartbeat(session_id)
        result = await mapping_manager.stop_build_and_activate()
        return _api_response(result, code="navigation_ready")

    async def mapping_map_bundle(request):
        authenticated_session(request)
        map_name = str(request.match_info.get("map_name", ""))
        payload = await _invoke(mapping_manager.map_bundle, map_name)
        archive_name = map_name.rsplit(".", 1)[0] + ".zip"
        return web.Response(
            body=payload,
            content_type="application/zip",
            headers={
                "Content-Disposition": f'attachment; filename="{archive_name}"'
            },
        )

    async def navigation_system_status(request):
        authenticated_session(request)
        return _api_response(await _invoke(navigation_manager.status))

    async def navigation_system_start(request):
        session_id = protected_session(request)
        policy.heartbeat(session_id)
        mapping_state = await _invoke(mapping_manager.status)
        if bool(mapping_state.get("mapping_running", False)):
            raise NavigationError(
                "mapping is active; finish it before starting navigation",
                code="mapping_active",
            )
        data = await parse_json(request)
        bundle_id = str(
            data.get("active_bundle") or mapping_state.get("active_bundle") or ""
        )
        if not bundle_id:
            raise NavigationError("No active 3D bundle", code="map_invalid")
        result = await navigation_manager.start(bundle_id)
        return _api_response(result, code="navigation_system_started")

    async def navigation_system_stop(request):
        session_id = protected_session(request)
        policy.heartbeat(session_id)
        await controller.force_stop()
        result = await navigation_manager.stop()
        return _api_response(result, code="navigation_system_stopped")

    async def websocket_state(request):
        session_id = authenticated_session(request)
        origin = request.headers.get("Origin")
        if origin and origin not in {
            f"http://{request.host}",
            f"https://{request.host}",
        }:
            raise CsrfError("cross-origin WebSocket denied")
        websocket = web.WebSocketResponse(heartbeat=10.0, max_msg_size=4096)
        await websocket.prepare(request)
        disconnected = False

        async def disconnect_once():
            nonlocal disconnected
            if not disconnected:
                disconnected = True
                await controller.disconnect(session_id)

        async def publish_state():
            try:
                while not websocket.closed:
                    await websocket.send_json(await controller.state())
                    await asyncio.sleep(config.websocket_state_interval_sec)
            except (ConnectionResetError, RuntimeError):
                pass
            finally:
                await disconnect_once()

        publisher = asyncio.create_task(publish_state())
        try:
            async for message in websocket:
                if message.type == WSMsgType.TEXT:
                    try:
                        payload = json.loads(message.data)
                    except json.JSONDecodeError:
                        continue
                    if payload.get("type") == "heartbeat":
                        try:
                            policy.heartbeat(session_id)
                        except ControlLeaseError:
                            pass
                elif message.type in (WSMsgType.ERROR, WSMsgType.CLOSE):
                    break
        finally:
            publisher.cancel()
            await asyncio.gather(publisher, return_exceptions=True)
            await disconnect_once()
        return websocket

    async def websocket_ros(request):
        authenticated_session(request)
        origin = request.headers.get("Origin")
        if origin and origin not in {
            f"http://{request.host}",
            f"https://{request.host}",
        }:
            raise CsrfError("cross-origin WebSocket denied")

        browser = web.WebSocketResponse(
            heartbeat=10.0,
            max_msg_size=config.rosbridge_max_message_bytes,
        )
        await browser.prepare(request)
        try:
            async with ClientSession() as session:
                async with session.ws_connect(
                    config.rosbridge_url,
                    heartbeat=10.0,
                    max_msg_size=config.rosbridge_max_message_bytes,
                ) as upstream:

                    async def browser_to_upstream():
                        async for message in browser:
                            if message.type == WSMsgType.TEXT:
                                try:
                                    filtered = filter_client_message(message.data)
                                except RosbridgePolicyError as exc:
                                    await browser.send_json(
                                        {
                                            "op": "status",
                                            "level": "error",
                                            "msg": str(exc),
                                        }
                                    )
                                    continue
                                await upstream.send_json(filtered)
                            elif message.type in (
                                WSMsgType.ERROR,
                                WSMsgType.CLOSE,
                            ):
                                break

                    async def upstream_to_browser():
                        async for message in upstream:
                            if message.type == WSMsgType.TEXT:
                                await browser.send_str(message.data)
                            elif message.type in (
                                WSMsgType.ERROR,
                                WSMsgType.CLOSE,
                            ):
                                break

                    tasks = {
                        asyncio.create_task(browser_to_upstream()),
                        asyncio.create_task(upstream_to_browser()),
                    }
                    done, pending = await asyncio.wait(
                        tasks, return_when=asyncio.FIRST_COMPLETED
                    )
                    for task in pending:
                        task.cancel()
                    await asyncio.gather(*done, *pending, return_exceptions=True)
        except (OSError, RuntimeError):
            if not browser.closed:
                await browser.send_json(
                    {
                        "op": "status",
                        "level": "error",
                        "msg": "ROS visualization is unavailable",
                    }
                )
        finally:
            if not browser.closed:
                await browser.close()
        return browser

    async def index(_request):
        index_path = Path(web_dir) / "index.html" if web_dir else None
        if index_path and index_path.is_file():
            return web.FileResponse(index_path)
        return web.json_response({"service": "Go2 LAN console", "ready": True})

    async def static_asset(request):
        if web_dir is None:
            raise web.HTTPNotFound()
        root = Path(web_dir).resolve()
        asset_path = request.match_info["asset_path"]
        try:
            path = (root / asset_path).resolve()
            path.relative_to(root)
        except (ValueError, OSError):
            raise web.HTTPNotFound()
        if not path.is_file():
            raise web.HTTPNotFound()
        return web.FileResponse(path)

    app.router.add_post("/api/login", login)
    app.router.add_post("/api/logout", logout)
    app.router.add_get("/api/state", state)
    app.router.add_post("/api/control/acquire", acquire_control)
    app.router.add_post("/api/control/release", release_control)
    app.router.add_post("/api/control/manual", manual)
    app.router.add_post("/api/control/posture", posture)
    app.router.add_post("/api/control/emergency-stop", emergency_stop)
    app.router.add_post(
        "/api/control/reset-emergency-stop", reset_emergency_stop
    )
    app.router.add_post("/api/navigation/cancel", cancel_navigation)
    app.router.add_post("/api/navigation/goal/preview", preview_goal)
    app.router.add_post("/api/navigation/goal", confirm_goal)
    app.router.add_post("/api/navigation/waypoints", confirm_waypoints)
    app.router.add_get("/api/navigation/system/status", navigation_system_status)
    app.router.add_post("/api/navigation/system/start", navigation_system_start)
    app.router.add_post("/api/navigation/system/stop", navigation_system_stop)
    app.router.add_post("/api/localization/initialpose", set_initial_pose)
    app.router.add_get("/api/mapping/status", mapping_status)
    app.router.add_post("/api/mapping/start", mapping_start)
    app.router.add_post("/api/mapping/stop", mapping_stop)
    app.router.add_get(
        "/api/mapping/maps/{map_name}/bundle", mapping_map_bundle
    )
    app.router.add_get("/ws/state", websocket_state)
    app.router.add_get("/ws/ros", websocket_ros)
    app.router.add_get("/", index)
    app.router.add_get("/{asset_path:.*}", static_asset)

    async def watchdog_context(_app):
        async def run():
            while True:
                await controller.watchdog_once()
                await asyncio.sleep(config.watchdog_interval_sec)

        task = asyncio.create_task(run())
        try:
            yield
        finally:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
            await controller.force_stop()

    app.cleanup_ctx.append(watchdog_context)

    async def navigation_context(_app):
        try:
            yield
        finally:
            await navigation_manager.stop()

    app.cleanup_ctx.append(navigation_context)
    return app


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description="Go2 authenticated LAN console")
    parser.add_argument("--bind")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument(
        "--demo",
        action="store_true",
        help="run with a motion-free simulated ROS adapter",
    )
    parser.add_argument(
        "--password-hash-file",
        default="/etc/go2-console/password.hash",
    )
    arguments = parser.parse_args(argv)

    if arguments.demo:
        demo_password = os.environ.get("GO2_CONSOLE_DEMO_PASSWORD")
        if not demo_password:
            raise SystemExit(
                "GO2_CONSOLE_DEMO_PASSWORD is required when --demo is used"
            )
        from .console_core import hash_password

        password_hash = hash_password(demo_password)
    else:
        password_hash = Path(arguments.password_hash_file).read_text(
            encoding="utf-8"
        ).strip()
    policy = ConsolePolicy(
        config=ConsolePolicyConfig(
            username="operator",
            password_hash=password_hash,
        )
    )
    if arguments.demo:
        from .ros_adapter import DemoRosAdapter

        ros_adapter = DemoRosAdapter()
    else:
        from .ros_adapter import RclpyRosAdapter

        ros_adapter = RclpyRosAdapter()
    bind_ip = arguments.bind or ("127.0.0.1" if arguments.demo else "192.168.0.101")
    web_dir = Path(__file__).with_name("web")
    app = create_app(
        policy=policy,
        ros_adapter=ros_adapter,
        config=ConsoleServerConfig(bind_ip=bind_ip, port=arguments.port),
        web_dir=web_dir,
    )

    async def close_ros(_app):
        ros_adapter.close()

    app.on_cleanup.append(close_ros)
    web.run_app(app, host=bind_ip, port=arguments.port, access_log=None)


if __name__ == "__main__":
    main()
