"""Hash-bound PCT planning and SCAN execution coordinator."""

from __future__ import annotations

import asyncio
import hashlib
import json
import math
import os
from pathlib import Path
import re
import secrets
import signal
import subprocess
import sys
import time
from typing import Callable, Optional


PHASES = (
    "IDLE",
    "STARTING_3D_STACK",
    "NAV_READY",
    "PREVIEWING",
    "GOAL_DRAFT",
    "NAVIGATING",
    "ARRIVED",
    "CANCELLING",
    "SAFE_STOP",
    "FAULT",
)
SHA_PATTERN = re.compile(r"[0-9a-f]{64}\Z")


class NavigationError(RuntimeError):
    """A three-dimensional navigation operation failed closed."""

    def __init__(self, message: str, *, code: str = "navigation_error") -> None:
        super().__init__(message)
        self.code = code


class _UnavailableRosAdapter:
    def get_state(self):
        return {}

    def revoke_navigation(self):
        return None

    def set_scan_frozen(self, _frozen):
        return False

    def manual_command(self, _vx, _vy, _vyaw):
        return False


class NavigationManager:
    """Coordinate one active PCT bundle and one frozen-by-default SCAN stack."""

    PROCESS_ORDER = ("localization", "scan")
    SCAN_TIMEOUT_SEC = 1.0
    ACK_TIMEOUT_SEC = 1.0
    PREVIEW_TTL_SEC = 15.0

    def __init__(
        self,
        *,
        maps_dir: Path = Path("/home/nvidia/Go2_Nav_ws/maps"),
        runtime_dir: Path = Path("/home/nvidia/.local/state/go2-console/navigation"),
        pct_plan_tool: Path = Path(
            "/home/nvidia/Go2_Nav_ws/scripts/3d_nav/pct_plan_route.py"
        ),
        ros_adapter=None,
        planner=None,
        lease_check: Callable[[], bool] = lambda: False,
        clock: Callable[[], float] = time.monotonic,
        planner_timeout_sec: float = 30.0,
        process_launcher=None,
    ) -> None:
        self.maps_dir = Path(maps_dir)
        self.runtime_dir = Path(runtime_dir)
        self.pct_plan_tool = Path(pct_plan_tool)
        self.ros = ros_adapter or _UnavailableRosAdapter()
        self._planner = planner or self._default_planner
        self._lease_check = lease_check
        self._clock = clock
        self.planner_timeout_sec = float(planner_timeout_sec)
        self._process_launcher = process_launcher or self._launch
        self._operation_lock: Optional[asyncio.Lock] = None
        self._processes: dict[str, subprocess.Popen] = {}
        self._phase = "IDLE"
        self._generation = 0
        self._bundle_id: Optional[str] = None
        self._bundle_sha: Optional[str] = None
        self._bundle_root: Optional[Path] = None
        self._localized_bundle_sha: Optional[str] = None
        self._scan_healthy_at: Optional[float] = None
        self._preview: Optional[dict] = None
        self._goal_id: Optional[str] = None
        self._lease_identity = None
        self._last_error: Optional[str] = None
        if not math.isfinite(self.planner_timeout_sec) or self.planner_timeout_sec <= 0:
            raise ValueError("planner_timeout_sec must be finite and positive")

    def _lock(self) -> asyncio.Lock:
        if self._operation_lock is None:
            self._operation_lock = asyncio.Lock()
        return self._operation_lock

    @staticmethod
    def _ros_prefix() -> str:
        return (
            "source /opt/ros/foxy/setup.bash && "
            "source /home/nvidia/unitree_ros2/install/setup.bash && "
            "source /home/nvidia/ws_Livox/install/setup.bash && "
            "source /home/nvidia/ws_fastlio2/install/setup.bash && "
            "source /home/nvidia/Go2_Nav_ws/install/setup.bash"
        )

    def _launch(self, name: str, command: str):
        self.runtime_dir.mkdir(parents=True, exist_ok=True)
        log_path = self.runtime_dir / f"{name}.log"
        with log_path.open("ab", buffering=0) as log:
            return subprocess.Popen(
                ["/bin/bash", "-lc", command],
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )

    def _active_bundle(self, expected_id: Optional[str] = None) -> dict:
        try:
            active = json.loads(
                (self.maps_dir / "active.json").read_text(encoding="utf-8")
            )
            bundle_id = active["active_bundle"]
            if not isinstance(bundle_id, str) or not bundle_id:
                raise ValueError
            if expected_id is not None and bundle_id != expected_id:
                raise ValueError
            root = (self.maps_dir / "bundles" / bundle_id).resolve(strict=True)
            root.relative_to((self.maps_dir / "bundles").resolve(strict=True))
            manifest_path = root / "bundle_manifest.json"
            manifest_bytes = manifest_path.read_bytes()
            manifest = json.loads(manifest_bytes)
            if manifest.get("schema_version") != 2 or manifest.get("bundle_id") != bundle_id:
                raise ValueError
            if not (root / "MID360.pcd").is_file():
                raise ValueError
        except (OSError, KeyError, TypeError, ValueError, json.JSONDecodeError) as exc:
            raise NavigationError(
                "The active three-dimensional map bundle is invalid",
                code="map_invalid",
            ) from exc
        metadata = {}
        try:
            metadata = json.loads(
                (root / "tomogram_metadata.json").read_text(encoding="utf-8")
            )
        except (OSError, ValueError, TypeError):
            pass
        return {
            "id": bundle_id,
            "root": root,
            "sha256": hashlib.sha256(manifest_bytes).hexdigest(),
            "metadata": metadata,
        }

    def _active_bundle_unchanged(self) -> bool:
        try:
            active = self._active_bundle(self._bundle_id)
        except NavigationError:
            return False
        return active["sha256"] == self._bundle_sha

    async def start(self, active_bundle: str) -> dict:
        async with self._lock():
            if self._processes:
                raise NavigationError("The three-dimensional stack is already running")
            bundle = self._active_bundle(active_bundle)
            self._generation += 1
            self._phase = "STARTING_3D_STACK"
            self._bundle_id = bundle["id"]
            self._bundle_sha = bundle["sha256"]
            self._bundle_root = bundle["root"]
            self._localized_bundle_sha = None
            self._scan_healthy_at = None
            self._preview = None
            self._goal_id = None
            self._lease_identity = None
            self._last_error = None
            self._request_zero_motion()
            prefix = self._ros_prefix()
            commands = {
                "localization": (
                    f"{prefix} && exec ros2 launch fast_lio_localization_ros2 "
                    "localize_go2.launch.py "
                    f"map:={bundle['root'] / 'MID360.pcd'} rviz:=false"
                ),
                "scan": (
                    f"{prefix} && exec ros2 launch go2_3d_nav_bringup "
                    "scan_navigation.launch.py production_mode:=true start_frozen:=true"
                ),
            }
            try:
                for name in self.PROCESS_ORDER:
                    self._processes[name] = self._process_launcher(name, commands[name])
            except Exception as exc:
                await self._terminate_owned()
                self._enter_safe("FAULT", str(exc))
                raise NavigationError(
                    "Failed to start the three-dimensional stack", code="stack_start_failed"
                ) from exc
            return self.status()

    def mark_localized(self, bundle_sha: str) -> dict:
        if bundle_sha != self._bundle_sha or not self._active_bundle_unchanged():
            self._enter_safe("SAFE_STOP", "Active map changed during localization")
            raise NavigationError("Localization belongs to another map", code="map_changed")
        self._localized_bundle_sha = bundle_sha
        self._refresh_ready_phase()
        return self.status()

    def mark_scan_healthy(self) -> dict:
        self._scan_healthy_at = self._clock()
        self._refresh_ready_phase()
        return self.status()

    def mark_localization_lost(self) -> dict:
        self._localized_bundle_sha = None
        self._enter_safe("SAFE_STOP", "Localization became stale")
        return self.status()

    def mark_scan_stale(self) -> dict:
        self._scan_healthy_at = None
        self._enter_safe("SAFE_STOP", "SCAN telemetry became stale")
        return self.status()

    def invalidate_active_bundle(self) -> dict:
        self._bundle_sha = None
        self._enter_safe("SAFE_STOP", "Active map changed")
        return self.status()

    def invalidate_state(self) -> dict:
        self._enter_safe("SAFE_STOP", "Navigation state changed")
        return self.status()

    def _refresh_ready_phase(self) -> None:
        if (
            self._phase == "STARTING_3D_STACK"
            and self._localized_bundle_sha == self._bundle_sha
            and self._scan_is_fresh()
            and self._all_processes_running()
        ):
            self._phase = "NAV_READY"

    def _scan_is_fresh(self) -> bool:
        return bool(
            self._scan_healthy_at is not None
            and self._clock() - self._scan_healthy_at <= self.SCAN_TIMEOUT_SEC
        )

    def _all_processes_running(self) -> bool:
        return bool(self._processes) and all(
            process.poll() is None for process in self._processes.values()
        )

    @staticmethod
    def _finite_target(target) -> list[float]:
        if (
            not isinstance(target, (list, tuple))
            or len(target) != 3
            or not all(
                isinstance(value, (int, float))
                and not isinstance(value, bool)
                and math.isfinite(value)
                for value in target
            )
        ):
            raise NavigationError(
                "Goal must contain finite x, y and z coordinates", code="invalid_goal"
            )
        return [float(value) for value in target]

    def _execution_gate_reason(self) -> Optional[tuple[str, str]]:
        lease_identity = self._lease_check()
        if not lease_identity or (
            self._lease_identity is not None
            and lease_identity != self._lease_identity
        ):
            return "control_lease_required", "A current control lease is required"
        state = self.ros.get_state()
        if state.get("estop_latched") is True:
            return "estop_latched", "Emergency stop is latched"
        if state.get("gateway_link") != "online" or state.get("control_ready") is not True:
            return "stale_ack", "Motion gateway acknowledgement is stale"
        ack_age = state.get("last_ack_age_sec")
        if not isinstance(ack_age, (int, float)) or ack_age > self.ACK_TIMEOUT_SEC:
            return "stale_ack", "Motion gateway acknowledgement is stale"
        if (
            self._localized_bundle_sha != self._bundle_sha
            or state.get("localization_ready") is not True
            or state.get("tf_ready") is not True
        ):
            return "localization_stale", "Localization or transform is stale"
        if not self._scan_is_fresh() or state.get("scan_healthy") is not True:
            return "scan_stale", "SCAN telemetry is stale"
        if not self._active_bundle_unchanged():
            return "map_changed", "Active map bundle changed"
        if state.get("nav_publisher_count") != 1:
            return "duplicate_cmd_vel_publisher", "Navigation velocity publisher is not unique"
        return None

    def _motion_gate_reason(self) -> Optional[tuple[str, str]]:
        reason = self._execution_gate_reason()
        if reason is not None:
            return reason
        state = self.ros.get_state()
        velocity = state.get("velocity")
        if not isinstance(velocity, dict) or any(
            not isinstance(velocity.get(name), (int, float))
            or not math.isfinite(velocity[name])
            or abs(velocity[name]) > 1e-4
            for name in ("vx", "vy", "vyaw")
        ):
            return "robot_not_stopped", "Robot velocity is not zero"
        return None

    def _require_motion_gate(self) -> None:
        reason = self._motion_gate_reason()
        if reason is not None:
            raise NavigationError(reason[1], code=reason[0])

    def require_ready(self) -> None:
        if self._phase not in {"NAV_READY", "GOAL_DRAFT"}:
            raise NavigationError("Three-dimensional navigation is not ready", code="navigation_not_ready")
        self._require_motion_gate()

    def require_stack_ready(self) -> None:
        if self._phase not in {"NAV_READY", "GOAL_DRAFT", "NAVIGATING", "ARRIVED"}:
            raise NavigationError("Three-dimensional stack is not ready", code="navigation_not_ready")

    async def preview_goal(self, target) -> dict:
        target = self._finite_target(target)
        async with self._lock():
            self.require_ready()
            generation = self._generation
            self._lease_identity = self._lease_check()
            bundle = self._active_bundle(self._bundle_id)
            state = self.ros.get_state()
            odometry = state.get("odometry") or {}
            start = [
                float(odometry.get("x", 0.0)),
                float(odometry.get("y", 0.0)),
                float(odometry.get("z", target[2])),
            ]
            self.ros.revoke_navigation()
            self.ros.set_scan_frozen(True)
            self._phase = "PREVIEWING"
        try:
            result = await asyncio.wait_for(
                self._planner(start, target, bundle), timeout=self.planner_timeout_sec
            )
        except asyncio.TimeoutError as exc:
            async with self._lock():
                if self._generation == generation:
                    self._phase = "NAV_READY"
            raise NavigationError("PCT route planning timed out", code="pct_timeout") from exc
        except NavigationError:
            async with self._lock():
                if self._generation == generation:
                    self._phase = "NAV_READY"
            raise
        except Exception as exc:
            async with self._lock():
                if self._generation == generation:
                    self._phase = "NAV_READY"
            raise NavigationError("PCT route planning failed", code="pct_failed") from exc

        async with self._lock():
            gate_failure = self._motion_gate_reason()
            if self._generation != generation or gate_failure is not None:
                if gate_failure is not None and self._phase == "PREVIEWING":
                    self._enter_safe("SAFE_STOP", gate_failure[1])
                return {
                    "phase": self._phase,
                    "valid": False,
                    "code": "preview_invalidated",
                    "route": result.get("route") if isinstance(result, dict) else None,
                }
            if not isinstance(result, dict) or result.get("bundle_sha256") != self._bundle_sha:
                self._phase = "NAV_READY"
                raise NavigationError("PCT result map does not match", code="map_changed")
            if result.get("status") == "unreachable":
                self._phase = "NAV_READY"
                raise NavigationError("PCT could not reach this goal", code="goal_unreachable")
            route = result.get("route")
            if not self._valid_route(route):
                self._phase = "NAV_READY"
                raise NavigationError("PCT returned an invalid route", code="invalid_route")
            route_id = secrets.token_hex(16)
            self._preview = {
                "route_id": route_id,
                "route_sha256": route["sha256"],
                "bundle_sha256": self._bundle_sha,
                "target": target,
                "points": route["points"],
                "generation": generation,
                "expires_at": self._clock() + self.PREVIEW_TTL_SEC,
            }
            self._phase = "GOAL_DRAFT"
            return {
                "phase": self._phase,
                "valid": True,
                **self._preview,
                "expires_in_sec": self.PREVIEW_TTL_SEC,
            }

    @staticmethod
    def _valid_route(route) -> bool:
        return bool(
            isinstance(route, dict)
            and isinstance(route.get("sha256"), str)
            and SHA_PATTERN.fullmatch(route["sha256"]) is not None
            and isinstance(route.get("points"), list)
            and len(route["points"]) >= 2
            and all(
                isinstance(point, list)
                and len(point) == 3
                and all(
                    isinstance(value, (int, float))
                    and not isinstance(value, bool)
                    and math.isfinite(value)
                    for value in point
                )
                for point in route["points"]
            )
        )

    async def confirm_goal(
        self, route_id: str, route_sha256: str, bundle_sha256: str
    ) -> dict:
        async with self._lock():
            preview = self._preview
            if (
                self._phase != "GOAL_DRAFT"
                or preview is None
                or self._clock() >= preview["expires_at"]
                or (route_id, route_sha256, bundle_sha256)
                != (
                    preview["route_id"],
                    preview["route_sha256"],
                    preview["bundle_sha256"],
                )
            ):
                self._enter_safe("SAFE_STOP", "Preview confirmation is stale")
                raise NavigationError("Preview confirmation is stale", code="stale_preview")
            self._require_motion_gate()
            generation = self._generation
            self._phase = "CONFIRMING"
            await asyncio.sleep(0)
            try:
                self._require_motion_gate()
                if generation != self._generation:
                    raise NavigationError("Navigation state changed", code="state_changed")
                goal_id = f"goal-{secrets.token_hex(12)}"
                self.ros.set_scan_frozen(True)
                if not self.ros.publish_pct_path(
                    goal_id, preview["points"], preview["bundle_sha256"]
                ):
                    raise NavigationError("Failed to publish PCT route", code="path_publish_failed")
                if not self.ros.authorize_navigation(goal_id, preview["bundle_sha256"]):
                    raise NavigationError("Sender rejected navigation authorization", code="authorization_failed")
                if generation != self._generation or self._motion_gate_reason() is not None:
                    raise NavigationError("Navigation state changed", code="state_changed")
                if not self.ros.set_scan_frozen(False):
                    raise NavigationError("SCAN could not be unfrozen", code="scan_unfreeze_failed")
            except NavigationError as exc:
                self._enter_safe("SAFE_STOP", str(exc))
                raise
            self._goal_id = goal_id
            self._preview = None
            self._phase = "NAVIGATING"
            return {
                "phase": self._phase,
                "goal_id": goal_id,
                "route_sha256": route_sha256,
                "bundle_sha256": bundle_sha256,
            }

    def refresh_navigation_authorization(self) -> bool:
        if self._phase != "NAVIGATING" or self._goal_id is None or self._bundle_sha is None:
            return False
        reason = self._execution_gate_reason()
        if reason is not None:
            self._enter_safe("SAFE_STOP", reason[1])
            return False
        if not self.ros.heartbeat_navigation(self._goal_id, self._bundle_sha):
            self._enter_safe("SAFE_STOP", "Navigation authorization heartbeat failed")
            return False
        return True

    def mark_arrived(self, goal_id: str) -> dict:
        if self._phase != "NAVIGATING" or goal_id != self._goal_id:
            raise NavigationError("Arrival belongs to a stale goal", code="stale_goal")
        self._enter_safe("ARRIVED", None)
        return self.status()

    async def cancel(self) -> dict:
        async with self._lock():
            self._phase = "CANCELLING"
            self._invalidate_operation()
            self._request_zero_motion()
            if self._all_processes_running() and self._localized_bundle_sha == self._bundle_sha:
                self._phase = "NAV_READY"
            else:
                self._phase = "SAFE_STOP"
            return self.status()

    def manual_takeover(self) -> dict:
        self._enter_safe("SAFE_STOP", "Manual control took over")
        return self.status()

    async def stop(self) -> dict:
        async with self._lock():
            self._phase = "CANCELLING"
            self._invalidate_operation()
            self._request_zero_motion()
            await self._terminate_owned()
            self._phase = "IDLE"
            self._bundle_id = None
            self._bundle_sha = None
            self._bundle_root = None
            self._localized_bundle_sha = None
            self._scan_healthy_at = None
            self._last_error = None
            return self.status()

    def _invalidate_operation(self) -> None:
        self._generation += 1
        self._preview = None
        self._goal_id = None
        self._lease_identity = None

    def _request_zero_motion(self) -> None:
        self.ros.revoke_navigation()
        self.ros.set_scan_frozen(True)
        self.ros.manual_command(0.0, 0.0, 0.0)

    def _enter_safe(self, phase: str, error: Optional[str]) -> None:
        self._invalidate_operation()
        self._request_zero_motion()
        self._phase = phase
        self._last_error = error

    async def _terminate_owned(self) -> None:
        processes = list(reversed(list(self._processes.values())))
        for process in processes:
            self._signal_process(process, signal.SIGINT)
        deadline = asyncio.get_running_loop().time() + 5.0
        while any(process.poll() is None for process in processes):
            if asyncio.get_running_loop().time() >= deadline:
                break
            await asyncio.sleep(0.1)
        for process in processes:
            self._signal_process(process, signal.SIGKILL)
        self._processes.clear()

    @staticmethod
    def _signal_process(process, sig: int) -> None:
        if process.poll() is not None:
            return
        try:
            os.killpg(process.pid, sig)
        except (OSError, ProcessLookupError, PermissionError):
            pass

    def status(self) -> dict:
        dead = [name for name, process in self._processes.items() if process.poll() is not None]
        if dead and self._phase not in {"IDLE", "FAULT"}:
            self._enter_safe("FAULT", "Owned process exited: " + ", ".join(dead))
        processes = {
            name: bool(name in self._processes and self._processes[name].poll() is None)
            for name in self.PROCESS_ORDER
        }
        return {
            "phase": self._phase,
            "running": any(processes.values()),
            "ready": self._phase in {"NAV_READY", "GOAL_DRAFT"},
            "stack_ready": self._phase not in {"IDLE", "STARTING_3D_STACK", "FAULT"},
            "localized": self._localized_bundle_sha == self._bundle_sha and self._bundle_sha is not None,
            "scan_healthy": self._scan_is_fresh(),
            "active_bundle": self._bundle_id,
            "bundle_sha256": self._bundle_sha,
            "route_id": self._preview["route_id"] if self._preview else None,
            "goal_id": self._goal_id,
            "processes": processes,
            "last_error": self._last_error,
        }

    async def _default_planner(self, start, target, bundle) -> dict:
        if not self.pct_plan_tool.is_file():
            raise NavigationError("PCT route tool is missing", code="pct_unavailable")
        metadata = bundle.get("metadata") or {}
        h0 = float(metadata.get("slice_h0", 0.0))
        dh = float(metadata.get("slice_dh", 1.0))
        if not math.isfinite(dh) or dh <= 0:
            raise NavigationError("Tomogram layer metadata is invalid", code="map_invalid")
        start_layer = max(0, round((start[2] - h0) / dh))
        goal_layer = max(0, round((target[2] - h0) / dh))
        scratch = self.runtime_dir / "routes"
        scratch.mkdir(parents=True, exist_ok=True)
        token = secrets.token_hex(12)
        output = scratch / f"{token}.json"
        log = scratch / f"{token}.log"
        process = await asyncio.create_subprocess_exec(
            sys.executable,
            str(self.pct_plan_tool),
            "--bundle",
            str(bundle["root"]),
            "--bundle-sha256",
            bundle["sha256"],
            "--start",
            str(start[0]),
            str(start[1]),
            "--goal",
            str(target[0]),
            str(target[1]),
            "--start-layer",
            str(start_layer),
            "--goal-layer",
            str(goal_layer),
            "--output",
            str(output),
            "--log",
            str(log),
            stdout=asyncio.subprocess.PIPE,
            stderr=asyncio.subprocess.DEVNULL,
        )
        stdout, _ = await process.communicate()
        if process.returncode != 0:
            raise NavigationError(
                stdout.decode("utf-8", errors="replace")[-500:] or "PCT planning failed",
                code="pct_failed",
            )
        try:
            return json.loads(output.read_text(encoding="utf-8"))
        except (OSError, ValueError, TypeError) as exc:
            raise NavigationError("PCT returned malformed output", code="pct_failed") from exc
