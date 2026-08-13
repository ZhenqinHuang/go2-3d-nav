"""Lifecycle management for the operator-driven FAST-LIO mapping workflow."""

from __future__ import annotations

import asyncio
from datetime import datetime
import inspect
import io
import json
import os
from pathlib import Path
import re
import signal
import shutil
import subprocess
import sys
import time
from typing import Callable, Optional
import zipfile


class MappingError(RuntimeError):
    """A mapping action could not be completed safely."""


class MappingManager:
    """Start, save and convert maps without replacing the active navigation map."""

    def __init__(
        self,
        *,
        maps_dir: Path = Path("/home/nvidia/Go2_Nav_ws/maps"),
        fastlio_config: Path = Path(
            "/home/nvidia/ws_fastlio2/src/FAST_LIO_ROS2/config/mid360.yaml"
        ),
        runtime_dir: Path = Path("/home/nvidia/.local/state/go2-console/mapping"),
        map_bundle_tool: Path = Path(
            "/home/nvidia/Go2_Nav_ws/scripts/map_bundle.py"
        ),
        pct_build_tool: Path = Path(
            "/home/nvidia/Go2_Nav_ws/scripts/3d_nav/pct_build_tomogram.py"
        ),
        pct_scene: str = "Building",
        pct_build_timeout_sec: float = 600.0,
        minimum_pcd_bytes: int = 1024,
        diagnostics_keep: int = 5,
        command_runner=None,
        clock: Callable[[], float] = time.monotonic,
        now: Callable[[], datetime] = datetime.now,
        navigation_start: Callable[[str], object] = lambda _bundle_id: None,
    ) -> None:
        self.maps_dir = maps_dir
        self.fastlio_config = fastlio_config
        self.runtime_dir = runtime_dir
        self.map_bundle_tool = map_bundle_tool
        self.pct_build_tool = pct_build_tool
        self.pct_scene = pct_scene
        self.pct_build_timeout_sec = pct_build_timeout_sec
        self.minimum_pcd_bytes = minimum_pcd_bytes
        self.diagnostics_keep = diagnostics_keep
        self._command_runner = command_runner or self._run_command
        self._clock = clock
        self._now = now
        self._navigation_start = navigation_start
        self._operation_lock: Optional[asyncio.Lock] = None
        self._fastlio_process: Optional[subprocess.Popen] = None
        self._livox_process: Optional[subprocess.Popen] = None
        self._current_pcd: Optional[Path] = None
        self._started_livox = False
        self._phase = "idle"
        self._stage_text = "Idle"
        self._percent = 0
        self._phase_started_at = self._clock()
        self._last_error: Optional[str] = None

    def _lock(self) -> asyncio.Lock:
        # Python 3.8 binds asyncio primitives to the current loop at creation.
        # create_app() is constructed before aiohttp starts its loop, so defer it.
        if self._operation_lock is None:
            self._operation_lock = asyncio.Lock()
        return self._operation_lock

    @staticmethod
    def _process_running(pattern: str) -> bool:
        result = subprocess.run(
            ["pgrep", "-f", pattern],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            check=False,
        )
        return result.returncode == 0

    def _fastlio_running(self) -> bool:
        return self._process_running(r"/fastlio_mapping")

    def _livox_running(self) -> bool:
        return self._process_running(r"/livox_ros_driver2_node")

    @staticmethod
    def _ros_graph_has(kind: str, name: str) -> bool:
        command = (
            "source /opt/ros/foxy/setup.bash && "
            "source /home/nvidia/unitree_ros2/install/setup.bash && "
            "source /home/nvidia/ws_Livox/install/setup.bash && "
            "source /home/nvidia/ws_fastlio2/install/setup.bash && "
            f"ros2 {kind} list"
        )
        try:
            result = subprocess.run(
                ["/bin/bash", "-lc", command],
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                check=False,
                timeout=5.0,
                text=True,
            )
        except (OSError, subprocess.TimeoutExpired):
            return False
        return result.returncode == 0 and name in result.stdout.splitlines()

    @staticmethod
    def _file_summary(path: Path) -> dict:
        stat = path.stat()
        return {
            "name": path.name,
            "bytes": stat.st_size,
            "modified": datetime.fromtimestamp(stat.st_mtime).isoformat(timespec="seconds"),
        }

    def _latest_web_pcd(self) -> Optional[Path]:
        candidates = list(self.maps_dir.glob("MID360_web_*.pcd"))
        if not candidates:
            return None
        return max(candidates, key=lambda path: path.stat().st_mtime)

    def _set_phase(self, phase: str, percent: int, stage_text: str) -> None:
        self._phase = phase
        self._percent = percent
        self._stage_text = stage_text
        self._phase_started_at = self._clock()

    def _active_bundle(self) -> Optional[str]:
        try:
            payload = json.loads((self.maps_dir / "active.json").read_text(encoding="utf-8"))
        except (OSError, ValueError, TypeError):
            return None
        value = payload.get("active_bundle") if isinstance(payload, dict) else None
        return value if isinstance(value, str) else None

    def status(self) -> dict:
        self.maps_dir.mkdir(parents=True, exist_ok=True)
        latest_pcd = self._current_pcd or self._latest_web_pcd()
        pcds = sorted(
            self.maps_dir.glob("MID360_web_*.pcd"),
            key=lambda path: path.stat().st_mtime,
            reverse=True,
        )[:8]
        maps = sorted(
            [
                path
                for path in (
                    self.maps_dir / "MID360_map.yaml",
                    *self.maps_dir.glob("MID360_web_*_map.yaml"),
                )
                if path.is_file()
            ],
            key=lambda path: path.stat().st_mtime,
            reverse=True,
        )[:8]
        mapping_running = self._fastlio_running()
        lidar_running = self._livox_running()

        if mapping_running:
            message = "正在建图，请缓慢移动 Go2 并尽量形成闭环"
        elif latest_pcd and latest_pcd.is_file():
            message = "建图已停止，可以生成 PCT Tomogram"
        elif lidar_running:
            message = "雷达在线，可以开始建图"
        else:
            message = "等待雷达连接，开始建图时会尝试启动驱动"

        return {
            "phase": self._phase,
            "percent": self._percent,
            "stage_text": self._stage_text,
            "active_bundle": self._active_bundle(),
            "elapsed_sec": max(0.0, self._clock() - self._phase_started_at),
            "last_error": self._last_error,
            "mapping_running": mapping_running,
            "mapping_owned": mapping_running and self._current_pcd is not None,
            "lidar_running": lidar_running,
            "session_pcd": self._current_pcd.name if self._current_pcd else None,
            "last_pcd": self._file_summary(latest_pcd)
            if latest_pcd and latest_pcd.is_file()
            else None,
            "message": message,
            "pointclouds": [self._file_summary(path) for path in pcds],
            "maps": [self._file_summary(path) for path in maps],
        }

    def map_bundle(self, map_name: str) -> bytes:
        """Return one Web-generated YAML/PGM map as an editor-compatible ZIP."""
        if str(map_name) != "MID360_map.yaml" and not re.fullmatch(
            r"MID360_web_[0-9]{8}_[0-9]{6}_map\.yaml", str(map_name)
        ):
            raise MappingError("地图名称无效")

        maps_root = self.maps_dir.resolve()
        yaml_path = (maps_root / str(map_name)).resolve()
        try:
            yaml_path.relative_to(maps_root)
        except ValueError as exc:
            raise MappingError("地图路径超出允许目录") from exc
        if not yaml_path.is_file():
            raise MappingError("地图文件不存在")
        if yaml_path.stat().st_size > 128 * 1024:
            raise MappingError("地图配置文件过大")

        yaml_content = yaml_path.read_text(encoding="utf-8")
        image_match = re.search(
            r"(?m)^\s*image\s*:\s*(.+?)\s*$", yaml_content
        )
        if image_match is None:
            raise MappingError("地图 YAML 缺少 image 字段")
        image_value = image_match.group(1).strip().strip("\"'")
        image_candidate = Path(image_value)
        if not image_candidate.is_absolute():
            image_candidate = yaml_path.parent / image_candidate
        image_path = image_candidate.resolve()
        try:
            image_path.relative_to(maps_root)
        except ValueError as exc:
            raise MappingError("地图图像路径超出允许目录") from exc
        if image_path.suffix.lower() != ".pgm" or not image_path.is_file():
            raise MappingError("地图对应的 PGM 文件不存在")
        if image_path.stat().st_size > 128 * 1024 * 1024:
            raise MappingError("地图图像文件过大")

        output = io.BytesIO()
        with zipfile.ZipFile(output, "w", zipfile.ZIP_DEFLATED) as archive:
            archive.writestr(yaml_path.name, yaml_content)
            archive.write(image_path, arcname=image_path.name)
            topology_path = yaml_path.with_suffix(".topology")
            if topology_path.is_file() and topology_path.stat().st_size <= 8 * 1024 * 1024:
                archive.write(topology_path, arcname=topology_path.name)
        return output.getvalue()

    def _write_session_config(self, destination: Path, pcd_path: Path) -> None:
        if not self.fastlio_config.is_file():
            raise MappingError(f"FAST-LIO 配置不存在：{self.fastlio_config}")
        source = self.fastlio_config.read_text(encoding="utf-8")
        replacement = f'    map_file_path: "{pcd_path}"'
        updated, count = re.subn(
            r"(?m)^\s*map_file_path\s*:.*$",
            lambda _match: replacement,
            source,
            count=1,
        )
        if count != 1:
            raise MappingError("FAST-LIO 配置缺少 map_file_path")
        destination.write_text(updated, encoding="utf-8")

    def _launch(self, command: str, log_name: str) -> subprocess.Popen:
        self.runtime_dir.mkdir(parents=True, exist_ok=True)
        log_path = self.runtime_dir / log_name
        with log_path.open("ab", buffering=0) as log_file:
            return subprocess.Popen(
                ["/bin/bash", "-lc", command],
                stdin=subprocess.DEVNULL,
                stdout=log_file,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )

    async def _wait_for(self, predicate, *, timeout: float, error: str) -> None:
        loop = asyncio.get_running_loop()
        deadline = loop.time() + timeout
        while loop.time() < deadline:
            if await loop.run_in_executor(None, predicate):
                return
            await asyncio.sleep(0.5)
        raise MappingError(error)

    @staticmethod
    async def _run_ros(command: str, *, timeout: float = 30.0) -> str:
        process = await asyncio.create_subprocess_exec(
            "/bin/bash",
            "-lc",
            command,
            stdout=asyncio.subprocess.PIPE,
            stderr=asyncio.subprocess.STDOUT,
        )
        try:
            output, _ = await asyncio.wait_for(process.communicate(), timeout=timeout)
        except asyncio.TimeoutError as exc:
            process.kill()
            await process.wait()
            raise MappingError("ROS 操作超时") from exc
        text = output.decode("utf-8", errors="replace").strip()
        if process.returncode != 0:
            tail = text[-500:] if text else "没有返回详细信息"
            raise MappingError(f"ROS 操作失败：{tail}")
        return text

    @staticmethod
    async def _run_command(arguments, *, timeout: float) -> str:
        process = await asyncio.create_subprocess_exec(
            *[str(value) for value in arguments],
            stdout=asyncio.subprocess.PIPE,
            stderr=asyncio.subprocess.STDOUT,
        )
        try:
            output, _ = await asyncio.wait_for(process.communicate(), timeout=timeout)
        except asyncio.TimeoutError as exc:
            process.kill()
            await process.wait()
            raise MappingError(f"Command timed out after {timeout:g} seconds") from exc
        except asyncio.CancelledError:
            process.kill()
            await process.wait()
            raise
        result = output.decode("utf-8", errors="replace").strip()
        if process.returncode != 0:
            raise MappingError(f"Command failed: {result[-500:] or 'no output'}")
        return result

    async def _run_json_command(self, arguments, *, timeout: float) -> dict:
        try:
            output = await self._command_runner(arguments, timeout=timeout)
        except asyncio.TimeoutError as exc:
            raise MappingError(f"PCT build timed out after {timeout:g} seconds") from exc
        try:
            result = json.loads(output)
        except (TypeError, ValueError) as exc:
            raise MappingError("Command returned malformed JSON") from exc
        if not isinstance(result, dict):
            raise MappingError("Command JSON result must be an object")
        return result

    @staticmethod
    def _stop_process_group(process: Optional[subprocess.Popen]) -> None:
        if process is None or process.poll() is not None:
            return
        try:
            os.killpg(process.pid, signal.SIGINT)
        except (ProcessLookupError, PermissionError):
            return

    async def _cleanup_failed_start(self) -> None:
        self._stop_process_group(self._fastlio_process)
        if self._started_livox:
            self._stop_process_group(self._livox_process)
        await asyncio.sleep(1.0)
        self._fastlio_process = None
        self._livox_process = None
        self._started_livox = False

    async def _stop_owned_mapping_process(self) -> None:
        process = self._fastlio_process
        if process is None:
            return
        self._stop_process_group(process)
        loop = asyncio.get_running_loop()
        try:
            await loop.run_in_executor(None, lambda: process.wait(timeout=5.0))
        except subprocess.TimeoutExpired:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except (ProcessLookupError, PermissionError):
                pass
            await loop.run_in_executor(None, process.wait)
        self._fastlio_process = None

    async def start(self, *, nav_active: bool = False) -> dict:
        async with self._lock():
            if nav_active:
                raise MappingError("3D 导航正在执行任务，请先取消导航")
            if self._fastlio_running():
                raise MappingError("检测到 FAST-LIO 已运行，请先停止现有定位或建图进程")

            self._last_error = None
            self._set_phase("starting", 5, "Starting lidar and FAST-LIO")
            self.maps_dir.mkdir(parents=True, exist_ok=True)
            self.runtime_dir.mkdir(parents=True, exist_ok=True)
            stamp = self._now().strftime("%Y%m%d_%H%M%S")
            pcd_path = self.maps_dir / f"MID360_web_{stamp}.pcd"
            config_path = self.runtime_dir / f"mid360_web_{stamp}.yaml"
            self._write_session_config(config_path, pcd_path)
            self._current_pcd = pcd_path
            self._started_livox = False

            try:
                if not self._livox_running():
                    self._livox_process = self._launch(
                        "source /opt/ros/foxy/setup.bash && "
                        "source /home/nvidia/ws_Livox/install/setup.bash && "
                        "exec ros2 launch livox_ros_driver2 msg_MID360s_launch.py",
                        f"livox_{stamp}.log",
                    )
                    self._started_livox = True
                    await self._wait_for(
                        self._livox_running,
                        timeout=15.0,
                        error="MID360S 驱动启动失败，请检查雷达供电和 eth1 网络",
                    )

                await self._wait_for(
                    lambda: self._ros_graph_has("topic", "/livox/lidar"),
                    timeout=20.0,
                    error="雷达进程已运行，但 /livox/lidar 没有出现在 ROS 网络中",
                )

                self._fastlio_process = self._launch(
                    "source /opt/ros/foxy/setup.bash && "
                    "source /home/nvidia/unitree_ros2/install/setup.bash && "
                    "source /home/nvidia/ws_Livox/install/setup.bash && "
                    "source /home/nvidia/ws_fastlio2/install/setup.bash && "
                    "exec ros2 launch fast_lio mapping.launch.py "
                    f"config_path:={config_path.parent} "
                    f"config_file:={config_path.name} rviz:=false",
                    f"fastlio_{stamp}.log",
                )
                await self._wait_for(
                    self._fastlio_running,
                    timeout=15.0,
                    error="FAST-LIO2 启动失败",
                )
                await self._wait_for(
                    lambda: self._ros_graph_has("service", "/map_save"),
                    timeout=20.0,
                    error="FAST-LIO2 已启动，但地图保存服务未就绪",
                )
            except Exception as exc:
                await self._cleanup_failed_start()
                self._last_error = str(exc)
                self._set_phase("error", 0, "Mapping start failed")
                raise

            self._set_phase("mapping", 10, "Mapping")
            return self.status()

    async def stop_and_save(self) -> dict:
        async with self._lock():
            if not self._fastlio_running():
                raise MappingError("当前没有正在运行的建图任务")
            if self._current_pcd is None:
                raise MappingError("当前建图任务不是由网页启动，不能确定安全的保存路径")

            output = await self._run_ros(
                "source /opt/ros/foxy/setup.bash && "
                "source /home/nvidia/ws_fastlio2/install/setup.bash && "
                "ros2 service call /map_save std_srvs/srv/Trigger '{}'",
                timeout=120.0,
            )
            if "success=true" not in output.replace(" ", "").lower():
                raise MappingError(f"FAST-LIO2 未确认地图保存成功：{output[-300:]}")

            await self._wait_for(
                lambda: self._current_pcd is not None
                and self._current_pcd.is_file()
                and self._current_pcd.stat().st_size >= 1024,
                timeout=30.0,
                error="未生成有效 PCD，请确认建图时 /cloud_registered 持续有数据",
            )

            await self._stop_owned_mapping_process()
            return self.status()

    def _archive_failed_staging(self, staging: Path) -> None:
        if not staging.exists():
            return
        diagnostics = self.runtime_dir / "map-diagnostics"
        diagnostics.mkdir(parents=True, exist_ok=True)
        stamp = self._now().strftime("%Y%m%d_%H%M%S")
        destination = diagnostics / f"{staging.name}_{stamp}"
        suffix = 1
        while destination.exists():
            destination = diagnostics / f"{staging.name}_{stamp}_{suffix}"
            suffix += 1
        shutil.move(str(staging), str(destination))
        retained = sorted(
            (path for path in diagnostics.iterdir() if path.is_dir()),
            key=lambda path: path.stat().st_mtime,
            reverse=True,
        )
        for expired in retained[max(1, self.diagnostics_keep) :]:
            shutil.rmtree(expired)

    async def stop_build_and_activate(self) -> dict:
        async with self._lock():
            process = self._fastlio_process
            pcd_path = self._current_pcd
            if process is None or process.poll() is not None or pcd_path is None:
                raise MappingError("No mapping process owned by this console is running")

            bundle_id = pcd_path.stem
            staging = self.runtime_dir / "map-staging" / bundle_id
            self._last_error = None
            try:
                self._set_phase("saving", 20, "Saving FAST-LIO point cloud")
                output = await self._run_ros(
                    "source /opt/ros/foxy/setup.bash && "
                    "source /home/nvidia/ws_fastlio2/install/setup.bash && "
                    "ros2 service call /map_save std_srvs/srv/Trigger '{}'",
                    timeout=120.0,
                )
                if "success=true" not in output.replace(" ", "").lower():
                    raise MappingError("FAST-LIO did not confirm map save")
                await self._wait_for(
                    lambda: pcd_path.is_file()
                    and pcd_path.stat().st_size >= self.minimum_pcd_bytes,
                    timeout=30.0,
                    error=f"Saved PCD is smaller than {self.minimum_pcd_bytes} bytes",
                )
                await self._stop_owned_mapping_process()

                if staging.exists():
                    self._archive_failed_staging(staging)
                staging.mkdir(parents=True)
                if not self.pct_build_tool.is_file():
                    raise MappingError(f"PCT build tool does not exist: {self.pct_build_tool}")
                if not self.map_bundle_tool.is_file():
                    raise MappingError(f"Map bundle tool does not exist: {self.map_bundle_tool}")

                self._set_phase("building_tomogram", 45, "Building PCT Tomogram")
                build = await self._run_json_command(
                    [
                        sys.executable,
                        self.pct_build_tool,
                        "--pcd",
                        pcd_path,
                        "--scene",
                        self.pct_scene,
                        "--output-dir",
                        staging,
                        "--log",
                        staging / "generation.log",
                    ],
                    timeout=self.pct_build_timeout_sec,
                )
                if build.get("status") != "ready":
                    raise MappingError("PCT build did not return ready status")

                self._set_phase("validating", 75, "Validating immutable 3D bundle")
                manifest = await self._run_json_command(
                    [
                        sys.executable,
                        self.map_bundle_tool,
                        "create-3d-manifest",
                        staging,
                        "--bundle-id",
                        bundle_id,
                    ],
                    timeout=30.0,
                )
                if manifest.get("bundle_id") != bundle_id:
                    raise MappingError("3D bundle manifest has the wrong bundle ID")
                await self._run_json_command(
                    [sys.executable, self.map_bundle_tool, "validate-3d", staging],
                    timeout=30.0,
                )

                self._set_phase("activating", 90, "Activating 3D bundle atomically")
                active = await self._run_json_command(
                    [
                        sys.executable,
                        self.map_bundle_tool,
                        "promote-3d",
                        staging,
                        self.maps_dir,
                    ],
                    timeout=30.0,
                )
                if active.get("active_bundle") != bundle_id:
                    raise MappingError("Promoted 3D bundle ID does not match the request")

                self._set_phase("starting_navigation", 95, "Starting frozen navigation")
                callback_result = self._navigation_start(bundle_id)
                if inspect.isawaitable(callback_result):
                    await callback_result
                self._set_phase("nav_ready_pending", 100, "Navigation ready; motion frozen")
                return self.status()
            except asyncio.CancelledError:
                self._archive_failed_staging(staging)
                self._last_error = "Operation cancelled"
                self._set_phase("cancelled", 0, "Tomogram build cancelled")
                raise
            except Exception as exc:
                self._archive_failed_staging(staging)
                self._last_error = str(exc)
                self._set_phase("error", 0, "Tomogram build failed")
                if isinstance(exc, MappingError):
                    raise
                raise MappingError(str(exc)) from exc

    async def convert_latest(self) -> dict:
        """Compatibility alias for callers migrated in Task 8."""
        return await self.stop_build_and_activate()
