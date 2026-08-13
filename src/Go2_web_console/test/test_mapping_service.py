import asyncio
from datetime import datetime
import io
import json
from pathlib import Path
import shutil
import sys
import time
import zipfile

import pytest


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_ROOT))

from go2_web_console.mapping_service import MappingError, MappingManager  # noqa: E402


def manager_for(tmp_path, **kwargs):
    config = tmp_path / "mid360.yaml"
    config.write_text(
        '/**:\n  ros__parameters:\n    map_file_path: "/old/map.pcd"\n',
        encoding="utf-8",
    )
    return MappingManager(
        maps_dir=tmp_path / "maps",
        fastlio_config=config,
        runtime_dir=tmp_path / "runtime",
        map_bundle_tool=PACKAGE_ROOT.parents[1] / "scripts" / "map_bundle.py",
        pct_build_tool=PACKAGE_ROOT.parents[1]
        / "scripts"
        / "3d_nav"
        / "pct_build_tomogram.py",
        **kwargs,
    )


class DummyProcess:
    def __init__(self):
        self.pid = 1234
        self.running = True

    def poll(self):
        return None if self.running else 0


class FakeCommandRunner:
    def __init__(self, *, fail_at=None, entered=None, release=None):
        self.calls = []
        self.fail_at = fail_at
        self.entered = entered
        self.release = release

    async def __call__(self, arguments, *, timeout):
        arguments = [str(value) for value in arguments]
        self.calls.append((arguments, timeout))
        command = Path(arguments[1]).name if len(arguments) > 1 else ""
        action = arguments[2] if command == "map_bundle.py" else "build"
        if action == self.fail_at:
            if action == "build" and self.entered:
                self.entered.set()
                await self.release.wait()
            if action == "build-timeout":
                raise asyncio.TimeoutError
            raise MappingError(f"forced {action} failure")
        if action == "build":
            if self.fail_at == "build-timeout":
                raise asyncio.TimeoutError
            if self.entered:
                self.entered.set()
                await self.release.wait()
            output_dir = Path(arguments[arguments.index("--output-dir") + 1])
            pcd = Path(arguments[arguments.index("--pcd") + 1])
            (output_dir / "MID360.pcd").write_bytes(pcd.read_bytes())
            (output_dir / "tomogram.pickle").write_bytes(b"tomogram")
            (output_dir / "tomogram_metadata.json").write_text("{}")
            (output_dir / "pct_native_manifest.json").write_text("{}")
            (output_dir / "global_preview.json").write_text("{}")
            (output_dir / "generation.log").write_text("ok")
            return "not-json" if self.fail_at == "malformed-json" else '{"status":"ready"}'
        staging = Path(arguments[3])
        if action == "create-3d-manifest":
            bundle_id = arguments[arguments.index("--bundle-id") + 1]
            (staging / "bundle_manifest.json").write_text(
                json.dumps({"bundle_id": bundle_id}), encoding="utf-8"
            )
            return json.dumps({"bundle_id": bundle_id})
        if action == "validate-3d":
            return (staging / "bundle_manifest.json").read_text(encoding="utf-8")
        if action == "promote-3d":
            maps_root = Path(arguments[4])
            manifest = json.loads(
                (staging / "bundle_manifest.json").read_text(encoding="utf-8")
            )
            target = maps_root / "bundles" / manifest["bundle_id"]
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.move(str(staging), str(target))
            (maps_root / "active.json").write_text(
                json.dumps({"active_bundle": manifest["bundle_id"]}), encoding="utf-8"
            )
            return json.dumps({"active_bundle": manifest["bundle_id"]})
        raise AssertionError(arguments)


def test_session_config_uses_unique_output_without_changing_source(tmp_path):
    manager = manager_for(tmp_path)
    output = manager.runtime_dir / "session.yaml"
    output.parent.mkdir(parents=True)
    pcd = manager.maps_dir / "MID360_web_20260803_120000.pcd"

    manager._write_session_config(output, pcd)

    assert str(pcd) in output.read_text(encoding="utf-8")
    assert "/old/map.pcd" in manager.fastlio_config.read_text(encoding="utf-8")


def test_status_lists_only_web_generated_maps(tmp_path, monkeypatch):
    manager = manager_for(tmp_path)
    manager.maps_dir.mkdir()
    (manager.maps_dir / "MID360_web_20260803_120000.pcd").write_bytes(b"p" * 2048)
    (manager.maps_dir / "MID360_web_20260803_120000_map.yaml").write_text("map")
    (manager.maps_dir / "MID360.pcd").write_bytes(b"legacy")
    monkeypatch.setattr(manager, "_fastlio_running", lambda: False)
    monkeypatch.setattr(manager, "_livox_running", lambda: True)

    status = manager.status()

    assert [item["name"] for item in status["pointclouds"]] == [
        "MID360_web_20260803_120000.pcd"
    ]
    assert [item["name"] for item in status["maps"]] == [
        "MID360_web_20260803_120000_map.yaml"
    ]
    assert "2D" not in status["message"]
    assert "Tomogram" in status["message"]


def test_start_rejects_existing_fastlio_before_writing_files(tmp_path, monkeypatch):
    manager = manager_for(tmp_path)
    monkeypatch.setattr(manager, "_fastlio_running", lambda: True)

    with pytest.raises(MappingError, match="FAST-LIO"):
        asyncio.run(manager.start())

    assert not manager.maps_dir.exists()


def test_start_reports_active_3d_navigation_without_nav2_wording(tmp_path):
    manager = manager_for(tmp_path)

    with pytest.raises(MappingError, match="3D 导航") as error:
        asyncio.run(manager.start(nav_active=True))

    assert "Nav2" not in str(error.value)


def test_wait_for_does_not_block_event_loop(tmp_path):
    manager = manager_for(tmp_path)

    def slow_ready_check():
        time.sleep(0.2)
        return True

    async def scenario():
        waiter = asyncio.create_task(
            manager._wait_for(slow_ready_check, timeout=1.0, error="not ready")
        )
        await asyncio.sleep(0.05)
        assert not waiter.done()
        await asyncio.wait_for(waiter, timeout=1.0)

    asyncio.run(scenario())


def test_map_bundle_contains_matching_yaml_and_pgm(tmp_path):
    manager = manager_for(tmp_path)
    manager.maps_dir.mkdir()
    name = "MID360_map.yaml"
    pgm_name = "MID360_map.pgm"
    (manager.maps_dir / name).write_text(
        f"image: {manager.maps_dir / pgm_name}\nresolution: 0.05\n",
        encoding="utf-8",
    )
    (manager.maps_dir / pgm_name).write_bytes(b"P5\n1 1\n255\n\xfe")

    payload = manager.map_bundle(name)

    with zipfile.ZipFile(io.BytesIO(payload)) as archive:
        assert sorted(archive.namelist()) == sorted([name, pgm_name])
        assert archive.read(pgm_name).endswith(b"\xfe")


@pytest.mark.parametrize(
    "name",
    ["../MID360_web_20260803_120000_map.yaml", "map.yaml", "bad.zip"],
)
def test_map_bundle_rejects_non_web_or_unsafe_names(tmp_path, name):
    manager = manager_for(tmp_path)
    with pytest.raises(MappingError, match="地图名称"):
        manager.map_bundle(name)


def prepare_owned_mapping(manager, monkeypatch, *, pcd_bytes=b"pcd" * 1024):
    manager.maps_dir.mkdir(parents=True, exist_ok=True)
    source = manager.maps_dir / "MID360_web_20260812_120000.pcd"
    source.write_bytes(pcd_bytes)
    process = DummyProcess()
    manager._current_pcd = source
    manager._fastlio_process = process
    monkeypatch.setattr(manager, "_fastlio_running", lambda: process.running)
    monkeypatch.setattr(manager, "_livox_running", lambda: True)

    async def fake_ros(command, *, timeout):
        return "success=true"

    async def stop_owned():
        process.running = False
        manager._fastlio_process = None

    async def immediate_wait(predicate, *, timeout, error):
        if not predicate():
            raise MappingError(error)

    monkeypatch.setattr(manager, "_run_ros", fake_ros)
    monkeypatch.setattr(manager, "_stop_owned_mapping_process", stop_owned)
    monkeypatch.setattr(manager, "_wait_for", immediate_wait)
    return source


def test_mapping_progresses_to_active_tomogram_and_frozen_navigation(tmp_path, monkeypatch):
    now = datetime(2026, 8, 12, 12, 0, 0)
    runner = FakeCommandRunner()
    navigation_calls = []
    manager = manager_for(
        tmp_path,
        command_runner=runner,
        clock=lambda: 10.0,
        now=lambda: now,
        navigation_start=lambda bundle_id: navigation_calls.append(bundle_id),
    )
    monkeypatch.setattr(
        manager,
        "_fastlio_running",
        lambda: manager._fastlio_process is not None
        and manager._fastlio_process.running,
    )
    monkeypatch.setattr(manager, "_livox_running", lambda: True)
    monkeypatch.setattr(manager, "_ros_graph_has", lambda *_args: True)
    monkeypatch.setattr(manager, "_launch", lambda *_args: DummyProcess())

    async def ready(predicate, **_kwargs):
        assert predicate()

    monkeypatch.setattr(manager, "_wait_for", ready)

    assert manager.status()["phase"] == "idle"
    asyncio.run(manager.start())
    assert manager.status()["phase"] == "mapping"
    manager._current_pcd.write_bytes(b"pcd" * 1024)
    process = manager._fastlio_process
    monkeypatch.setattr(manager, "_fastlio_running", lambda: process.running)

    async def fake_ros(command, *, timeout):
        return "success=true"

    async def stop_owned():
        process.running = False
        manager._fastlio_process = None

    monkeypatch.setattr(manager, "_run_ros", fake_ros)
    monkeypatch.setattr(manager, "_stop_owned_mapping_process", stop_owned)
    result = asyncio.run(manager.stop_build_and_activate())

    assert result["phase"] == "nav_ready_pending"
    assert result["active_bundle"] == "MID360_web_20260812_120000"
    assert navigation_calls == ["MID360_web_20260812_120000"]
    assert [Path(call[0][1]).name for call in runner.calls] == [
        "pct_build_tomogram.py",
        "map_bundle.py",
        "map_bundle.py",
        "map_bundle.py",
    ]


@pytest.mark.parametrize(
    ("failure", "pcd_bytes", "exception"),
    [
        ("save", b"pcd" * 1024, MappingError),
        ("small-pcd", b"tiny", MappingError),
        ("build-timeout", b"pcd" * 1024, MappingError),
        ("malformed-json", b"pcd" * 1024, MappingError),
        ("validate-3d", b"pcd" * 1024, MappingError),
        ("promote-3d", b"pcd" * 1024, MappingError),
        ("cancel", b"pcd" * 1024, asyncio.CancelledError),
    ],
    ids=("save", "small-pcd", "timeout", "malformed-json", "validator", "promotion", "cancel"),
)
def test_build_failures_preserve_previous_active_bundle(
    tmp_path, monkeypatch, failure, pcd_bytes, exception
):
    runner = FakeCommandRunner(fail_at=failure)
    navigation_calls = []
    manager = manager_for(
        tmp_path,
        command_runner=runner,
        navigation_start=lambda bundle_id: navigation_calls.append(bundle_id),
    )
    prepare_owned_mapping(manager, monkeypatch, pcd_bytes=pcd_bytes)
    previous = b'{"active_bundle":"previous"}\n'
    (manager.maps_dir / "active.json").write_bytes(previous)

    if failure == "save":
        async def fail_save(command, *, timeout):
            raise MappingError("forced save failure")

        monkeypatch.setattr(manager, "_run_ros", fail_save)
    elif failure == "cancel":
        async def cancel(arguments, *, timeout):
            raise asyncio.CancelledError

        manager._command_runner = cancel

    with pytest.raises(exception):
        asyncio.run(manager.stop_build_and_activate())

    assert (manager.maps_dir / "active.json").read_bytes() == previous
    assert navigation_calls == []
    assert manager.status()["last_error"]
    if failure not in ("save", "small-pcd"):
        diagnostics = manager.runtime_dir / "map-diagnostics"
        assert any(diagnostics.iterdir())


def test_concurrent_finish_builds_only_once(tmp_path, monkeypatch):
    async def scenario():
        entered = asyncio.Event()
        release = asyncio.Event()
        runner = FakeCommandRunner(entered=entered, release=release)
        manager = manager_for(tmp_path, command_runner=runner)
        prepare_owned_mapping(manager, monkeypatch)
        first = asyncio.create_task(manager.stop_build_and_activate())
        await entered.wait()
        second = asyncio.create_task(manager.stop_build_and_activate())
        release.set()
        await first
        with pytest.raises(MappingError):
            await second
        assert sum(Path(call[0][1]).name == "pct_build_tomogram.py" for call in runner.calls) == 1

    asyncio.run(scenario())
