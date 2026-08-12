import hashlib
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import numpy as np
import pytest


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts/3d_nav/pct_build_tomogram.py"


def load_build_module():
    spec = importlib.util.spec_from_file_location("pct_build_tomogram", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


class FakeTomogram:
    calls = 0

    def __init__(self, scene):
        self.scene = scene

    def initMappingEnv(self, center, width, height, layers, slice_h0):
        self.mapping = (center, width, height, layers, slice_h0)

    def point2map(self, points):
        type(self).calls += 1
        layer = np.ones((2, 3, 4), dtype=np.float32)
        return layer, layer, layer, layer, layer, {
            "t_map": 1.0,
            "t_trav": 2.0,
            "t_simp": 3.0,
        }


def fake_modules(cuda_runtime="11040"):
    cloud = SimpleNamespace(
        points=np.asarray([[0.0, 0.0, 0.0], [1.0, 2.0, 1.0]], dtype=np.float32)
    )
    open3d = SimpleNamespace(
        __version__="0.fake",
        io=SimpleNamespace(read_point_cloud=lambda path: cloud),
    )
    cupy = SimpleNamespace(
        __version__="0.fake",
        cuda=SimpleNamespace(
            runtime=SimpleNamespace(runtimeGetVersion=lambda: cuda_runtime)
        ),
    )
    numpy = SimpleNamespace(**np.__dict__)
    numpy.__version__ = "0.fake"
    return SimpleNamespace(np=numpy, o3d=open3d, cp=cupy)


def scene_config():
    return SimpleNamespace(
        map=SimpleNamespace(resolution=0.2, ground_h=0.0, slice_dh=0.2),
        trav=SimpleNamespace(
            kernel_size=3,
            interval_min=0.1,
            interval_free=0.2,
            slope_max=0.3,
            step_max=0.4,
            standable_ratio=0.5,
            cost_barrier=1.0,
            safe_margin=0.2,
            inflation=0.1,
        ),
    )


def request(module, tmp_path, *, cancelled=lambda: False):
    pcd = tmp_path / "source.pcd"
    pcd.write_bytes(b"pcd-source")
    output = tmp_path / "output"
    output.mkdir()
    return module.BuildRequest(
        pct_root=tmp_path,
        pcd=pcd,
        scene="Building",
        output_dir=output,
        log_file=output / "generation.log",
        cancelled=cancelled,
    )


def configure_valid_runtime(module, monkeypatch):
    monkeypatch.setattr(module, "verify_pct_checkout", lambda root, audit=None: None)
    monkeypatch.setattr(
        module,
        "import_tomography",
        lambda root, scene: (FakeTomogram, scene_config(), ["tomography"]),
    )

    def write_native(root, output):
        path = output / "native_manifest.json"
        path.write_text(
            json.dumps(
                {
                    "schema_version": 1,
                    "pct_commit": module.PINNED_COMMIT,
                    "runtime": {"cuda_runtime": "11040"},
                    "artifacts": [],
                }
            ),
            encoding="utf-8",
        )
        return path, {"closure": "immutable"}

    monkeypatch.setattr(module, "write_native_manifest", write_native)
    monkeypatch.setattr(module, "verify_native_unchanged", lambda root, snap: None)


def test_build_tomogram_is_single_pass_and_hash_bound(tmp_path, monkeypatch):
    module = load_build_module()
    configure_valid_runtime(module, monkeypatch)
    FakeTomogram.calls = 0
    build_request = request(module, tmp_path)

    result = module.build_tomogram(build_request, modules=fake_modules())

    assert result["status"] == "ready"
    assert FakeTomogram.calls == 1
    assert result["pcd_sha256"] == hashlib.sha256(b"pcd-source").hexdigest()
    tomogram = build_request.output_dir / "tomogram.pickle"
    assert result["tomogram"]["sha256"] == hashlib.sha256(
        tomogram.read_bytes()
    ).hexdigest()
    assert {path.name for path in build_request.output_dir.iterdir()} == {
        "MID360.pcd",
        "tomogram.pickle",
        "tomogram_metadata.json",
        "pct_native_manifest.json",
        "global_preview.json",
        "generation.log",
    }


def test_build_rejects_nonempty_output_before_native_work(tmp_path, monkeypatch):
    module = load_build_module()
    build_request = request(module, tmp_path)
    (build_request.output_dir / "existing").write_text("occupied", encoding="utf-8")
    called = False

    def checkout(root):
        nonlocal called
        called = True

    monkeypatch.setattr(module, "verify_pct_checkout", checkout)

    with pytest.raises(ValueError, match="empty"):
        module.build_tomogram(build_request, modules=fake_modules())
    assert called is False


def test_build_rejects_missing_cuda_metadata(tmp_path, monkeypatch):
    module = load_build_module()
    configure_valid_runtime(module, monkeypatch)

    with pytest.raises(ValueError, match="CUDA"):
        module.build_tomogram(request(module, tmp_path), modules=fake_modules(None))


def test_build_rejects_wrong_pct_commit(tmp_path, monkeypatch):
    module = load_build_module()
    build_request = request(module, tmp_path)
    monkeypatch.setattr(
        module,
        "verify_pct_checkout",
        lambda root, audit=None: (_ for _ in ()).throw(ValueError("PCT commit mismatch")),
    )

    with pytest.raises(ValueError, match="PCT commit"):
        module.build_tomogram(build_request, modules=fake_modules())


def test_build_rejects_mutated_native_closure(tmp_path, monkeypatch):
    module = load_build_module()
    configure_valid_runtime(module, monkeypatch)
    monkeypatch.setattr(
        module,
        "verify_native_unchanged",
        lambda root, snap: (_ for _ in ()).throw(
            ValueError("native artifact closure mutated")
        ),
    )

    with pytest.raises(ValueError, match="closure mutated"):
        module.build_tomogram(request(module, tmp_path), modules=fake_modules())


def test_build_cancellation_is_distinct(tmp_path, monkeypatch):
    module = load_build_module()
    configure_valid_runtime(module, monkeypatch)

    with pytest.raises(module.Cancelled):
        module.build_tomogram(
            request(module, tmp_path, cancelled=lambda: True), modules=fake_modules()
        )


def test_build_reads_source_pcd_once_before_using_immutable_snapshot(
    tmp_path, monkeypatch
):
    module = load_build_module()
    configure_valid_runtime(module, monkeypatch)
    build_request = request(module, tmp_path)
    reads = 0
    real_read_bytes = Path.read_bytes

    def tracked_read(path):
        nonlocal reads
        if path == build_request.pcd:
            reads += 1
        return real_read_bytes(path)

    monkeypatch.setattr(Path, "read_bytes", tracked_read)
    module.build_tomogram(build_request, modules=fake_modules())

    assert reads == 1


def test_build_cli_is_json_only_and_has_no_goal_or_ros_surface():
    text = SCRIPT.read_text(encoding="utf-8")
    assert "point2map" in text
    assert 'Path("/home/nvidia/PCT_planner")' in text
    assert 'Path("/home/nvidia/Go2_Nav_ws/config/3d_nav/pct_runtime_audit.json")' in text
    assert "configure_native_environment" in text
    assert "--goal" not in text
    assert "TomogramPlanner" not in text
    for forbidden in ("rclpy", "/cmd_vel", "/lowcmd", "/api/sport/request"):
        assert forbidden not in text


def test_build_cli_failure_emits_exactly_one_json_line(tmp_path):
    output = tmp_path / "output"
    completed = subprocess.run(
        [
            sys.executable,
            str(SCRIPT),
            "--pcd",
            str(tmp_path / "missing.pcd"),
            "--scene",
            "Building",
            "--output-dir",
            str(output),
            "--log",
            str(output / "generation.log"),
        ],
        text=True,
        capture_output=True,
        check=False,
    )

    assert completed.returncode == 1
    assert len(completed.stdout.splitlines()) == 1
    assert json.loads(completed.stdout)["status"] == "failed"
    assert completed.stderr == ""
