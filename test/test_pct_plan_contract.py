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
SCRIPT_DIR = ROOT / "scripts/3d_nav"
PLAN_SCRIPT = SCRIPT_DIR / "pct_plan_route.py"
VALIDATOR_SCRIPT = SCRIPT_DIR / "validate_pct_bundle.py"
MAP_BUNDLE_SCRIPT = ROOT / "scripts/map_bundle.py"


def load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


class FakePlanner:
    route = np.asarray([[0.0, 0.0, 0.1], [1.0, 0.0, 0.1]])
    loads = 0

    def __init__(self, config):
        self.tomo_dir = None
        self.start_idx = [0]
        self.end_idx = [0]

    def loadTomogram(self, name):
        assert name == "tomogram"
        type(self).loads += 1

    def plan(self, start, goal):
        return type(self).route


def active_record(module, tmp_path, digest="a" * 64):
    root = tmp_path / "bundle"
    root.mkdir()
    (root / "tomogram.pickle").write_bytes(b"bound-tomogram")
    return module.ActiveBundle(
        root=root,
        manifest_sha256=digest,
        pct_root=tmp_path,
    )


def validated_bundle(digest="a" * 64, *, layers=2):
    return {
        "bundle_id": "site-1",
        "manifest_sha256": digest,
        "metadata": {
            "center": [0.0, 0.0],
            "resolution": 0.2,
            "map_dim": [20, 20],
            "n_layers": layers,
            "slice_h0": 0.0,
            "slice_dh": 0.2,
            "scene": "Building",
        },
        "native_manifest": {
            "pct_commit": "35cd73fd82bcd51bc538429294af7646b2a09815",
            "artifacts": [{"resolved_path": "/pct/lib.so", "size": 1, "sha256": "c" * 64}],
        },
    }


def configure_plan(module, monkeypatch, record):
    monkeypatch.setattr(
        module,
        "validate_pct_bundle",
        lambda root, expected_manifest_sha256: record,
    )
    monkeypatch.setattr(module, "verify_pct_checkout", lambda root, audit=None: None)
    monkeypatch.setattr(
        module, "verify_native_manifest_unchanged", lambda root, manifest: None
    )
    monkeypatch.setattr(
        module,
        "import_planner",
        lambda root, old_paths: (lambda: object(), FakePlanner),
    )


def test_plan_route_loads_existing_tomogram_and_binds_bundle(tmp_path, monkeypatch):
    module = load_module("pct_plan_route", PLAN_SCRIPT)
    active = active_record(module, tmp_path)
    record = validated_bundle(active.manifest_sha256)
    configure_plan(module, monkeypatch, record)
    FakePlanner.route = np.asarray([[0.0, 0.0, 0.1], [1.0, 0.0, 0.1]])
    FakePlanner.loads = 0

    result = module.plan_route(active, start=[0.0, 0.0], goal=[1.0, 0.0])

    assert result["status"] == "reachable"
    assert result["bundle_sha256"] == active.manifest_sha256
    assert result["route"]["points"] == [[0.0, 0.0, 0.1], [1.0, 0.0, 0.1]]
    assert len(result["route"]["sha256"]) == 64
    assert FakePlanner.loads == 1


def test_runtime_check_loads_hash_bound_tomogram_and_rechecks_closure(
    tmp_path, monkeypatch
):
    module = load_module("pct_runtime_check", PLAN_SCRIPT)
    active = active_record(module, tmp_path)
    record = validated_bundle(active.manifest_sha256)
    calls = {"bundle": 0, "native": 0, "checkout": 0}

    def validate(root, expected):
        calls["bundle"] += 1
        return record

    def verify_native(root, manifest):
        calls["native"] += 1

    def verify_checkout(root, audit=None):
        calls["checkout"] += 1

    monkeypatch.setattr(module, "validate_pct_bundle", validate)
    monkeypatch.setattr(module, "verify_pct_checkout", verify_checkout)
    monkeypatch.setattr(module, "verify_native_manifest_unchanged", verify_native)
    monkeypatch.setattr(
        module,
        "import_planner",
        lambda root, old_paths: (lambda: object(), FakePlanner),
    )
    FakePlanner.loads = 0

    result = module.check_runtime(active)

    assert result == {
        "status": "ready",
        "bundle_sha256": active.manifest_sha256,
    }
    assert calls == {"bundle": 2, "native": 2, "checkout": 2}
    assert FakePlanner.loads == 1


@pytest.mark.parametrize("position", [[float("nan"), 0.0], [0.0, float("inf")]])
def test_plan_rejects_nonfinite_coordinates(tmp_path, monkeypatch, position):
    module = load_module("pct_plan_route", PLAN_SCRIPT)
    active = active_record(module, tmp_path)
    configure_plan(module, monkeypatch, validated_bundle())

    with pytest.raises(ValueError, match="finite"):
        module.plan_route(active, start=position, goal=[1.0, 0.0])


def test_plan_rejects_out_of_bounds_layer(tmp_path, monkeypatch):
    module = load_module("pct_plan_route", PLAN_SCRIPT)
    active = active_record(module, tmp_path)
    configure_plan(module, monkeypatch, validated_bundle(layers=2))

    with pytest.raises(ValueError, match="layer"):
        module.plan_route(
            active, start=[0.0, 0.0], goal=[1.0, 0.0], goal_layer=2
        )


def test_plan_binds_endpoint_heights_to_requested_layers(tmp_path, monkeypatch):
    module = load_module("pct_plan_route", PLAN_SCRIPT)
    active = active_record(module, tmp_path)
    configure_plan(module, monkeypatch, validated_bundle())
    FakePlanner.route = np.asarray([[0.0, 0.0, 0.4], [1.0, 0.0, 0.1]])

    with pytest.raises(ValueError, match="start layer"):
        module.plan_route(active, start=[0.0, 0.0], goal=[1.0, 0.0])


def test_plan_rejects_stale_bundle_sha(tmp_path, monkeypatch):
    module = load_module("pct_plan_route", PLAN_SCRIPT)
    active = active_record(module, tmp_path, digest="a" * 64)
    configure_plan(module, monkeypatch, validated_bundle("b" * 64))

    with pytest.raises(ValueError, match="stale bundle SHA"):
        module.plan_route(active, start=[0.0, 0.0], goal=[1.0, 0.0])


def test_plan_returns_explicit_unreachable(tmp_path, monkeypatch):
    module = load_module("pct_plan_route", PLAN_SCRIPT)
    active = active_record(module, tmp_path)
    configure_plan(module, monkeypatch, validated_bundle())
    FakePlanner.route = None

    result = module.plan_route(active, start=[0.0, 0.0], goal=[1.0, 0.0])

    assert result["status"] == "unreachable"
    assert result["route"] is None


def test_plan_rejects_nonfinite_native_route(tmp_path, monkeypatch):
    module = load_module("pct_plan_route", PLAN_SCRIPT)
    active = active_record(module, tmp_path)
    configure_plan(module, monkeypatch, validated_bundle())
    FakePlanner.route = np.asarray([[0.0, 0.0, 0.0], [np.nan, 1.0, 0.0]])

    with pytest.raises(ValueError, match="non-finite"):
        module.plan_route(active, start=[0.0, 0.0], goal=[1.0, 0.0])


def test_plan_rejects_route_for_a_different_goal(tmp_path, monkeypatch):
    module = load_module("pct_plan_route", PLAN_SCRIPT)
    active = active_record(module, tmp_path)
    configure_plan(module, monkeypatch, validated_bundle())
    FakePlanner.route = np.asarray([[0.0, 0.0, 0.0], [4.0, 0.0, 0.0]])

    with pytest.raises(ValueError, match="goal"):
        module.plan_route(active, start=[0.0, 0.0], goal=[1.0, 0.0])


@pytest.mark.parametrize(
    "route,error",
    [
        (np.asarray([[0.0, 0.0, 0.1], [3.0, 0.0, 0.1]]), "segment"),
        (np.asarray([[0.0, 0.0, 0.1], [1.9, 0.0, 0.1], [0.5, 0.0, 0.1]]), "map"),
        (np.asarray([[0.0, 0.0, 0.1], [1.0, 0.0, 1.0]]), "height"),
    ],
)
def test_plan_rejects_unsafe_route_geometry(tmp_path, monkeypatch, route, error):
    module = load_module("pct_plan_route", PLAN_SCRIPT)
    active = active_record(module, tmp_path)
    record = validated_bundle()
    if error == "map":
        record["metadata"]["map_dim"] = [10, 10]
    elif error == "segment":
        record["metadata"]["map_dim"] = [40, 40]
    configure_plan(module, monkeypatch, record)
    FakePlanner.route = route

    with pytest.raises(ValueError, match=error):
        module.plan_route(
            active,
            start=route[0, :2].tolist(),
            goal=route[-1, :2].tolist(),
        )


def test_plan_revalidates_bundle_after_native_planning(tmp_path, monkeypatch):
    module = load_module("pct_plan_route", PLAN_SCRIPT)
    active = active_record(module, tmp_path)
    record = validated_bundle()
    calls = 0

    def validate(root, expected):
        nonlocal calls
        calls += 1
        if calls == 2:
            raise ValueError("Tomogram SHA-256 mismatch after planning")
        return record

    configure_plan(module, monkeypatch, record)
    monkeypatch.setattr(module, "validate_pct_bundle", validate)
    FakePlanner.route = np.asarray([[0.0, 0.0, 0.1], [1.0, 0.0, 0.1]])

    with pytest.raises(ValueError, match="after planning"):
        module.plan_route(active, start=[0.0, 0.0], goal=[1.0, 0.0])
    assert calls == 2


def test_plan_rejects_mutated_native_closure(tmp_path, monkeypatch):
    module = load_module("pct_plan_route", PLAN_SCRIPT)
    active = active_record(module, tmp_path)
    configure_plan(module, monkeypatch, validated_bundle())
    monkeypatch.setattr(
        module,
        "verify_native_manifest_unchanged",
        lambda root, manifest: (_ for _ in ()).throw(
            ValueError("native artifact closure mutated")
        ),
    )

    with pytest.raises(ValueError, match="closure mutated"):
        module.plan_route(active, start=[0.0, 0.0], goal=[1.0, 0.0])


def test_plan_cancellation_is_distinct(tmp_path):
    module = load_module("pct_plan_route", PLAN_SCRIPT)
    active = active_record(module, tmp_path)

    with pytest.raises(module.Cancelled):
        module.plan_route(
            active,
            start=[0.0, 0.0],
            goal=[1.0, 0.0],
            cancelled=lambda: True,
        )


def write_bundle(root):
    map_bundle = load_module("map_bundle_for_pct", MAP_BUNDLE_SCRIPT)
    root.mkdir()
    payloads = {
        "MID360.pcd": b"pcd",
        "tomogram.pickle": b"bound-tomogram",
        "tomogram_metadata.json": json.dumps(
            {
                "shape": [5, 2, 3, 4],
                "center": [0.0, 0.0],
                "resolution": 0.2,
                "map_dim": [3, 4],
                "n_layers": 2,
                "slice_h0": 0.2,
                "slice_dh": 0.2,
                "scene": "Building",
                "runtime": {
                    "python": "3.10",
                    "numpy": "1",
                    "open3d": "1",
                    "cupy": "1",
                    "cuda_runtime": "11040",
                },
            }
        ).encode(),
        "pct_native_manifest.json": json.dumps(
            {
                "pct_commit": "35cd73fd82bcd51bc538429294af7646b2a09815",
                "artifacts": [{"resolved_path":"/pct/lib.so","size":1,"sha256":"cccccccccccccccccccccccccccccccccccccccccccccccccccccccccccccccc"}],
            }
        ).encode(),
        "global_preview.json": b'{"frame_id":"map","points":[]}',
        "generation.log": b"done",
    }
    for name, data in payloads.items():
        (root / name).write_bytes(data)
    metadata_path = root / "tomogram_metadata.json"
    metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
    metadata.update(
        {
            "frame_id": "map",
            "pct_commit": "35cd73fd82bcd51bc538429294af7646b2a09815",
            "pcd_sha256": hashlib.sha256((root / "MID360.pcd").read_bytes()).hexdigest(),
            "native_manifest_sha256": hashlib.sha256(
                (root / "pct_native_manifest.json").read_bytes()
            ).hexdigest(),
        }
    )
    metadata_path.write_text(json.dumps(metadata), encoding="utf-8")
    map_bundle.create_3d_manifest(root, bundle_id="site-1")
    return hashlib.sha256((root / "bundle_manifest.json").read_bytes()).hexdigest()


def rebind_bundle(root):
    map_bundle = load_module("map_bundle_for_pct_rebind", MAP_BUNDLE_SCRIPT)
    map_bundle.create_3d_manifest(root, bundle_id="site-1")
    return hashlib.sha256((root / "bundle_manifest.json").read_bytes()).hexdigest()


def test_pct_bundle_validator_rejects_tomogram_hash_mismatch(tmp_path):
    module = load_module("validate_pct_bundle", VALIDATOR_SCRIPT)
    root = tmp_path / "bundle"
    digest = write_bundle(root)
    assert module.validate_pct_bundle(root, digest)["manifest_sha256"] == digest
    (root / "tomogram.pickle").write_bytes(b"bound-tomograX")

    with pytest.raises(ValueError, match="SHA-256"):
        module.validate_pct_bundle(root, digest)


def test_pct_bundle_validator_rejects_missing_cuda_and_wrong_commit(tmp_path):
    module = load_module("validate_pct_bundle", VALIDATOR_SCRIPT)
    root = tmp_path / "bundle"
    digest = write_bundle(root)
    metadata_path = root / "tomogram_metadata.json"
    metadata = json.loads(metadata_path.read_text())
    metadata["runtime"]["cuda_runtime"] = None
    metadata_path.write_text(json.dumps(metadata), encoding="utf-8")
    digest = rebind_bundle(root)

    with pytest.raises(ValueError, match="CUDA|runtime"):
        module.validate_pct_bundle(root, digest)

    metadata["runtime"]["cuda_runtime"] = "11040"
    metadata_path.write_text(json.dumps(metadata), encoding="utf-8")
    native_path = root / "pct_native_manifest.json"
    native = json.loads(native_path.read_text())
    native["pct_commit"] = "wrong"
    native_path.write_text(json.dumps(native), encoding="utf-8")
    metadata["native_manifest_sha256"] = hashlib.sha256(
        native_path.read_bytes()
    ).hexdigest()
    metadata_path.write_text(json.dumps(metadata), encoding="utf-8")
    digest = rebind_bundle(root)
    with pytest.raises(ValueError, match="PCT commit"):
        module.validate_pct_bundle(root, digest)


def test_pct_bundle_validator_has_no_hash_bypass(tmp_path):
    module = load_module("validate_pct_bundle", VALIDATOR_SCRIPT)
    root = tmp_path / "bundle"
    digest = write_bundle(root)

    with pytest.raises(TypeError):
        module.validate_pct_bundle(root, digest, verify_manifest_hash=False)


def test_plan_source_never_rebuilds_or_exposes_motion():
    text = PLAN_SCRIPT.read_text(encoding="utf-8")
    assert "loadTomogram" in text
    assert "point2map" not in text
    assert 'Path("/home/nvidia/PCT_planner")' in text
    assert 'Path("/home/nvidia/Go2_Nav_ws/config/3d_nav/pct_runtime_audit.json")' in text
    assert "configure_native_environment" in text
    assert "--check-runtime" in text
    for forbidden in ("rclpy", "/cmd_vel", "/lowcmd", "/api/sport/request"):
        assert forbidden not in text


def test_plan_cli_failure_emits_exactly_one_json_line(tmp_path):
    completed = subprocess.run(
        [
            sys.executable,
            str(PLAN_SCRIPT),
            "--bundle",
            str(tmp_path / "missing-bundle"),
            "--bundle-sha256",
            "a" * 64,
            "--start",
            "0",
            "0",
            "--goal",
            "1",
            "0",
            "--start-layer",
            "0",
            "--goal-layer",
            "0",
            "--output",
            str(tmp_path / "route.json"),
            "--log",
            str(tmp_path / "route.log"),
        ],
        text=True,
        capture_output=True,
        check=False,
    )

    assert completed.returncode == 1
    assert len(completed.stdout.splitlines()) == 1
    assert json.loads(completed.stdout)["status"] == "failed"
    assert completed.stderr == ""
