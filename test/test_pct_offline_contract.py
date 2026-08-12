import csv
import hashlib
import importlib.util
import json
import os
import pickle
import shutil
import subprocess
import sys
import sysconfig
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest


ROOT = Path(__file__).resolve().parents[1]
RUNNER = ROOT / "scripts/3d_nav/run_pct_offline.sh"
DRIVER = ROOT / "scripts/3d_nav/pct_offline_driver.py"
VALIDATOR = ROOT / "scripts/3d_nav/validate_pct_route.py"
PINNED_COMMIT = "35cd73fd82bcd51bc538429294af7646b2a09815"


def load_validator():
    spec = importlib.util.spec_from_file_location("validate_pct_route", VALIDATOR)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def load_driver():
    spec = importlib.util.spec_from_file_location("pct_offline_driver", DRIVER)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def write_result(tmp_path, points=None, *, status="reachable"):
    points = points if points is not None else [[0.0, 0.0, 0.5], [1.0, 0.0, 0.5]]
    pcd_path = tmp_path / "map.pcd"
    pcd_path.write_bytes(b"fixture pcd")
    pcd_sha = hashlib.sha256(pcd_path.read_bytes()).hexdigest()
    native_artifacts = []
    for role in ("a_star", "ele_planner", "traj_opt", "common_smoothing", "gtsam", "metis"):
        artifact = tmp_path / f"native_{role}.so"
        artifact.write_bytes(role.encode())
        native_artifacts.append({
            "role": role,
            "path": str(artifact),
            "logical_path": str(artifact),
            "logical_paths": [str(artifact)],
            "resolved_path": str(artifact.resolve()),
            "size": artifact.stat().st_size,
            "sha256": hashlib.sha256(artifact.read_bytes()).hexdigest(),
            "referenced_by": [],
            **({"ldd": "libfixture.so => /fixture/libfixture.so"}
               if role in ("a_star", "ele_planner", "traj_opt") else {}),
        })
    for name in (
        "liba_star_search.so",
        "libgpmp_optimizer.so",
        "libmap_manager.so",
        "libele_planner_lib.so",
    ):
        artifact = tmp_path / name
        artifact.write_bytes(name.encode())
        native_artifacts.append({
            "role": f"dependency:{name}",
            "path": str(artifact),
            "logical_path": str(artifact),
            "logical_paths": [str(artifact)],
            "resolved_path": str(artifact.resolve()),
            "size": artifact.stat().st_size,
            "sha256": hashlib.sha256(artifact.read_bytes()).hexdigest(),
            "referenced_by": ["a_star"],
        })
    native_manifest = {
        "schema_version": 1,
        "pct_commit": PINNED_COMMIT,
        "ext_suffix": ".fixture.so",
        "ld_library_path": (
            f"{tmp_path / 'planner/lib'}:"
            f"{tmp_path / 'planner/lib/3rdparty/gtsam-4.1.1/install/lib'}"
        ),
        "artifacts": native_artifacts,
    }
    native_path = tmp_path / "native_manifest.json"
    native_path.write_text(json.dumps(native_manifest), encoding="utf-8")
    native_sha = hashlib.sha256(native_path.read_bytes()).hexdigest()
    request = {
        "start": [0.0, 0.0],
        "goal": [1.0, 0.0],
        "start_layer": 0,
        "goal_layer": 0,
    }
    runtime = {
        "python": "3.8.10",
        "numpy": "1.24.0",
        "open3d": "0.17.0",
        "cupy": "9.6.0",
        "cuda_runtime": "11040",
    }
    scene_parameters = {"resolution": 0.1, "ground_h": 0.0, "slice_dh": 0.5}
    ground_height = {
        "base_scene": "Building",
        "official_ground_h": 0.0,
        "override_present": False,
        "declared_ground_h": None,
        "effective_ground_h": 0.0,
    }
    request["ground_height"] = dict(ground_height)
    input_manifest = {
        "schema_version": 1,
        "pct_commit": PINNED_COMMIT,
        "pct_root": str(tmp_path),
        "pcd": str(pcd_path),
        "pcd_sha256": pcd_sha,
        "scene": "Building",
        "scene_parameters": scene_parameters,
        "ground_height": dict(ground_height),
        "runtime": runtime,
        "request": {**request, "expected_status": status},
        "native_manifest": {"file": native_path.name, "sha256": native_sha},
    }
    input_path = tmp_path / "input_manifest.json"
    input_path.write_text(json.dumps(input_manifest), encoding="utf-8")
    input_sha = hashlib.sha256(input_path.read_bytes()).hexdigest()
    tomogram_path = tmp_path / "tomogram.pickle"
    with tomogram_path.open("wb") as stream:
        pickle.dump({
            "data": np.zeros((5, 1, 2, 2), dtype=np.float16),
            "resolution": 0.1,
            "center": np.array([0.0, 0.0]),
            "slice_h0": 0.5,
            "slice_dh": 0.5,
        }, stream, protocol=pickle.HIGHEST_PROTOCOL)
    tomogram_sha = hashlib.sha256(tomogram_path.read_bytes()).hexdigest()
    route_record = None
    if status == "reachable":
        route_path = tmp_path / "route.csv"
        with route_path.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream, lineterminator="\n")
            writer.writerow(["x", "y", "z"])
            writer.writerows(points)
        route_record = {
            "points": points,
            "point_count": len(points),
            "csv": "route.csv",
            "csv_sha256": hashlib.sha256(route_path.read_bytes()).hexdigest(),
        }
    result = {
        "schema_version": 1,
        "status": status,
        "expected_status": status,
        "provenance": {
            "pct_commit": PINNED_COMMIT,
            "pcd_sha256": pcd_sha,
            "scene": "Building",
            "scene_parameters": scene_parameters,
            "ground_height": dict(ground_height),
            "runtime": runtime,
            "native_manifest_sha256": native_sha,
        },
        "evidence": {
            "input_manifest": {"file": input_path.name, "sha256": input_sha},
            "native_manifest": {"file": native_path.name, "sha256": native_sha},
        },
        "request": request,
        "tomogram": {
            "file": tomogram_path.name,
            "sha256": tomogram_sha,
            "shape": [5, 1, 2, 2],
            "center": [0.0, 0.0],
            "resolution": 0.1,
            "slice_h0": 0.5,
            "slice_dh": 0.5,
            "ground_height": dict(ground_height),
        },
        "timings_ms": {
            "generation_wall": 10.0,
            "tomography_wall": 8.0,
            "planning_wall": 2.0,
            "tomography_gpu": {
                "t_map": 1.0,
                "t_trav": 2.0,
                "t_simp": 3.0,
                "total": 6.0,
            },
        },
        "route": route_record,
    }
    result_path = tmp_path / "result.json"
    result_path.write_text(json.dumps(result), encoding="utf-8")
    return result_path, result


def run_validator(result_path, expected="reachable", *extra):
    return subprocess.run(
        [
            sys.executable,
            str(VALIDATOR),
            "--result",
            str(result_path),
            "--expected-status",
            expected,
            *extra,
        ],
        text=True,
        capture_output=True,
        check=False,
    )


def test_shell_contract_is_staging_scoped_atomic_and_non_ros():
    text = RUNNER.read_text(encoding="utf-8")
    combined = text + DRIVER.read_text(encoding="utf-8")
    for flag in (
        "--pct-root", "--pcd", "--scene", "--output-dir", "--start",
        "--goal", "--start-layer", "--goal-layer", "--expected-status",
        "--ground-height",
    ):
        assert flag in text
    assert "/home/nvidia/Go2_Nav_ws_staging/3d-nav-feasibility-" in text
    assert "/artifacts/3d_nav_feasibility/pct/" in text
    assert PINNED_COMMIT in text
    assert text.count("status --porcelain --untracked-files=all") >= 2
    assert "PYTHONDONTWRITEBYTECODE=1" in text
    assert "sys.dont_write_bytecode = True" in combined
    assert "sha256sum" in text
    assert "mktemp -d" in text
    assert "mv --" in text
    assert "tomogram.pickle" in combined
    assert "stdout.log" in text and "stderr.log" in text
    expected_ld = (
        'controlled_ld_library_path="$pct_root/planner/lib:'
        '$pct_root/planner/lib/3rdparty/gtsam-4.1.1/install/lib"'
    )
    assert expected_ld in text
    assert 'LD_LIBRARY_PATH="$controlled_ld_library_path"' in text
    assert "$LD_LIBRARY_PATH" not in text
    for forbidden in (
        "roscore", "rosmaster", "rospy", "nav_msgs", "sensor_msgs", "rviz",
        "ros2 ", "/cmd_vel", "sudo ", "rm -rf",
    ):
        assert forbidden not in combined.lower()


def test_shell_cleans_only_unpromoted_exact_temporary_directory():
    text = RUNNER.read_text(encoding="utf-8")
    assert "cleanup_temporary()" in text
    assert 'resolved_temporary="$(realpath -m -- "$temporary_dir")"' in text
    assert '[[ "$(dirname -- "$resolved_temporary")" == "$output_parent" ]]' in text
    assert '[[ "$(basename -- "$resolved_temporary")" == "$temporary_prefix"* ]]' in text
    assert 'find "$resolved_temporary" -depth -delete' in text
    for signal in ("EXIT", "HUP", "INT", "TERM"):
        assert signal in text[text.index("temporary_dir=\"$(mktemp -d"):]
    assert text.index("trap cleanup_temporary EXIT") > text.index("temporary_dir=\"$(mktemp -d")
    promotion = text.index('mv -- "$temporary_dir" "$output_dir"')
    assert text.index('temporary_dir=""', promotion) > promotion
    assert 'cleanup_capture_directory "$capture_dir"' in text
    assert 'resolved_capture_directory="$(realpath -m -- "$candidate")"' in text
    assert 'find "$resolved_capture_directory" -depth -delete' in text
    assert text.index("trap - EXIT HUP INT TERM", promotion) > promotion


def test_runner_atomically_moves_capture_before_private_validation():
    text = RUNNER.read_text(encoding="utf-8")
    invocation = text.index('python3 "$SCRIPT_DIR/pct_offline_driver.py"')
    assert '>"$temporary_dir/stdout.log"' not in text[:invocation + 200]
    assert '${temporary_dir}.stdout.log' not in text
    assert '${temporary_dir}.stderr.log' not in text
    assert 'capture_dir="$(mktemp -d "$output_parent/${capture_prefix}XXXXXX")"' in text
    assert 'chmod 700 -- "$temporary_dir"' in text
    assert 'chmod 700 -- "$capture_dir"' in text
    assert 'stdout_capture="$capture_dir/stdout.log"' in text
    assert 'stderr_capture="$capture_dir/stderr.log"' in text
    assert '>"$stdout_capture" 2>"$stderr_capture"' in text
    private_assignment = text.index('private_capture_dir="$temporary_dir/.capture"', invocation)
    target_gate = text.index(
        '[[ -e "$private_capture_dir" || -L "$private_capture_dir" ]]',
        private_assignment,
    )
    atomic_move = text.index('mv -T -- "$capture_dir" "$private_capture_dir"', target_gate)
    clear_external = text.index('capture_dir=""', atomic_move)
    validate_private = text.index("validate_private_capture_evidence", clear_external)
    assert invocation < private_assignment < target_gate < atomic_move < clear_external < validate_private
    assert "validate_capture_evidence()" not in text
    assert '[[ -d "$private_capture_dir" && ! -L "$private_capture_dir" ]]' in text
    assert '[[ -f "$stdout_capture" && ! -L "$stdout_capture" ]]' in text
    assert '[[ -f "$stderr_capture" && ! -L "$stderr_capture" ]]' in text
    move_stdout = text.index('mv -T -- "$stdout_capture" "$temporary_dir/stdout.log"')
    move_stderr = text.index('mv -T -- "$stderr_capture" "$temporary_dir/stderr.log"')
    remove_private = text.index('rmdir -- "$private_capture_dir"', move_stderr)
    assert validate_private < move_stdout < move_stderr < remove_private
    assert 'rmdir -- "$capture_dir"' not in text


def test_runner_validates_only_moved_private_capture_after_source_replacement_window():
    text = RUNNER.read_text(encoding="utf-8")
    invocation = text.index('python3 "$SCRIPT_DIR/pct_offline_driver.py"')
    atomic_move = text.index('mv -T -- "$capture_dir" "$private_capture_dir"', invocation)
    validation_call = text.index('if ! validate_private_capture_evidence; then', atomic_move)
    between_driver_and_move = text[invocation:atomic_move]
    assert "validate_" not in between_driver_and_move
    assert text.index('capture_dir=""', atomic_move) < validation_call
    assert text.index(
        'stdout_capture="$private_capture_dir/stdout.log"', atomic_move
    ) < validation_call
    assert text.index(
        'stderr_capture="$private_capture_dir/stderr.log"', atomic_move
    ) < validation_call
    function_start = text.index("validate_private_capture_evidence()")
    function_end = text.index("\n}\n", function_start)
    function_body = text[function_start:function_end]
    assert 'realpath -e -- "$private_capture_dir"' in function_body
    assert '[[ "$(dirname -- "$resolved_private_capture_directory")" == "$resolved_temporary_directory" ]]' in function_body
    assert '[[ "$(basename -- "$resolved_private_capture_directory")" == ".capture" ]]' in function_body
    assert '"$capture_dir"' not in function_body


def test_driver_uses_only_pure_upstream_apis_and_explicit_layers():
    text = DRIVER.read_text(encoding="utf-8")
    assert "Tomogram(scene_cfg)" in text
    assert ".initMappingEnv(" in text
    assert ".point2map(" in text
    assert "TomogramPlanner" in text
    assert "planner.tomo_dir" in text
    assert "planner.start_idx[0] = args.start_layer" in text
    assert "planner.end_idx[0] = args.goal_layer" in text
    assert "sys.modules[\"utils\"]" in text
    assert "open3d" in text
    assert "float16" in text
    assert "Tomography(" not in text
    assert text.count('"ground_height": dict(ground_height)') == 5
    assert 'slice_h0 = float(ground_height["effective_ground_h"] + slice_dh)' in text
    assert text.count('"expected_status": args.expected_status') == 2
    assert "args.expected_status or status" not in text
    assert text.index('"expected_status": args.expected_status') < text.index(
        "tomogram.point2map(points)"
    )
    runner = RUNNER.read_text(encoding="utf-8")
    assert 'if [[ -z "$expected_status" ]]' not in runner
    assert "json.load(open" not in runner


def test_expected_status_is_mandatory_before_runner_output_or_driver_invocation(tmp_path):
    bash = None
    if os.name == "nt":
        candidate = Path("C:/Program Files/Git/bin/bash.exe")
        bash = str(candidate) if candidate.is_file() else None
    if bash is None:
        bash = shutil.which("bash")
    if bash is None:
        pytest.skip("bash is required for the shell contract check")
    output_dir = tmp_path / "must-not-exist"
    completed = subprocess.run(
        [
            bash,
            RUNNER.relative_to(ROOT).as_posix(),
            "--pct-root", "/does/not/exist",
            "--pcd", "/does/not/exist.pcd",
            "--scene", "Building",
            "--output-dir", str(output_dir),
            "--start", "0", "0",
            "--goal", "1", "0",
            "--start-layer", "0",
            "--goal-layer", "0",
        ],
        text=True,
        capture_output=True,
        check=False,
        cwd=ROOT,
    )
    assert completed.returncode == 2
    assert "expected_status" in completed.stderr
    assert not output_dir.exists()

    driver_output = tmp_path / "driver-must-not-exist"
    driver = subprocess.run(
        [
            sys.executable,
            str(DRIVER),
            "--pct-root", str(tmp_path),
            "--pcd", str(tmp_path / "missing.pcd"),
            "--scene", "Building",
            "--output-dir", str(driver_output),
            "--start", "0", "0",
            "--goal", "1", "0",
            "--start-layer", "0",
            "--goal-layer", "0",
        ],
        text=True,
        capture_output=True,
        check=False,
    )
    assert driver.returncode == 2
    assert "--expected-status" in driver.stderr
    assert not driver_output.exists()


@pytest.mark.parametrize("declared", ["reachable", "unreachable"])
def test_driver_parser_preserves_explicit_expected_status(monkeypatch, declared):
    module = load_driver()
    monkeypatch.setattr(
        sys,
        "argv",
        [
            str(DRIVER),
            "--pct-root", "/tmp/pct",
            "--pcd", "/tmp/map.pcd",
            "--scene", "Building",
            "--output-dir", "/tmp/output",
            "--start", "0", "0",
            "--goal", "1", "0",
            "--start-layer", "0",
            "--goal-layer", "0",
            "--expected-status", declared,
        ],
    )
    assert module.parse_args().expected_status == declared


def driver_argv(*extra):
    return [
        str(DRIVER),
        "--pct-root", "/tmp/pct",
        "--pcd", "/tmp/map.pcd",
        "--scene", "Building",
        "--output-dir", "/tmp/output",
        "--start", "0", "0",
        "--goal", "1", "0",
        "--start-layer", "0",
        "--goal-layer", "0",
        "--expected-status", "reachable",
        *extra,
    ]


def test_ground_height_parser_is_optional_finite_and_single_use(monkeypatch):
    driver = load_driver()
    monkeypatch.setattr(sys, "argv", driver_argv())
    assert driver.parse_args().ground_height is None
    monkeypatch.setattr(sys, "argv", driver_argv("--ground-height", "-0.9"))
    assert driver.parse_args().ground_height == pytest.approx(-0.9)
    for values in (("--ground-height", "nan"), ("--ground-height", "inf")):
        monkeypatch.setattr(sys, "argv", driver_argv(*values))
        with pytest.raises(SystemExit):
            driver.parse_args()
    monkeypatch.setattr(
        sys,
        "argv",
        driver_argv("--ground-height", "-0.9", "--ground-height", "-1.0"),
    )
    with pytest.raises(SystemExit):
        driver.parse_args()


def test_ground_height_override_changes_only_scene_ground_h():
    driver = load_driver()
    scene_cfg = SimpleNamespace(
        map=SimpleNamespace(resolution=0.1, ground_h=0.0, slice_dh=0.2),
        trav=SimpleNamespace(
            kernel_size=3,
            interval_min=0.1,
            interval_free=0.2,
            slope_max=0.3,
            step_max=0.4,
            standable_ratio=0.5,
            cost_barrier=0.6,
            safe_margin=0.7,
            inflation=0.8,
        ),
    )
    original = driver.scene_parameters(scene_cfg)
    default_record = driver.apply_ground_height(scene_cfg, "Building", None)
    assert driver.scene_parameters(scene_cfg) == original
    assert default_record == {
        "base_scene": "Building",
        "official_ground_h": 0.0,
        "override_present": False,
        "declared_ground_h": None,
        "effective_ground_h": 0.0,
    }
    override_record = driver.apply_ground_height(scene_cfg, "Building", -0.9)
    changed = driver.scene_parameters(scene_cfg)
    assert changed == {**original, "ground_h": -0.9}
    assert override_record == {
        "base_scene": "Building",
        "official_ground_h": 0.0,
        "override_present": True,
        "declared_ground_h": -0.9,
        "effective_ground_h": -0.9,
    }
    scene_cfg.map.ground_h = 0.1
    with pytest.raises(ValueError, match="official ground_h"):
        driver.apply_ground_height(scene_cfg, "Building", None)


def test_runner_rejects_nonfinite_and_duplicate_ground_height_before_output(tmp_path):
    bash = None
    if os.name == "nt":
        candidate = Path("C:/Program Files/Git/bin/bash.exe")
        bash = str(candidate) if candidate.is_file() else None
    if bash is None:
        bash = shutil.which("bash")
    if bash is None:
        pytest.skip("bash is required for the shell contract check")
    shim_dir = tmp_path / "bin"
    shim_dir.mkdir()
    python3_shim = shim_dir / "python3"
    python3_shim.write_text(
        f'#!/bin/sh\nexec "{Path(sys.executable).as_posix()}" "$@"\n',
        encoding="utf-8",
    )
    python3_shim.chmod(0o700)
    environment = os.environ.copy()
    environment["PATH"] = f"{shim_dir}{os.pathsep}{environment['PATH']}"
    base = [
        bash,
        RUNNER.relative_to(ROOT).as_posix(),
        "--pct-root", "/does/not/exist",
        "--pcd", "/does/not/exist.pcd",
        "--scene", "Building",
        "--output-dir", str(tmp_path / "must-not-exist"),
        "--start", "0", "0",
        "--goal", "1", "0",
        "--start-layer", "0",
        "--goal-layer", "0",
        "--expected-status", "reachable",
    ]
    for extra, needle in (
        (["--ground-height", "nan"], "finite"),
        (["--ground-height", "inf"], "finite"),
        (["--ground-height", "-0.9", "--ground-height", "-1.0"], "only once"),
    ):
        completed = subprocess.run(
            base + extra,
            text=True,
            capture_output=True,
            check=False,
            cwd=ROOT,
            env=environment,
        )
        assert completed.returncode == 2
        assert needle in completed.stderr
        assert not (tmp_path / "must-not-exist").exists()


def test_non_square_map_accepts_legal_yx_indices():
    driver = load_driver()
    metadata = {
        "center": [0.0, 0.0],
        "resolution": 1.0,
        "map_dim": [10, 4],
        "n_layers": 2,
    }
    driver.require_request_in_bounds([4.0, 1.0], [4.0, 1.0], 0, 1, metadata)


def test_non_square_map_rejects_y_outside_y_dimension():
    driver = load_driver()
    metadata = {
        "center": [0.0, 0.0],
        "resolution": 1.0,
        "map_dim": [10, 4],
        "n_layers": 2,
    }
    with pytest.raises(ValueError, match="outside the tomogram map"):
        driver.require_request_in_bounds([-2.0, 3.0], [-2.0, 3.0], 0, 0, metadata)


def create_native_fixture(tmp_path):
    pct_root = tmp_path / "pct"
    lib = pct_root / "planner/lib"
    gtsam = lib / "3rdparty/gtsam-4.1.1/install/lib"
    gtsam.mkdir(parents=True)
    suffix = sysconfig.get_config_var("EXT_SUFFIX")
    paths = {
        "a_star": lib / f"a_star{suffix}",
        "ele_planner": lib / f"ele_planner{suffix}",
        "traj_opt": lib / f"traj_opt{suffix}",
        "common_smoothing": lib / "libcommon_smoothing.so",
        "gtsam": gtsam / "libgtsam.so",
        "metis": gtsam / "libmetis-gtsam.so",
    }
    for role, path in paths.items():
        path.write_bytes(role.encode())
    internal = {
        name: lib / name
        for name in (
            "liba_star_search.so",
            "libgpmp_optimizer.so",
            "libmap_manager.so",
            "libele_planner_lib.so",
        )
    }
    for name, path in internal.items():
        path.write_bytes(name.encode())
    return pct_root, paths, internal


def test_native_manifest_hashes_exact_extensions_and_ldd_dependencies(tmp_path, monkeypatch):
    driver = load_driver()
    pct_root, paths, internal = create_native_fixture(tmp_path)
    controlled = driver.controlled_ld_library_path(pct_root.resolve())
    monkeypatch.setenv("LD_LIBRARY_PATH", controlled)

    def fake_ldd(command, **kwargs):
        assert command[0] == "ldd"
        assert kwargs["env"]["LD_LIBRARY_PATH"] == controlled
        output = "".join(
            f"{name} => {path} (0x1)\n" for name, path in internal.items()
        )
        output += "".join(
            f"{path.name} => {path} (0x1)\n"
            for role, path in paths.items()
            if role in ("common_smoothing", "gtsam", "metis")
        )
        system_library = (
            Path(os.environ["WINDIR"]) / "System32/kernel32.dll"
            if os.name == "nt" else Path("/lib/aarch64-linux-gnu/libc.so.6")
        )
        output += f"libc.so.6 => {system_library} (0x2)\n"
        return SimpleNamespace(returncode=0, stdout=output, stderr="")

    monkeypatch.setattr(driver.subprocess, "run", fake_ldd)
    manifest_path, snapshot = driver.write_native_manifest(pct_root, tmp_path)
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    assert set(paths) <= {item["role"] for item in manifest["artifacts"]}
    assert set(internal) <= {
        Path(item["resolved_path"]).name for item in manifest["artifacts"]
    }
    assert all("logical_path" in item for item in manifest["artifacts"])
    assert all(item["size"] > 0 and len(item["sha256"]) == 64 for item in manifest["artifacts"])
    for role in ("a_star", "ele_planner", "traj_opt"):
        item = next(item for item in manifest["artifacts"] if item["role"] == role)
        assert "not found" not in item["ldd"]
    driver.verify_native_unchanged(pct_root, snapshot)
    internal["libgpmp_optimizer.so"].write_bytes(b"mutated")
    with pytest.raises(ValueError, match="mutated"):
        driver.verify_native_unchanged(pct_root, snapshot)


def test_native_manifest_fails_when_exact_extension_is_missing(tmp_path, monkeypatch):
    driver = load_driver()
    pct_root, paths, _ = create_native_fixture(tmp_path)
    paths["a_star"].unlink()
    monkeypatch.setenv(
        "LD_LIBRARY_PATH",
        driver.controlled_ld_library_path(pct_root.resolve()),
    )
    with pytest.raises(ValueError, match="missing native artifact"):
        driver.write_native_manifest(pct_root, tmp_path)


def test_native_manifest_rejects_unresolved_ldd_dependency(tmp_path, monkeypatch):
    driver = load_driver()
    pct_root, _, _ = create_native_fixture(tmp_path)
    controlled = driver.controlled_ld_library_path(pct_root.resolve())
    monkeypatch.setenv("LD_LIBRARY_PATH", controlled)
    monkeypatch.setattr(
        driver.subprocess,
        "run",
        lambda *args, **kwargs: SimpleNamespace(
            returncode=0, stdout="libgtsam.so => not found\n", stderr=""
        ),
    )
    with pytest.raises(ValueError, match="ldd dependency failure"):
        driver.write_native_manifest(pct_root, tmp_path)


def test_valid_reachable_route_passes_and_emits_one_line_json(tmp_path):
    result_path, _ = write_result(tmp_path)
    completed = run_validator(result_path)
    assert completed.returncode == 0, completed.stdout + completed.stderr
    assert completed.stdout.count("\n") == 1
    summary = json.loads(completed.stdout)
    assert summary["valid"] is True
    assert summary["point_count"] == 2
    assert summary["total_length_m"] == pytest.approx(1.0)
    assert summary["min_z"] == pytest.approx(0.5)
    assert summary["max_z"] == pytest.approx(0.5)


@pytest.mark.parametrize(
    "points,needle",
    [
        ([[0.0, 0.0, 0.5]], "more than one"),
        ([[0.0, 0.0, 0.5], [float("nan"), 0.0, 0.5]], "finite"),
        ([[0.0, 0.0, 0.5], [4.0, 0.0, 0.5]], "segment"),
        ([[0.3, 0.0, 0.5], [1.0, 0.0, 0.5]], "start error"),
        ([[0.0, 0.0, 0.5], [0.7, 0.0, 0.5]], "goal error"),
    ],
)
def test_bad_route_geometry_fails_closed(tmp_path, points, needle):
    result_path, _ = write_result(tmp_path, points)
    completed = run_validator(
        result_path,
        "reachable",
        "--max-segment-m", "2.0",
        "--max-start-error-m", "0.2",
        "--max-goal-error-m", "0.2",
    )
    assert completed.returncode != 0
    assert needle in " ".join(json.loads(completed.stdout)["errors"])


def test_route_csv_must_match_embedded_points_and_recorded_hash(tmp_path):
    result_path, result = write_result(tmp_path)
    result["route"]["csv_sha256"] = "f" * 64
    result_path.write_text(json.dumps(result), encoding="utf-8")
    completed = run_validator(result_path)
    assert completed.returncode != 0
    assert "csv sha256" in " ".join(json.loads(completed.stdout)["errors"])


def test_unreachable_passes_only_when_explicit_and_route_absent(tmp_path):
    result_path, result = write_result(tmp_path, status="unreachable")
    assert run_validator(result_path, "unreachable").returncode == 0

    result["route"] = {"points": [[0.0, 0.0, 0.0]], "point_count": 1}
    result_path.write_text(json.dumps(result), encoding="utf-8")
    completed = run_validator(result_path, "unreachable")
    assert completed.returncode != 0
    assert "must not contain a route" in " ".join(json.loads(completed.stdout)["errors"])

    del result["route"]
    result_path.write_text(json.dumps(result), encoding="utf-8")
    completed = run_validator(result_path, "unreachable")
    assert completed.returncode != 0
    assert "route must be null" in " ".join(json.loads(completed.stdout)["errors"])


def test_failed_status_never_satisfies_reachable_or_unreachable(tmp_path):
    result_path, result = write_result(tmp_path, status="unreachable")
    result["status"] = "failed"
    result_path.write_text(json.dumps(result), encoding="utf-8")
    assert run_validator(result_path, "reachable").returncode != 0
    assert run_validator(result_path, "unreachable").returncode != 0


def test_observed_status_mismatch_is_invalid(tmp_path):
    result_path, result = write_result(tmp_path, status="unreachable")
    result["expected_status"] = "reachable"
    result_path.write_text(json.dumps(result), encoding="utf-8")
    completed = run_validator(result_path, "reachable")
    assert completed.returncode != 0
    assert "status does not match expected status" in " ".join(
        json.loads(completed.stdout)["errors"]
    )


@pytest.mark.parametrize(
    "artifact,needle",
    [
        ("input_manifest.json", "input manifest"),
        ("native_manifest.json", "native manifest"),
        ("tomogram.pickle", "tomogram"),
        ("map.pcd", "pcd"),
        ("native_a_star.so", "native artifact"),
    ],
)
def test_bound_evidence_tampering_is_invalid(tmp_path, artifact, needle):
    result_path, _ = write_result(tmp_path)
    with (tmp_path / artifact).open("ab") as stream:
        stream.write(b"tampered")
    completed = run_validator(result_path)
    assert completed.returncode != 0
    assert needle in " ".join(json.loads(completed.stdout)["errors"]).lower()


@pytest.mark.parametrize("artifact", ["input_manifest.json", "native_manifest.json", "tomogram.pickle"])
def test_missing_bound_evidence_is_invalid(tmp_path, artifact):
    result_path, _ = write_result(tmp_path)
    (tmp_path / artifact).unlink()
    assert run_validator(result_path).returncode != 0


def rewrite_input_binding(tmp_path, result, mutate):
    input_path = tmp_path / "input_manifest.json"
    manifest = json.loads(input_path.read_text(encoding="utf-8"))
    mutate(manifest)
    input_path.write_text(json.dumps(manifest), encoding="utf-8")
    result["evidence"]["input_manifest"]["sha256"] = hashlib.sha256(
        input_path.read_bytes()
    ).hexdigest()


def configure_ground_height_fixture(tmp_path, result, value=-0.9):
    record = {
        "base_scene": "Building",
        "official_ground_h": 0.0,
        "override_present": True,
        "declared_ground_h": value,
        "effective_ground_h": value,
    }
    result["provenance"]["scene_parameters"]["ground_h"] = value
    result["provenance"]["ground_height"] = dict(record)
    result["request"]["ground_height"] = dict(record)
    result["tomogram"]["ground_height"] = dict(record)
    result["tomogram"]["slice_h0"] = value + result["tomogram"]["slice_dh"]

    def update_manifest(manifest):
        manifest["scene_parameters"]["ground_h"] = value
        manifest["ground_height"] = dict(record)
        manifest["request"]["ground_height"] = dict(record)

    rewrite_input_binding(tmp_path, result, update_manifest)


@pytest.mark.parametrize("status", ["reachable", "unreachable"])
def test_explicit_ground_height_is_bound_for_both_statuses(tmp_path, status):
    result_path, result = write_result(tmp_path, status=status)
    configure_ground_height_fixture(tmp_path, result)
    result_path.write_text(json.dumps(result), encoding="utf-8")
    completed = run_validator(result_path, status)
    assert completed.returncode == 0, completed.stdout + completed.stderr


@pytest.mark.parametrize(
    "location",
    ["manifest", "provenance", "request", "tomogram", "scene_parameters"],
)
def test_ground_height_evidence_tampering_fails_closed(tmp_path, location):
    result_path, result = write_result(tmp_path)
    configure_ground_height_fixture(tmp_path, result)
    if location == "manifest":
        rewrite_input_binding(
            tmp_path,
            result,
            lambda manifest: manifest["ground_height"].update(effective_ground_h=-0.8),
        )
    elif location == "provenance":
        result["provenance"]["ground_height"]["effective_ground_h"] = -0.8
    elif location == "request":
        result["request"]["ground_height"]["effective_ground_h"] = -0.8
        rewrite_input_binding(
            tmp_path,
            result,
            lambda manifest: manifest["request"]["ground_height"].update(
                effective_ground_h=-0.8
            ),
        )
    elif location == "tomogram":
        result["tomogram"]["ground_height"]["effective_ground_h"] = -0.8
    else:
        result["provenance"]["scene_parameters"]["ground_h"] = -0.8
        rewrite_input_binding(
            tmp_path,
            result,
            lambda manifest: manifest["scene_parameters"].update(ground_h=-0.8),
        )
    result_path.write_text(json.dumps(result), encoding="utf-8")
    completed = run_validator(result_path)
    assert completed.returncode != 0
    assert "ground height" in " ".join(json.loads(completed.stdout)["errors"])


def test_default_ground_height_cannot_be_self_consistently_rebound(tmp_path):
    result_path, result = write_result(tmp_path, status="unreachable")
    rebound = {
        "base_scene": "Building",
        "official_ground_h": 0.0,
        "override_present": False,
        "declared_ground_h": None,
        "effective_ground_h": -0.9,
    }
    result["provenance"]["scene_parameters"]["ground_h"] = -0.9
    result["provenance"]["ground_height"] = dict(rebound)
    result["request"]["ground_height"] = dict(rebound)
    result["tomogram"]["ground_height"] = dict(rebound)
    result["tomogram"]["slice_h0"] = -0.4

    def rebind_manifest(manifest):
        manifest["scene_parameters"]["ground_h"] = -0.9
        manifest["ground_height"] = dict(rebound)
        manifest["request"]["ground_height"] = dict(rebound)

    rewrite_input_binding(tmp_path, result, rebind_manifest)
    result_path.write_text(json.dumps(result), encoding="utf-8")
    completed = run_validator(result_path, "unreachable")
    assert completed.returncode != 0
    assert "official ground height" in " ".join(
        json.loads(completed.stdout)["errors"]
    )


@pytest.mark.parametrize("override", [False, True])
def test_tomogram_slice_height_is_bound_to_effective_ground(tmp_path, override):
    result_path, result = write_result(tmp_path, status="unreachable")
    if override:
        configure_ground_height_fixture(tmp_path, result)
    result["tomogram"]["slice_h0"] += 0.1
    result_path.write_text(json.dumps(result), encoding="utf-8")
    completed = run_validator(result_path, "unreachable")
    assert completed.returncode != 0
    assert "slice_h0" in " ".join(json.loads(completed.stdout)["errors"])


@pytest.mark.parametrize(
    "record_update",
    [
        {"base_scene": "Plaza"},
        {"official_ground_h": -0.9},
        {"override_present": False},
        {"declared_ground_h": float("nan")},
        {"effective_ground_h": float("inf")},
    ],
)
def test_ground_height_record_rejects_invalid_semantics(tmp_path, record_update):
    result_path, result = write_result(tmp_path, status="unreachable")
    configure_ground_height_fixture(tmp_path, result)
    for container in (
        result["provenance"],
        result["request"],
        result["tomogram"],
    ):
        container["ground_height"].update(record_update)

    def update_manifest(manifest):
        manifest["ground_height"].update(record_update)
        manifest["request"]["ground_height"].update(record_update)

    rewrite_input_binding(tmp_path, result, update_manifest)
    result_path.write_text(json.dumps(result), encoding="utf-8")
    completed = run_validator(result_path, "unreachable")
    assert completed.returncode != 0
    assert "ground height" in " ".join(json.loads(completed.stdout)["errors"])


def test_input_manifest_request_must_match_result(tmp_path):
    result_path, result = write_result(tmp_path)
    rewrite_input_binding(tmp_path, result, lambda manifest: manifest["request"].update(goal=[2.0, 0.0]))
    result_path.write_text(json.dumps(result), encoding="utf-8")
    completed = run_validator(result_path)
    assert completed.returncode != 0
    assert "input manifest request" in " ".join(json.loads(completed.stdout)["errors"])


def test_tomogram_structure_is_checked_after_hash_rebinding(tmp_path):
    result_path, result = write_result(tmp_path)
    result["tomogram"]["shape"] = [4, 1, 2, 2]
    result_path.write_text(json.dumps(result), encoding="utf-8")
    completed = run_validator(result_path)
    assert completed.returncode != 0
    assert "metadata" in " ".join(json.loads(completed.stdout)["errors"])


def test_tomogram_is_opaque_and_validator_never_imports_pickle(tmp_path):
    validator_text = VALIDATOR.read_text(encoding="utf-8")
    assert "import pickle" not in validator_text
    assert "pickle.load" not in validator_text
    result_path, result = write_result(tmp_path)
    tomogram = tmp_path / "tomogram.pickle"
    tomogram.write_bytes(b"cos\nsystem\n(S'echo must-not-run'\ntR.")
    result["tomogram"]["sha256"] = hashlib.sha256(tomogram.read_bytes()).hexdigest()
    result_path.write_text(json.dumps(result), encoding="utf-8")
    assert run_validator(result_path).returncode == 0


@pytest.mark.parametrize(
    "field,value",
    [
        ("shape", [5, 0, 2, 2]),
        ("shape", [5, 1, 2]),
        ("center", [float("nan"), 0.0]),
        ("resolution", 0.0),
        ("slice_h0", float("nan")),
        ("slice_dh", -0.5),
    ],
)
def test_tomogram_metadata_fails_closed(tmp_path, field, value):
    result_path, result = write_result(tmp_path)
    result["tomogram"][field] = value
    result_path.write_text(json.dumps(result), encoding="utf-8")
    completed = run_validator(result_path)
    assert completed.returncode != 0
    assert completed.stdout.count("\n") == 1
    assert "tomogram metadata" in " ".join(json.loads(completed.stdout)["errors"])


def test_binding_hash_failure_stops_before_json_parse(tmp_path):
    validator = load_validator()
    result_path = tmp_path / "result.json"
    result_path.write_text("{}", encoding="utf-8")
    malicious = tmp_path / "input_manifest.json"
    malicious.write_text("not json", encoding="utf-8")
    errors = []
    path, value = validator.load_bound_json(
        result_path,
        {"file": malicious.name, "sha256": "0" * 64},
        "input manifest",
        errors,
    )
    assert path is None and value is None
    assert errors == ["input manifest SHA-256 does not match"]


def test_binding_rejects_symlink_even_when_target_hash_matches(tmp_path):
    validator = load_validator()
    result_path = tmp_path / "result.json"
    result_path.write_text("{}", encoding="utf-8")
    target = tmp_path / "real.json"
    target.write_text("{}", encoding="utf-8")
    link = tmp_path / "bound.json"
    try:
        link.symlink_to(target)
    except OSError:
        pytest.skip("symlink creation is unavailable")
    errors = []
    path = validator.bound_file(
        result_path,
        {"file": link.name, "sha256": hashlib.sha256(target.read_bytes()).hexdigest()},
        "input manifest",
        errors,
    )
    assert path is None
    assert "symlink" in " ".join(errors)


def test_truncated_tomogram_hash_mismatch_is_one_line_invalid(tmp_path):
    result_path, _ = write_result(tmp_path)
    (tmp_path / "tomogram.pickle").write_bytes(b"truncated")
    completed = run_validator(result_path)
    assert completed.returncode != 0
    assert completed.stdout.count("\n") == 1
    assert "tomogram SHA-256" in " ".join(json.loads(completed.stdout)["errors"])


@pytest.mark.parametrize(
    "field,value,needle",
    [
        ("start", [float("nan"), 0.0], "finite"),
        ("start_layer", -1, "nonnegative integer"),
    ],
)
def test_unreachable_request_is_still_validated(tmp_path, field, value, needle):
    result_path, result = write_result(tmp_path, status="unreachable")
    result["request"][field] = value
    rewrite_input_binding(
        tmp_path, result, lambda manifest: manifest["request"].update({field: value})
    )
    result_path.write_text(json.dumps(result), encoding="utf-8")
    completed = run_validator(result_path, "unreachable")
    assert completed.returncode != 0
    assert needle in " ".join(json.loads(completed.stdout)["errors"])


@pytest.mark.parametrize("damage,needle", [("timing", "timing"), ("provenance", "provenance")])
def test_nonfinite_timing_and_missing_provenance_fail(tmp_path, damage, needle):
    result_path, result = write_result(tmp_path)
    if damage == "timing":
        result["timings_ms"]["planning_wall"] = float("nan")
    else:
        del result["provenance"]["pcd_sha256"]
    result_path.write_text(json.dumps(result), encoding="utf-8")
    completed = run_validator(result_path)
    assert completed.returncode != 0
    assert needle in " ".join(json.loads(completed.stdout)["errors"])


def test_validator_rejects_nonfinite_thresholds(tmp_path):
    result_path, _ = write_result(tmp_path)
    completed = run_validator(result_path, "reachable", "--max-segment-m", "nan")
    assert completed.returncode != 0


def test_pct_documentation_is_explicitly_smoke_only():
    text = (ROOT / "docs/third_party/go2-3d-navigation.md").read_text(encoding="utf-8")
    assert "CUDA 11.4" in text and ">= 11.7" in text
    assert "1.393 m" in text
    assert "R1" in text and "R2" in text and "R3" in text and "R4" in text and "U1" in text
    assert "smoke" in text.lower()
    assert "4" in text and "代表性" in text
    assert "gitignored" in text
    assert "ldd" in text
    assert "--scene Building --ground-height -0.9" in text
    assert "provisional MID360" in text
    assert "not the official Building configuration" in text
    assert "official_ground_h" in text
    assert "编译器来源" in text
    assert "依赖闭包" in text
    assert "系统库" in text and "不哈希" in text
