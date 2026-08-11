#!/usr/bin/env python3
"""Run pinned PCT tomography and planning as a pure offline process."""

import argparse
import csv
import hashlib
import importlib
import json
import math
import os
import pickle
import platform
import subprocess
import sys
import sysconfig
import time
import types
from pathlib import Path


PINNED_COMMIT = "35cd73fd82bcd51bc538429294af7646b2a09815"
PINNED_OFFICIAL_GROUND_H = {"Spiral": 0.0, "Building": 0.0, "Plaza": 0.0}
REQUIRED_INTERNAL_LIBRARIES = {
    "liba_star_search.so",
    "libgpmp_optimizer.so",
    "libmap_manager.so",
    "libele_planner_lib.so",
}
sys.dont_write_bytecode = True


def finite_float(text):
    value = float(text)
    if not math.isfinite(value):
        raise argparse.ArgumentTypeError("value must be finite")
    return value


class StoreOnce(argparse.Action):
    def __call__(self, parser, namespace, values, option_string=None):
        if getattr(namespace, self.dest, None) is not None:
            parser.error(f"{option_string} may be specified only once")
        setattr(namespace, self.dest, values)


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def atomic_json(path, value):
    temporary = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    temporary.write_text(
        json.dumps(value, indent=2, sort_keys=True, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    os.replace(temporary, path)


def controlled_ld_library_path(pct_root):
    planner_lib = pct_root / "planner/lib"
    gtsam_lib = planner_lib / "3rdparty/gtsam-4.1.1/install/lib"
    return f"{planner_lib}:{gtsam_lib}"


def native_artifact_paths(pct_root):
    planner_lib = pct_root / "planner/lib"
    gtsam_lib = planner_lib / "3rdparty/gtsam-4.1.1/install/lib"
    extension_suffix = sysconfig.get_config_var("EXT_SUFFIX")
    if not extension_suffix:
        raise ValueError("Python EXT_SUFFIX is unavailable")
    return extension_suffix, {
        "a_star": planner_lib / f"a_star{extension_suffix}",
        "ele_planner": planner_lib / f"ele_planner{extension_suffix}",
        "traj_opt": planner_lib / f"traj_opt{extension_suffix}",
        "common_smoothing": planner_lib / "libcommon_smoothing.so",
        "gtsam": gtsam_lib / "libgtsam.so",
        "metis": gtsam_lib / "libmetis-gtsam.so",
    }


def require_within(path, root):
    try:
        path.relative_to(root)
        resolved = path.resolve(strict=True)
        resolved.relative_to(root)
    except (OSError, ValueError) as exc:
        raise ValueError(f"native artifact escapes pct_root: {path}") from exc
    if not resolved.is_file() or resolved.stat().st_size <= 0:
        raise ValueError(f"missing native artifact: {path}")
    return resolved


def ldd_paths(output):
    paths = []
    for line in output.splitlines():
        stripped = line.strip()
        if not stripped:
            continue
        token = stripped.split("=>", 1)[1].strip().split()[0] if "=>" in stripped else stripped.split()[0]
        path = Path(token)
        if path.is_absolute():
            paths.append(path)
        elif "=>" in stripped:
            raise ValueError(f"ldd returned a non-absolute dependency path: {token}")
    return paths


def collect_native_closure(pct_root):
    pct_root = pct_root.resolve(strict=True)
    expected_ld = controlled_ld_library_path(pct_root)
    if os.environ.get("LD_LIBRARY_PATH") != expected_ld:
        raise ValueError("LD_LIBRARY_PATH is not the controlled PCT native path")
    extension_suffix, expected = native_artifact_paths(pct_root)
    by_resolved = {}
    logical_to_resolved = {}

    def add_artifact(role, logical_path, referenced_by=None):
        resolved = require_within(logical_path, pct_root)
        logical_name = str(logical_path)
        resolved_name = str(resolved)
        previous = logical_to_resolved.get(logical_name)
        if previous is not None and previous != resolved_name:
            raise ValueError(f"conflicting native logical path: {logical_name}")
        logical_to_resolved[logical_name] = resolved_name
        record = by_resolved.get(resolved_name)
        if record is None:
            record = {
                "role": role,
                "path": logical_name,
                "logical_path": logical_name,
                "logical_paths": [logical_name],
                "resolved_path": resolved_name,
                "size": resolved.stat().st_size,
                "sha256": sha256(resolved),
                "referenced_by": [],
            }
            by_resolved[resolved_name] = record
        elif logical_name not in record["logical_paths"]:
            record["logical_paths"].append(logical_name)
        if referenced_by and referenced_by not in record["referenced_by"]:
            record["referenced_by"].append(referenced_by)
        return record

    canonical_records = {}
    for role, declared_path in expected.items():
        if not declared_path.exists():
            raise ValueError(f"missing native artifact: {declared_path}")
        canonical_records[role] = add_artifact(role, declared_path)

    for role in ("a_star", "ele_planner", "traj_opt"):
        record = canonical_records[role]
        environment = os.environ.copy()
        environment["LD_LIBRARY_PATH"] = expected_ld
        completed = subprocess.run(
            ["ldd", record["resolved_path"]],
            text=True,
            capture_output=True,
            check=False,
            env=environment,
        )
        ldd_output = completed.stdout
        if completed.returncode != 0 or "not found" in (ldd_output + completed.stderr).lower():
            raise ValueError(f"ldd dependency failure for {role}: {ldd_output}{completed.stderr}")
        record["ldd"] = ldd_output
        record["ldd_stderr"] = completed.stderr
        for dependency in ldd_paths(ldd_output):
            try:
                dependency.relative_to(pct_root)
            except ValueError:
                continue
            relative = dependency.relative_to(pct_root).as_posix()
            add_artifact(f"dependency:{relative}", dependency, role)

    closure_names = {Path(name).name for name in by_resolved}
    missing_internal = REQUIRED_INTERNAL_LIBRARIES - closure_names
    if missing_internal:
        raise ValueError(
            "missing PCT native dependency closure: " + ", ".join(sorted(missing_internal))
        )
    records = sorted(by_resolved.values(), key=lambda item: item["resolved_path"])
    for record in records:
        record["logical_paths"].sort()
        record["referenced_by"].sort()
    snapshot = {
        item["resolved_path"]: {
            "logical_paths": item["logical_paths"],
            "size": item["size"],
            "sha256": item["sha256"],
        }
        for item in records
    }
    return extension_suffix, expected_ld, records, snapshot


def write_native_manifest(pct_root, output_dir):
    extension_suffix, expected_ld, records, snapshot = collect_native_closure(pct_root)
    manifest_path = output_dir / "native_manifest.json"
    atomic_json(manifest_path, {
        "schema_version": 1,
        "pct_commit": PINNED_COMMIT,
        "ext_suffix": extension_suffix,
        "ld_library_path": expected_ld,
        "artifacts": records,
    })
    return manifest_path, snapshot


def verify_native_unchanged(pct_root, snapshot):
    _, _, _, current = collect_native_closure(pct_root)
    if current != snapshot:
        raise ValueError("native artifact closure mutated during run")


def clear_modules(prefix):
    for name in tuple(sys.modules):
        if name == prefix or name.startswith(prefix + "."):
            del sys.modules[name]


def import_tomography(pct_root, scene_name):
    tomography_root = pct_root / "tomography"
    scripts = tomography_root / "scripts"
    sys.path[:0] = [str(scripts), str(tomography_root)]
    clear_modules("config")
    config = importlib.import_module("config")
    scene_cfg = getattr(config, "Scene" + scene_name)
    Tomogram = importlib.import_module("tomogram").Tomogram
    return Tomogram, scene_cfg, [str(scripts), str(tomography_root)]


def trans_traj_grid_to_map(grid_dim, center, resolution, traj_grid):
    import numpy as np

    offset = np.array([grid_dim[1] // 2, grid_dim[0] // 2, 0])
    adjusted_center = np.array([center[1], center[0], 0.5])
    grid = (traj_grid - offset) * resolution + adjusted_center
    return np.stack([grid[:, 1], grid[:, 0], grid[:, 2]], axis=1)


def import_planner(pct_root, old_paths):
    for path in old_paths:
        while path in sys.path:
            sys.path.remove(path)
    clear_modules("config")
    clear_modules("planner_wrapper")
    planner_root = pct_root / "planner"
    scripts = planner_root / "scripts"
    sys.path[:0] = [str(scripts), str(planner_root)]
    pure_utils = types.ModuleType("utils")
    pure_utils.transTrajGrid2Map = trans_traj_grid_to_map
    sys.modules["utils"] = pure_utils
    Config = importlib.import_module("config").Config
    TomogramPlanner = importlib.import_module("planner_wrapper").TomogramPlanner
    return Config, TomogramPlanner


def scene_parameters(scene_cfg):
    return {
        "resolution": float(scene_cfg.map.resolution),
        "ground_h": float(scene_cfg.map.ground_h),
        "slice_dh": float(scene_cfg.map.slice_dh),
        "kernel_size": int(scene_cfg.trav.kernel_size),
        "interval_min": float(scene_cfg.trav.interval_min),
        "interval_free": float(scene_cfg.trav.interval_free),
        "slope_max": float(scene_cfg.trav.slope_max),
        "step_max": float(scene_cfg.trav.step_max),
        "standable_ratio": float(scene_cfg.trav.standable_ratio),
        "cost_barrier": float(scene_cfg.trav.cost_barrier),
        "safe_margin": float(scene_cfg.trav.safe_margin),
        "inflation": float(scene_cfg.trav.inflation),
    }


def apply_ground_height(scene_cfg, base_scene, declared_ground_h):
    official_ground_h = float(scene_cfg.map.ground_h)
    expected_ground_h = PINNED_OFFICIAL_GROUND_H[base_scene]
    if not math.isclose(
        official_ground_h, expected_ground_h, rel_tol=0.0, abs_tol=1e-12
    ):
        raise ValueError("pinned scene official ground_h does not match upstream config")
    if declared_ground_h is not None:
        scene_cfg.map.ground_h = declared_ground_h
    return {
        "base_scene": base_scene,
        "official_ground_h": official_ground_h,
        "override_present": declared_ground_h is not None,
        "declared_ground_h": declared_ground_h,
        "effective_ground_h": float(scene_cfg.map.ground_h),
    }


def runtime_versions(np, o3d, cp):
    return {
        "python": platform.python_version(),
        "numpy": np.__version__,
        "open3d": o3d.__version__,
        "cupy": cp.__version__,
        "cuda_runtime": str(cp.cuda.runtime.runtimeGetVersion()),
    }


def map_index(position, center, resolution, map_dim):
    import numpy as np

    offset = np.array([map_dim[0] // 2, map_dim[1] // 2], dtype=np.int32)
    xy_index = np.round((np.asarray(position) - center) / resolution).astype(np.int32) + offset
    return np.array([xy_index[1], xy_index[0]], dtype=np.int32)


def require_request_in_bounds(start, goal, start_layer, goal_layer, metadata):
    n_layers = metadata["n_layers"]
    if not (0 <= start_layer < n_layers and 0 <= goal_layer < n_layers):
        raise ValueError(f"layer index outside [0, {n_layers - 1}]")
    for name, position in (("start", start), ("goal", goal)):
        index = map_index(
            position,
            metadata["center"],
            metadata["resolution"],
            metadata["map_dim"],
        )
        if not (
            0 <= index[0] < metadata["map_dim"][1]
            and 0 <= index[1] < metadata["map_dim"][0]
        ):
            raise ValueError(f"{name} coordinate is outside the tomogram map")


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pct-root", required=True, type=Path)
    parser.add_argument("--pcd", required=True, type=Path)
    parser.add_argument("--scene", required=True, choices=("Spiral", "Building", "Plaza"))
    parser.add_argument(
        "--ground-height", type=finite_float, action=StoreOnce, default=None
    )
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument("--start", required=True, type=finite_float, nargs=2)
    parser.add_argument("--goal", required=True, type=finite_float, nargs=2)
    parser.add_argument("--start-layer", required=True, type=int)
    parser.add_argument("--goal-layer", required=True, type=int)
    parser.add_argument(
        "--expected-status", required=True, choices=("reachable", "unreachable")
    )
    return parser.parse_args()


def run(args):
    import numpy as np
    import open3d as o3d
    import cupy as cp

    started = time.perf_counter()
    pct_root = args.pct_root.resolve(strict=True)
    pcd_path = args.pcd.resolve(strict=True)
    output_dir = args.output_dir.resolve(strict=True)
    if any(output_dir.iterdir()):
        raise ValueError("output directory must be new and empty")

    Tomogram, scene_cfg, tomography_paths = import_tomography(pct_root, args.scene)
    ground_height = apply_ground_height(scene_cfg, args.scene, args.ground_height)
    parameters = scene_parameters(scene_cfg)
    runtime = runtime_versions(np, o3d, cp)
    pcd_digest = sha256(pcd_path)
    native_manifest_path, native_snapshot = write_native_manifest(pct_root, output_dir)
    native_manifest_sha = sha256(native_manifest_path)
    cloud = o3d.io.read_point_cloud(str(pcd_path))
    points = np.asarray(cloud.points, dtype=np.float32)
    points = points[np.isfinite(points).all(axis=1)]
    if points.ndim != 2 or points.shape[0] == 0 or points.shape[1] < 3:
        raise ValueError("PCD contains no finite XYZ points")
    points = points[:, :3]

    points_max = np.max(points, axis=0)
    points_min = np.min(points, axis=0)
    points_min[2] = parameters["ground_h"]
    resolution = parameters["resolution"]
    slice_dh = parameters["slice_dh"]
    map_dim_x = int(np.ceil((points_max[0] - points_min[0]) / resolution)) + 4
    map_dim_y = int(np.ceil((points_max[1] - points_min[1]) / resolution)) + 4
    n_slice_init = max(1, int(np.ceil((points_max[2] - points_min[2]) / slice_dh)))
    center = (points_max[:2] + points_min[:2]) / 2
    slice_h0 = float(ground_height["effective_ground_h"] + slice_dh)

    input_manifest = {
        "schema_version": 1,
        "pct_commit": PINNED_COMMIT,
        "pct_root": str(pct_root),
        "pcd": str(pcd_path),
        "pcd_sha256": pcd_digest,
        "point_count": int(points.shape[0]),
        "scene": args.scene,
        "scene_parameters": parameters,
        "ground_height": dict(ground_height),
        "runtime": runtime,
        "native_manifest": {
            "file": native_manifest_path.name,
            "sha256": native_manifest_sha,
        },
        "request": {
            "start": args.start,
            "goal": args.goal,
            "start_layer": args.start_layer,
            "goal_layer": args.goal_layer,
            "ground_height": dict(ground_height),
            "expected_status": args.expected_status,
        },
    }
    input_manifest_path = output_dir / "input_manifest.json"
    atomic_json(input_manifest_path, input_manifest)
    input_manifest_sha = sha256(input_manifest_path)

    tomography_started = time.perf_counter()
    tomogram = Tomogram(scene_cfg)
    tomogram.initMappingEnv(center, map_dim_x, map_dim_y, n_slice_init, slice_h0)
    layers_t, grad_x, grad_y, layers_g, layers_c, gpu = tomogram.point2map(points)
    tomography_wall_ms = (time.perf_counter() - tomography_started) * 1000.0
    data = np.stack((layers_t, grad_x, grad_y, layers_g, layers_c)).astype(np.float16)
    tomogram_path = output_dir / "tomogram.pickle"
    with tomogram_path.open("wb") as stream:
        pickle.dump(
            {
                "data": data,
                "resolution": resolution,
                "center": center,
                "slice_h0": slice_h0,
                "slice_dh": slice_dh,
            },
            stream,
            protocol=pickle.HIGHEST_PROTOCOL,
        )

    metadata = {
        "center": center,
        "resolution": resolution,
        "map_dim": [int(data.shape[2]), int(data.shape[3])],
        "n_layers": int(data.shape[1]),
    }
    require_request_in_bounds(
        args.start, args.goal, args.start_layer, args.goal_layer, metadata
    )
    try:
        Config, TomogramPlanner = import_planner(pct_root, tomography_paths)
        planner = TomogramPlanner(Config())
        planner.tomo_dir = str(output_dir) + os.sep
        planner.loadTomogram("tomogram")
        planner.start_idx[0] = args.start_layer
        planner.end_idx[0] = args.goal_layer
        planning_started = time.perf_counter()
        route = planner.plan(np.asarray(args.start), np.asarray(args.goal))
        planning_wall_ms = (time.perf_counter() - planning_started) * 1000.0
    finally:
        verify_native_unchanged(pct_root, native_snapshot)

    route_record = None
    status = "unreachable"
    if route is not None:
        route = np.asarray(route, dtype=np.float64)
        if route.ndim != 2 or route.shape[1] != 3 or not np.isfinite(route).all():
            raise ValueError("native planner returned a non-finite or non-Nx3 route")
        route_points = route.tolist()
        route_path = output_dir / "route.csv"
        with route_path.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream, lineterminator="\n")
            writer.writerow(["x", "y", "z"])
            writer.writerows(route_points)
        route_record = {
            "points": route_points,
            "point_count": len(route_points),
            "csv": route_path.name,
            "csv_sha256": sha256(route_path),
        }
        status = "reachable"

    gpu_timings = {key: float(gpu[key]) for key in ("t_map", "t_trav", "t_simp")}
    gpu_timings["total"] = sum(gpu_timings.values())
    result = {
        "schema_version": 1,
        "status": status,
        "expected_status": args.expected_status,
        "provenance": {
            "pct_commit": PINNED_COMMIT,
            "pcd_sha256": pcd_digest,
            "scene": args.scene,
            "scene_parameters": parameters,
            "ground_height": dict(ground_height),
            "runtime": runtime,
            "native_manifest_sha256": native_manifest_sha,
        },
        "evidence": {
            "input_manifest": {
                "file": input_manifest_path.name,
                "sha256": input_manifest_sha,
            },
            "native_manifest": {
                "file": native_manifest_path.name,
                "sha256": native_manifest_sha,
            },
        },
        "request": {
            "start": args.start,
            "goal": args.goal,
            "start_layer": args.start_layer,
            "goal_layer": args.goal_layer,
            "ground_height": dict(ground_height),
        },
        "tomogram": {
            "file": tomogram_path.name,
            "sha256": sha256(tomogram_path),
            "shape": list(data.shape),
            "center": center.tolist(),
            "resolution": resolution,
            "slice_h0": slice_h0,
            "slice_dh": slice_dh,
            "ground_height": dict(ground_height),
        },
        "timings_ms": {
            "generation_wall": (time.perf_counter() - started) * 1000.0,
            "tomography_wall": tomography_wall_ms,
            "planning_wall": planning_wall_ms,
            "tomography_gpu": gpu_timings,
        },
        "route": route_record,
    }
    atomic_json(output_dir / "result.json", result)
    print(json.dumps({"status": status, "result": "result.json"}, separators=(",", ":")))


def main():
    args = parse_args()
    try:
        run(args)
        return 0
    except Exception as exc:
        try:
            output_dir = args.output_dir.resolve()
            output_dir.mkdir(parents=True, exist_ok=True)
            atomic_json(output_dir / "failure.json", {"status": "failed", "error": str(exc)})
        except Exception:
            pass
        print(json.dumps({"status": "failed", "error": str(exc)}, separators=(",", ":")))
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
