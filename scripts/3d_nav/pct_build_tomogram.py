#!/usr/bin/env python3
"""Build one PCT Tomogram bundle staging directory without planning a goal."""

from __future__ import annotations

import argparse
from contextlib import redirect_stderr, redirect_stdout
import io
import json
import math
from pathlib import Path
import pickle
import signal
import sys
import time
from types import SimpleNamespace
from typing import Callable, NamedTuple


SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from pct_runtime import (  # noqa: E402
    Cancelled,
    PINNED_COMMIT,
    apply_ground_height,
    atomic_bytes,
    atomic_json,
    check_cancelled,
    configure_native_environment,
    import_tomography,
    require_runtime_metadata,
    runtime_versions,
    scene_parameters,
    sha256,
    verify_native_unchanged,
    verify_pct_checkout,
    write_native_manifest,
)


sys.dont_write_bytecode = True
PRODUCTION_PCT_ROOT = Path("/home/nvidia/PCT_planner")
PRODUCTION_PCT_AUDIT = Path("/home/nvidia/Go2_Nav_ws/config/3d_nav/pct_runtime_audit.json")


class BuildRequest(NamedTuple):
    pct_root: Path
    pcd: Path
    scene: str
    output_dir: Path
    log_file: Path
    ground_height: float | None = None
    cancelled: Callable[[], bool] = lambda: False


def _runtime_modules():
    import cupy as cp
    import numpy as np
    import open3d as o3d

    return SimpleNamespace(np=np, o3d=o3d, cp=cp)


def _require_finite_points(np, cloud):
    points = np.asarray(cloud.points, dtype=np.float32)
    points = points[np.isfinite(points).all(axis=1)]
    if points.ndim != 2 or points.shape[0] == 0 or points.shape[1] < 3:
        raise ValueError("PCD contains no finite XYZ points")
    return points[:, :3]


def build_tomogram(request: BuildRequest, *, modules=None) -> dict:
    output_dir = Path(request.output_dir)
    if output_dir.is_symlink() or not output_dir.is_dir():
        raise ValueError("output directory must be a regular directory")
    if any(output_dir.iterdir()):
        raise ValueError("output directory must be new and empty")
    log_file = Path(request.log_file)
    if log_file.parent.resolve() != output_dir.resolve() or log_file.name != "generation.log":
        raise ValueError("explicit log file must be output_dir/generation.log")
    if request.scene not in ("Spiral", "Building", "Plaza"):
        raise ValueError("unsupported PCT scene")
    if request.ground_height is not None and not math.isfinite(request.ground_height):
        raise ValueError("ground height must be finite")

    check_cancelled(request.cancelled)
    started = time.perf_counter()
    pct_root = Path(request.pct_root).resolve(strict=True)
    pcd_path = Path(request.pcd).resolve(strict=True)
    configure_native_environment(pct_root)
    verify_pct_checkout(pct_root, PRODUCTION_PCT_AUDIT)
    modules = modules or _runtime_modules()
    runtime = runtime_versions(modules.np, modules.o3d, modules.cp)
    require_runtime_metadata(runtime)

    with log_file.open("x", encoding="utf-8") as log, redirect_stdout(log), redirect_stderr(log):
        print("PCT Tomogram build started")
        check_cancelled(request.cancelled)
        Tomogram, scene_cfg, _ = import_tomography(pct_root, request.scene)
        ground_height = apply_ground_height(
            scene_cfg, request.scene, request.ground_height
        )
        parameters = scene_parameters(scene_cfg)
        snapshot_path = output_dir / "MID360.pcd"
        atomic_bytes(snapshot_path, pcd_path.read_bytes())
        cloud = modules.o3d.io.read_point_cloud(str(snapshot_path))
        points = _require_finite_points(modules.np, cloud)
        check_cancelled(request.cancelled)

        pcd_digest = sha256(snapshot_path)
        native_path, native_snapshot = write_native_manifest(pct_root, output_dir)
        native_target = output_dir / "pct_native_manifest.json"
        native_path.replace(native_target)

        points_max = modules.np.max(points, axis=0)
        points_min = modules.np.min(points, axis=0)
        points_min[2] = parameters["ground_h"]
        resolution = parameters["resolution"]
        slice_dh = parameters["slice_dh"]
        map_dim_x = int(modules.np.ceil((points_max[0] - points_min[0]) / resolution)) + 4
        map_dim_y = int(modules.np.ceil((points_max[1] - points_min[1]) / resolution)) + 4
        n_slice_init = max(
            1, int(modules.np.ceil((points_max[2] - points_min[2]) / slice_dh))
        )
        center = (points_max[:2] + points_min[:2]) / 2
        slice_h0 = float(ground_height["effective_ground_h"] + slice_dh)

        tomography = Tomogram(scene_cfg)
        tomography.initMappingEnv(
            center, map_dim_x, map_dim_y, n_slice_init, slice_h0
        )
        tomography_started = time.perf_counter()
        layers_t, grad_x, grad_y, layers_g, layers_c, gpu = tomography.point2map(points)
        tomography_wall_ms = (time.perf_counter() - tomography_started) * 1000.0
        check_cancelled(request.cancelled)
        verify_native_unchanged(pct_root, native_snapshot)

        data = modules.np.stack(
            (layers_t, grad_x, grad_y, layers_g, layers_c)
        ).astype(modules.np.float16)
        serialized = io.BytesIO()
        pickle.dump(
            {
                "data": data,
                "resolution": resolution,
                "center": center,
                "slice_h0": slice_h0,
                "slice_dh": slice_dh,
            },
            serialized,
            protocol=pickle.HIGHEST_PROTOCOL,
        )
        tomogram_path = output_dir / "tomogram.pickle"
        atomic_bytes(tomogram_path, serialized.getvalue())

        metadata = {
            "shape": [int(value) for value in data.shape],
            "center": [float(value) for value in center],
            "resolution": float(resolution),
            "map_dim": [int(data.shape[2]), int(data.shape[3])],
            "n_layers": int(data.shape[1]),
            "slice_h0": slice_h0,
            "slice_dh": float(slice_dh),
            "scene": request.scene,
            "frame_id": "map",
            "ground_height": ground_height,
            "scene_parameters": parameters,
            "runtime": runtime,
            "pct_commit": PINNED_COMMIT,
            "pcd_sha256": pcd_digest,
            "native_manifest_sha256": sha256(native_target),
            "tomography_wall_ms": tomography_wall_ms,
            "tomography_gpu_ms": {
                name: float(gpu[name]) for name in ("t_map", "t_trav", "t_simp")
            },
        }
        atomic_json(output_dir / "tomogram_metadata.json", metadata)
        preview_stride = max(1, int(math.ceil(points.shape[0] / 20000)))
        preview = {
            "frame_id": "map",
            "points": [
                [float(value) for value in point]
                for point in points[::preview_stride]
            ],
        }
        atomic_json(output_dir / "global_preview.json", preview)
        print("PCT Tomogram build completed")

    check_cancelled(request.cancelled)
    return {
        "status": "ready",
        "pcd_sha256": pcd_digest,
        "tomogram": {
            "sha256": sha256(tomogram_path),
            "shape": metadata["shape"],
        },
        "native_manifest_sha256": metadata["native_manifest_sha256"],
        "elapsed_ms": (time.perf_counter() - started) * 1000.0,
    }


def _finite_float(text):
    value = float(text)
    if not math.isfinite(value):
        raise argparse.ArgumentTypeError("value must be finite")
    return value


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pcd", required=True, type=Path)
    parser.add_argument("--scene", required=True, choices=("Spiral", "Building", "Plaza"))
    parser.add_argument("--ground-height", type=_finite_float)
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument("--log", required=True, type=Path)
    return parser.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(argv)
    cancelled = False

    def cancel(signum, frame):
        nonlocal cancelled
        cancelled = True

    signal.signal(signal.SIGINT, cancel)
    signal.signal(signal.SIGTERM, cancel)
    try:
        args.output_dir.mkdir(parents=True, exist_ok=True)
        result = build_tomogram(
            BuildRequest(
                pct_root=PRODUCTION_PCT_ROOT,
                pcd=args.pcd,
                scene=args.scene,
                output_dir=args.output_dir,
                log_file=args.log,
                ground_height=args.ground_height,
                cancelled=lambda: cancelled,
            )
        )
        check_cancelled(lambda: cancelled)
        code = 0
    except Cancelled as exc:
        result = {"status": "cancelled", "error": str(exc)}
        code = 130
    except Exception as exc:
        result = {"status": "failed", "error": str(exc)}
        code = 1
    print(json.dumps(result, separators=(",", ":"), allow_nan=False))
    return code


if __name__ == "__main__":
    raise SystemExit(main())
