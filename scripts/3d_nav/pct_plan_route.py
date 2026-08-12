#!/usr/bin/env python3
"""Plan a read-only PCT route against one hash-bound existing Tomogram."""

from __future__ import annotations

import argparse
from contextlib import redirect_stderr, redirect_stdout
import json
import math
import os
from pathlib import Path
import signal
import sys
import time
from typing import Callable, NamedTuple


SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from pct_runtime import (  # noqa: E402
    Cancelled,
    atomic_json,
    canonical_sha256,
    check_cancelled,
    configure_native_environment,
    import_planner,
    require_request_in_bounds,
    verify_native_manifest_unchanged,
    verify_pct_checkout,
)
from validate_pct_bundle import validate_pct_bundle  # noqa: E402


sys.dont_write_bytecode = True
PRODUCTION_PCT_ROOT = Path("/home/nvidia/PCT_planner")


class ActiveBundle(NamedTuple):
    root: Path
    manifest_sha256: str
    pct_root: Path


def _finite_xy(name, value):
    if (
        not isinstance(value, (list, tuple))
        or len(value) != 2
        or not all(
            isinstance(item, (int, float))
            and not isinstance(item, bool)
            and math.isfinite(item)
            for item in value
        )
    ):
        raise ValueError(f"{name} must contain two finite coordinates")
    return [float(item) for item in value]


def plan_route(
    active_bundle: ActiveBundle,
    *,
    start,
    goal,
    start_layer: int = 0,
    goal_layer: int = 0,
    cancelled: Callable[[], bool] = lambda: False,
) -> dict:
    check_cancelled(cancelled)
    start = _finite_xy("start", start)
    goal = _finite_xy("goal", goal)
    if type(start_layer) is not int or type(goal_layer) is not int:
        raise ValueError("layer indices must be integers")

    bound = validate_pct_bundle(
        active_bundle.root, active_bundle.manifest_sha256
    )
    if bound["manifest_sha256"] != active_bundle.manifest_sha256:
        raise ValueError("stale bundle SHA does not match active bundle")
    metadata = bound["metadata"]
    require_request_in_bounds(
        start, goal, start_layer, goal_layer, metadata
    )
    check_cancelled(cancelled)

    pct_root = Path(active_bundle.pct_root).resolve(strict=True)
    configure_native_environment(pct_root)
    verify_pct_checkout(pct_root)
    verify_native_manifest_unchanged(pct_root, bound["native_manifest"])
    tomography_paths = [
        str(pct_root / "tomography/scripts"),
        str(pct_root / "tomography"),
    ]
    Config, TomogramPlanner = import_planner(pct_root, tomography_paths)
    planner = TomogramPlanner(Config())
    planner.tomo_dir = str(Path(active_bundle.root).resolve(strict=True)) + os.sep
    planner.loadTomogram("tomogram")
    planner.start_idx[0] = start_layer
    planner.end_idx[0] = goal_layer

    import numpy as np

    started = time.perf_counter()
    route = planner.plan(np.asarray(start), np.asarray(goal))
    elapsed_ms = (time.perf_counter() - started) * 1000.0
    check_cancelled(cancelled)
    verify_native_manifest_unchanged(pct_root, bound["native_manifest"])

    if route is None:
        return {
            "status": "unreachable",
            "bundle_sha256": active_bundle.manifest_sha256,
            "request": {
                "start": start,
                "goal": goal,
                "start_layer": start_layer,
                "goal_layer": goal_layer,
            },
            "planning_ms": elapsed_ms,
            "route": None,
        }

    route = np.asarray(route, dtype=np.float64)
    if (
        route.ndim != 2
        or route.shape[0] < 2
        or route.shape[1] != 3
        or not np.isfinite(route).all()
    ):
        raise ValueError("native planner returned a non-finite or non-Nx3 route")
    points = route.tolist()
    if math.dist(points[0][:2], start) > 0.5:
        raise ValueError("route start error exceeds limit")
    if math.dist(points[-1][:2], goal) > 0.5:
        raise ValueError("route goal error exceeds limit")
    route_binding = {
        "bundle_sha256": active_bundle.manifest_sha256,
        "start": start,
        "goal": goal,
        "start_layer": start_layer,
        "goal_layer": goal_layer,
        "points": points,
    }
    return {
        "status": "reachable",
        "bundle_sha256": active_bundle.manifest_sha256,
        "request": {
            "start": start,
            "goal": goal,
            "start_layer": start_layer,
            "goal_layer": goal_layer,
        },
        "planning_ms": elapsed_ms,
        "route": {
            "points": points,
            "point_count": len(points),
            "sha256": canonical_sha256(route_binding),
        },
    }


def _finite_float(text):
    value = float(text)
    if not math.isfinite(value):
        raise argparse.ArgumentTypeError("value must be finite")
    return value


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bundle", required=True, type=Path)
    parser.add_argument("--bundle-sha256", required=True)
    parser.add_argument("--start", required=True, nargs=2, type=_finite_float)
    parser.add_argument("--goal", required=True, nargs=2, type=_finite_float)
    parser.add_argument("--start-layer", required=True, type=int)
    parser.add_argument("--goal-layer", required=True, type=int)
    parser.add_argument("--output", required=True, type=Path)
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
        if args.output.exists() or args.log.exists():
            raise ValueError("output and log paths must be new")
        if not args.output.parent.is_dir() or not args.log.parent.is_dir():
            raise ValueError("output and log parents must already exist")
        with args.log.open("x", encoding="utf-8") as log, redirect_stdout(log), redirect_stderr(log):
            print("PCT route query started")
            result = plan_route(
                ActiveBundle(args.bundle, args.bundle_sha256, PRODUCTION_PCT_ROOT),
                start=args.start,
                goal=args.goal,
                start_layer=args.start_layer,
                goal_layer=args.goal_layer,
                cancelled=lambda: cancelled,
            )
            print(f"PCT route query completed: {result['status']}")
        atomic_json(args.output, result)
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
