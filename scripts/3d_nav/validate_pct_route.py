#!/usr/bin/env python3
"""Validate one PCT offline result without importing ROS or PCT."""

import argparse
import csv
import hashlib
import json
import math
import re
from pathlib import Path


PINNED_COMMIT = "35cd73fd82bcd51bc538429294af7646b2a09815"
PINNED_OFFICIAL_GROUND_H = {"Spiral": 0.0, "Building": 0.0, "Plaza": 0.0}


def finite_nonnegative(value):
    return isinstance(value, (int, float)) and math.isfinite(value) and value >= 0


def finite_number(value):
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(value)
    )


def same_height(left, right):
    return finite_number(left) and finite_number(right) and math.isclose(
        left, right, rel_tol=1e-9, abs_tol=1e-9
    )


def distance(left, right):
    return math.sqrt(sum((float(a) - float(b)) ** 2 for a, b in zip(left, right)))


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def valid_sha256(value):
    return isinstance(value, str) and re.fullmatch(r"[0-9a-f]{64}", value) is not None


def bound_file(result_path, binding, label, errors):
    if not isinstance(binding, dict):
        errors.append(f"{label} binding is required")
        return None
    name = binding.get("file")
    expected = binding.get("sha256")
    if not isinstance(name, str) or Path(name).name != name or not valid_sha256(expected):
        errors.append(f"{label} binding must contain a local filename and SHA-256")
        return None
    artifact_directory = result_path.parent.resolve()
    path = artifact_directory / name
    if path.is_symlink():
        errors.append(f"{label} must not be a symlink")
        return None
    try:
        resolved = path.resolve(strict=True)
    except OSError:
        errors.append(f"{label} file is missing")
        return None
    if resolved.parent != artifact_directory or not resolved.is_file():
        errors.append(f"{label} must be a direct file in the artifact directory")
        return None
    if sha256(resolved) != expected:
        errors.append(f"{label} SHA-256 does not match")
        return None
    return resolved


def load_bound_json(result_path, binding, label, errors):
    path = bound_file(result_path, binding, label, errors)
    if path is None:
        return None, None
    try:
        return path, json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError, json.JSONDecodeError) as exc:
        errors.append(f"{label} JSON is invalid: {exc}")
        return path, None


def validate_request(request, errors):
    if not isinstance(request, dict):
        errors.append("request provenance is required")
        return False
    valid = True
    for name in ("start", "goal"):
        point = request.get(name)
        if not (
            isinstance(point, list)
            and len(point) == 2
            and all(
                isinstance(value, (int, float))
                and not isinstance(value, bool)
                and math.isfinite(value)
                for value in point
            )
        ):
            errors.append(f"request {name} must contain finite XY values")
            valid = False
    for name in ("start_layer", "goal_layer"):
        value = request.get(name)
        if not isinstance(value, int) or isinstance(value, bool) or value < 0:
            errors.append(f"request {name} must be a nonnegative integer")
            valid = False
    if not isinstance(request.get("ground_height"), dict):
        errors.append("request ground height metadata is required")
        valid = False
    return valid


def validate_ground_height(record, base_scene, scene_parameters, label, errors):
    required = {
        "base_scene",
        "official_ground_h",
        "override_present",
        "declared_ground_h",
        "effective_ground_h",
    }
    if not isinstance(record, dict) or set(record) != required:
        errors.append(f"{label} ground height metadata is incomplete")
        return False
    valid = True
    if record.get("base_scene") != base_scene:
        errors.append(f"{label} ground height base scene does not match")
        valid = False
    override_present = record.get("override_present")
    official = record.get("official_ground_h")
    declared = record.get("declared_ground_h")
    effective = record.get("effective_ground_h")
    expected_official = PINNED_OFFICIAL_GROUND_H.get(base_scene)
    if (
        expected_official is None
        or not finite_number(official)
        or official != expected_official
    ):
        errors.append(f"{label} official ground height does not match pinned scene")
        valid = False
    if not isinstance(override_present, bool):
        errors.append(f"{label} ground height override flag must be boolean")
        valid = False
    if override_present is True:
        if not same_height(declared, effective):
            errors.append(
                f"{label} ground height declared override must be finite and effective"
            )
            valid = False
    elif override_present is False and declared is not None:
        errors.append(f"{label} ground height declaration requires an override")
        valid = False
    if override_present is False and effective != official:
        errors.append(
            f"{label} default effective ground height does not match official ground height"
        )
        valid = False
    if not finite_number(effective):
        errors.append(f"{label} ground height effective value must be finite")
        valid = False
    scene_ground = (
        scene_parameters.get("ground_h")
        if isinstance(scene_parameters, dict)
        else None
    )
    if not same_height(scene_ground, effective):
        errors.append(f"{label} ground height does not match scene parameters")
        valid = False
    return valid


def validate_native_manifest(manifest, input_manifest, errors):
    if not isinstance(manifest, dict):
        return
    if manifest.get("schema_version") != 1 or manifest.get("pct_commit") != PINNED_COMMIT:
        errors.append("native manifest schema or commit is invalid")
    artifacts = manifest.get("artifacts")
    if not isinstance(artifacts, list):
        errors.append("native manifest artifacts are required")
        return
    expected_roles = {"a_star", "ele_planner", "traj_opt", "common_smoothing", "gtsam", "metis"}
    roles = {item.get("role") for item in artifacts if isinstance(item, dict)}
    if not expected_roles <= roles:
        errors.append("native manifest artifact roles are incomplete")
    try:
        pct_root = Path(input_manifest["pct_root"]).resolve(strict=True)
    except (KeyError, OSError, TypeError, ValueError):
        errors.append("input manifest pct_root is invalid")
        return
    expected_ld = (
        f"{pct_root / 'planner/lib'}:"
        f"{pct_root / 'planner/lib/3rdparty/gtsam-4.1.1/install/lib'}"
    )
    if manifest.get("ld_library_path") != expected_ld:
        errors.append("native manifest LD_LIBRARY_PATH is not controlled")
    resolved_records = set()
    logical_records = {}
    internal_names = {
        "liba_star_search.so",
        "libgpmp_optimizer.so",
        "libmap_manager.so",
        "libele_planner_lib.so",
    }
    for item in artifacts:
        if not isinstance(item, dict):
            errors.append("native artifact record must be an object")
            continue
        role = item.get("role", "unknown")
        try:
            declared = Path(item["path"])
            resolved = Path(item["resolved_path"]).resolve(strict=True)
            declared.resolve(strict=True).relative_to(pct_root)
            resolved.relative_to(pct_root)
        except (KeyError, OSError, TypeError, ValueError):
            errors.append(f"native artifact {role} is missing or outside pct_root")
            continue
        resolved_name = str(resolved)
        if resolved_name in resolved_records:
            errors.append(f"native artifact {role} duplicates a resolved path")
            continue
        resolved_records.add(resolved_name)
        logical_paths = item.get("logical_paths")
        if not isinstance(logical_paths, list) or not logical_paths:
            errors.append(f"native artifact {role} logical paths are missing")
        else:
            for logical_name in logical_paths:
                try:
                    logical = Path(logical_name)
                    logical_resolved = str(logical.resolve(strict=True))
                    logical.resolve(strict=True).relative_to(pct_root)
                except (OSError, TypeError, ValueError):
                    errors.append(f"native artifact {role} logical path is invalid")
                    continue
                previous = logical_records.get(str(logical))
                if previous is not None and previous != logical_resolved:
                    errors.append(f"native artifact {role} has a conflicting logical path")
                logical_records[str(logical)] = logical_resolved
                if logical_resolved != resolved_name:
                    errors.append(f"native artifact {role} logical path resolves elsewhere")
        if not resolved.is_file():
            errors.append(f"native artifact {role} is missing")
            continue
        if resolved.stat().st_size != item.get("size") or sha256(resolved) != item.get("sha256"):
            errors.append(f"native artifact {role} identity mismatch")
        if role in ("a_star", "ele_planner", "traj_opt"):
            ldd_output = item.get("ldd")
            if not isinstance(ldd_output, str) or "not found" in ldd_output.lower():
                errors.append(f"native artifact {role} has invalid ldd output")
    if not internal_names <= {Path(name).name for name in resolved_records}:
        errors.append("native manifest PCT dependency closure is incomplete")


def validate_tomogram(result, result_path, errors):
    record = result.get("tomogram")
    path = bound_file(result_path, record, "tomogram", errors)
    if path is None:
        return
    shape = record.get("shape")
    if not (
        isinstance(shape, list)
        and len(shape) == 4
        and shape[0] == 5
        and all(isinstance(value, int) and not isinstance(value, bool) and value > 0 for value in shape)
    ):
        errors.append("tomogram metadata shape must be positive [5,layers,x,y]")
    center = record.get("center")
    if not (
        isinstance(center, list)
        and len(center) == 2
        and all(
            isinstance(value, (int, float))
            and not isinstance(value, bool)
            and math.isfinite(value)
            for value in center
        )
    ):
        errors.append("tomogram metadata center must be finite XY")
    for key in ("resolution", "slice_dh"):
        value = record.get(key)
        if (
            not isinstance(value, (int, float))
            or isinstance(value, bool)
            or not math.isfinite(value)
            or value <= 0
        ):
            errors.append(f"tomogram metadata {key} must be finite and positive")
    slice_h0 = record.get("slice_h0")
    if (
        not isinstance(slice_h0, (int, float))
        or isinstance(slice_h0, bool)
        or not math.isfinite(slice_h0)
    ):
        errors.append("tomogram metadata slice_h0 must be finite")
    provenance = result.get("provenance", {})
    if record.get("ground_height") != provenance.get("ground_height"):
        errors.append("tomogram ground height does not match result provenance")
    ground_height = record.get("ground_height")
    effective_ground_h = (
        ground_height.get("effective_ground_h")
        if isinstance(ground_height, dict)
        else None
    )
    if finite_number(effective_ground_h) and finite_number(record.get("slice_dh")):
        expected_slice_h0 = effective_ground_h + record["slice_dh"]
        if not same_height(slice_h0, expected_slice_h0):
            errors.append(
                "tomogram metadata slice_h0 does not match ground height plus slice_dh"
            )


def validate_evidence(result, result_path, expected_status, errors):
    evidence = result.get("evidence")
    if not isinstance(evidence, dict):
        errors.append("evidence bindings are required")
        return
    _, input_manifest = load_bound_json(
        result_path, evidence.get("input_manifest"), "input manifest", errors
    )
    _, native_manifest = load_bound_json(
        result_path, evidence.get("native_manifest"), "native manifest", errors
    )
    if not isinstance(input_manifest, dict):
        return
    if input_manifest.get("schema_version") != 1 or input_manifest.get("pct_commit") != PINNED_COMMIT:
        errors.append("input manifest schema or commit is invalid")
    request = input_manifest.get("request")
    if not isinstance(request, dict):
        errors.append("input manifest request is required")
    else:
        expected_request = dict(request)
        manifest_expected = expected_request.pop("expected_status", None)
        if expected_request != result.get("request"):
            errors.append("input manifest request does not match result")
        if manifest_expected != expected_status:
            errors.append("input manifest expected status does not match validation request")
    provenance = result.get("provenance", {})
    for key in ("pct_commit", "pcd_sha256", "scene", "scene_parameters", "runtime"):
        if input_manifest.get(key) != provenance.get(key):
            errors.append(f"input manifest {key} does not match result provenance")
    manifest_ground_height = input_manifest.get("ground_height")
    result_ground_height = provenance.get("ground_height")
    if manifest_ground_height != result_ground_height:
        errors.append("input manifest ground height does not match result provenance")
    if isinstance(request, dict) and request.get("ground_height") != manifest_ground_height:
        errors.append("input manifest request ground height does not match manifest")
    result_request = result.get("request")
    if (
        isinstance(result_request, dict)
        and result_request.get("ground_height") != result_ground_height
    ):
        errors.append("result request ground height does not match provenance")
    native_binding = input_manifest.get("native_manifest")
    if native_binding != evidence.get("native_manifest"):
        errors.append("input manifest native manifest binding does not match result")
    native_sha = evidence.get("native_manifest", {}).get("sha256")
    if provenance.get("native_manifest_sha256") != native_sha:
        errors.append("result provenance native manifest SHA-256 does not match")
    pcd = input_manifest.get("pcd")
    try:
        pcd_path = Path(pcd).resolve(strict=True)
        if not pcd_path.is_file() or sha256(pcd_path) != input_manifest.get("pcd_sha256"):
            errors.append("pcd SHA-256 does not match input manifest")
    except (OSError, TypeError, ValueError):
        errors.append("pcd file from input manifest is missing")
    validate_native_manifest(native_manifest, input_manifest, errors)
    validate_tomogram(result, result_path, errors)


def read_csv_points(path):
    with path.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.reader(stream))
    if not rows or rows[0] != ["x", "y", "z"]:
        raise ValueError("route csv must start with x,y,z header")
    return [[float(value) for value in row] for row in rows[1:]]


def validate_provenance(result, errors):
    provenance = result.get("provenance")
    if not isinstance(provenance, dict):
        errors.append("provenance must be an object")
        return
    if provenance.get("pct_commit") != PINNED_COMMIT:
        errors.append("provenance pct_commit does not match the pinned commit")
    digest = provenance.get("pcd_sha256")
    if not valid_sha256(digest):
        errors.append("provenance pcd_sha256 must be a SHA-256 digest")
    if not isinstance(provenance.get("scene"), str) or not provenance["scene"]:
        errors.append("provenance scene is required")
    if not isinstance(provenance.get("scene_parameters"), dict):
        errors.append("provenance scene_parameters are required")
    validate_ground_height(
        provenance.get("ground_height"),
        provenance.get("scene"),
        provenance.get("scene_parameters"),
        "provenance",
        errors,
    )
    runtime = provenance.get("runtime")
    required_runtime = ("python", "numpy", "open3d", "cupy", "cuda_runtime")
    if not isinstance(runtime, dict) or any(not runtime.get(key) for key in required_runtime):
        errors.append("provenance runtime versions are incomplete")


def validate_timings(result, errors):
    timings = result.get("timings_ms")
    if not isinstance(timings, dict):
        errors.append("timings_ms must be an object")
        return
    for key in ("generation_wall", "tomography_wall", "planning_wall"):
        if not finite_nonnegative(timings.get(key)):
            errors.append(f"timing {key} must be finite and nonnegative")
    gpu = timings.get("tomography_gpu")
    if not isinstance(gpu, dict):
        errors.append("timing tomography_gpu must be an object")
        return
    for key in ("t_map", "t_trav", "t_simp", "total"):
        if not finite_nonnegative(gpu.get(key)):
            errors.append(f"timing tomography_gpu.{key} must be finite and nonnegative")


def valid_point(point):
    return (
        isinstance(point, list)
        and len(point) == 3
        and all(isinstance(value, (int, float)) and math.isfinite(value) for value in point)
    )


def validate_reachable(result, result_path, thresholds, errors, summary):
    route = result.get("route")
    if not isinstance(route, dict):
        errors.append("reachable result must contain a route")
        return
    points = route.get("points")
    if not isinstance(points, list) or len(points) <= 1:
        errors.append("reachable route must contain more than one point")
        return
    summary["point_count"] = len(points)
    if route.get("point_count") != len(points):
        errors.append("route point_count does not match points")
    if not all(valid_point(point) for point in points):
        errors.append("route points must be finite Nx3 values")
        return

    csv_name = route.get("csv")
    digest = route.get("csv_sha256")
    if not isinstance(csv_name, str) or Path(csv_name).name != csv_name:
        errors.append("route csv must be a file beside the result")
    else:
        csv_path = result_path.parent / csv_name
        if not csv_path.is_file():
            errors.append("route csv is missing")
        else:
            actual_digest = hashlib.sha256(csv_path.read_bytes()).hexdigest()
            if actual_digest != digest:
                errors.append("route csv sha256 does not match")
            try:
                if read_csv_points(csv_path) != points:
                    errors.append("route csv points do not match embedded points")
            except (OSError, ValueError) as exc:
                errors.append(str(exc))

    segments = [distance(left, right) for left, right in zip(points, points[1:])]
    if any(length > thresholds["max_segment_m"] for length in segments):
        errors.append("route segment exceeds max-segment-m")
    request = result.get("request")
    if not validate_request(request, []):
        return
    start = request.get("start")
    goal = request.get("goal")
    if not (
        isinstance(start, list) and len(start) == 2 and valid_point(start + [0.0])
        and isinstance(goal, list) and len(goal) == 2 and valid_point(goal + [0.0])
    ):
        errors.append("request start and goal must be finite XY values")
        return
    start_error = distance(points[0][:2], start)
    goal_error = distance(points[-1][:2], goal)
    if start_error > thresholds["max_start_error_m"]:
        errors.append("route start error exceeds limit")
    if goal_error > thresholds["max_goal_error_m"]:
        errors.append("route goal error exceeds limit")
    summary.update({
        "total_length_m": sum(segments),
        "min_z": min(point[2] for point in points),
        "max_z": max(point[2] for point in points),
        "start_error_m": start_error,
        "goal_error_m": goal_error,
        "max_segment_m": max(segments),
    })


def validate_result(result, result_path, expected_status, thresholds):
    errors = []
    summary = {
        "valid": False,
        "status": result.get("status"),
        "expected_status": expected_status,
        "errors": errors,
        "point_count": 0,
        "total_length_m": None,
        "min_z": None,
        "max_z": None,
    }
    if result.get("schema_version") != 1:
        errors.append("schema_version must be 1")
    if expected_status not in ("reachable", "unreachable"):
        errors.append("expected status must be reachable or unreachable")
    if result.get("status") not in ("reachable", "unreachable"):
        errors.append("status must explicitly be reachable or unreachable")
    elif result["status"] != expected_status:
        errors.append("status does not match expected status")
    if result.get("expected_status") != expected_status:
        errors.append("recorded expected_status does not match validation request")
    for name, value in thresholds.items():
        if not finite_nonnegative(value):
            errors.append(f"threshold {name} must be finite and nonnegative")
    validate_provenance(result, errors)
    validate_timings(result, errors)
    validate_request(result.get("request"), errors)
    validate_evidence(result, result_path, expected_status, errors)
    if result.get("status") == "reachable":
        validate_reachable(result, result_path, thresholds, errors, summary)
    elif result.get("status") == "unreachable":
        if "route" not in result:
            errors.append("unreachable route must be null")
        elif result["route"] is not None:
            errors.append("unreachable result must not contain a route")
    summary["valid"] = not errors
    return summary


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--result", required=True, type=Path)
    parser.add_argument("--expected-status", required=True, choices=("reachable", "unreachable"))
    parser.add_argument("--max-segment-m", type=float, default=2.0)
    parser.add_argument("--max-start-error-m", type=float, default=0.5)
    parser.add_argument("--max-goal-error-m", type=float, default=0.5)
    return parser.parse_args()


def main():
    args = parse_args()
    try:
        result = json.loads(args.result.read_text(encoding="utf-8"))
        summary = validate_result(
            result,
            args.result.resolve(),
            args.expected_status,
            {
                "max_segment_m": args.max_segment_m,
                "max_start_error_m": args.max_start_error_m,
                "max_goal_error_m": args.max_goal_error_m,
            },
        )
    except (OSError, ValueError, TypeError, json.JSONDecodeError) as exc:
        summary = {"valid": False, "errors": [str(exc)]}
    print(json.dumps(summary, separators=(",", ":"), allow_nan=False))
    return 0 if summary["valid"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
