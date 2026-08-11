#!/usr/bin/env python3
"""Evaluate exactly 20 offline source-to-target registration cases."""

import argparse
import hashlib
import json
import math
import os
import posixpath
import re
import subprocess
import tempfile
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
STAGING_PREFIX = "/home/nvidia/Go2_Nav_ws_staging/3d-nav-feasibility-"
ARTIFACT_ROOT = ROOT / "artifacts/3d_nav_feasibility/registration"
DEFAULT_THRESHOLDS = {
    "coarse_voxel_size": 0.3,
    "fine_downsampling_resolution": 0.15,
    "max_correspondence_distance": 1.0,
    "min_coarse_inliers": 3,
    "min_coarse_inlier_ratio": 0.01,
    "min_fine_inliers": 20,
    "min_fine_inlier_ratio": 0.05,
    "num_threads": 4,
    "max_iterations": 40,
}
REAL_GROUND_TRUTH_PROVENANCE = {
    "validated_tf",
    "survey_control",
    "manual_independent_registration",
}
REQUIRED_CASES = 20
REQUIRED_SUCCESSES = 19
TRANSLATION_LIMIT_M = 0.20
YAW_LIMIT_DEG = 5.0
FIXTURE_PATH_PARTS = {"smoke", "synthetic", "generated"}
SHA256_PATTERN = re.compile(r"[0-9a-f]{64}")
IDENTITY_TRANSFORM = [
    1, 0, 0, 0,
    0, 1, 0, 0,
    0, 0, 1, 0,
    0, 0, 0, 1,
]


def parse_cases_bytes(cases_bytes):
    manifest = json.loads(cases_bytes)
    if not isinstance(manifest, dict):
        raise ValueError("cases manifest must be a JSON object")
    manifest["_cases_sha256"] = hashlib.sha256(cases_bytes).hexdigest()
    return manifest


def normalized_relative_path(value, label):
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{label} must be a nonempty relative path")
    normalized = posixpath.normpath(value.replace("\\", "/"))
    if normalized in {".", ".."} or normalized.startswith("../") or normalized.startswith("/"):
        raise ValueError(f"{label} must be relative to the cases directory")
    if any(part.lower() in FIXTURE_PATH_PARTS for part in normalized.split("/")):
        raise ValueError(f"{label} points to a fixture artifact layout")
    return normalized


def require_sha256(value, label):
    if not isinstance(value, str) or not SHA256_PATTERN.fullmatch(value):
        raise ValueError(f"{label} requires a lowercase 64-hex SHA-256")


def validate_transform_values(value, label):
    if not isinstance(value, list) or len(value) != 16:
        raise ValueError(f"{label} must contain exactly 16 row-major values")
    if any(isinstance(item, bool) or not isinstance(item, (int, float)) or
           not math.isfinite(item) for item in value):
        raise ValueError(f"{label} must contain only finite numeric values")


def effective_initial_pose(case):
    pose = case.get("initial_pose", IDENTITY_TRANSFORM)
    validate_transform_values(pose, f"case {case.get('case_id')} initial_pose")
    return list(pose)


def probe_exited_successfully(exit_code):
    return type(exit_code) is int and exit_code == 0


def sha256_file(path):
    digest = hashlib.sha256()
    with path.open("rb") as source_file:
        for chunk in iter(lambda: source_file.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def resolve_regular_file(cases_directory, relative_path, artifact_root, label):
    path = (cases_directory / relative_path).resolve()
    if cases_directory != path.parent and cases_directory not in path.parents:
        raise ValueError(f"{label} escapes the cases directory")
    if not path.is_file():
        raise ValueError(f"{label} is not a regular file under cases directory")
    try:
        artifact_relative = path.relative_to(artifact_root)
    except ValueError as error:
        raise ValueError(f"{label} escapes artifact directory") from error
    if any(part.lower() in FIXTURE_PATH_PARTS for part in artifact_relative.parts):
        raise ValueError(f"{label} points to a fixture artifact layout")
    return path


def validate_manifest(manifest):
    require_sha256(manifest.get("_cases_sha256"), "runtime cases_sha256")
    if manifest.get("transform_direction") != "source_to_target":
        raise ValueError("transform_direction must be source_to_target")
    normalized_relative_path(manifest.get("target"), "target")
    require_sha256(manifest.get("target_sha256"), "target_sha256")
    dataset = manifest.get("dataset")
    if not isinstance(dataset, dict):
        raise ValueError("dataset metadata is required")
    if dataset.get("kind") != "real" or dataset.get("representative") is not True:
        raise ValueError("dataset must declare kind=real and representative=true")
    normalized_relative_path(dataset.get("source_manifest"), "dataset.source_manifest")
    require_sha256(dataset.get("source_manifest_sha256"), "dataset.source_manifest_sha256")
    if dataset.get("ground_truth_provenance") not in REAL_GROUND_TRUTH_PROVENANCE:
        raise ValueError("dataset.ground_truth_provenance is not an allowed real-data source")

    cases = manifest.get("cases")
    if not isinstance(cases, list) or len(cases) != 20:
        raise ValueError("exactly 20 real cases are required")
    case_ids = set()
    source_ids = set()
    source_paths = set()
    source_hashes = set()
    for index, case in enumerate(cases):
        if not isinstance(case, dict):
            raise ValueError(f"case {index} must be an object")
        case_id = case.get("case_id")
        source_id = case.get("source_id")
        source = case.get("source")
        source_sha256 = case.get("source_sha256")
        if not isinstance(case_id, str) or not case_id.strip():
            raise ValueError(f"case {index} requires a nonempty case_id")
        if not isinstance(source_id, str) or not source_id.strip():
            raise ValueError(f"case {index} requires a nonempty source_id")
        if not isinstance(source, str) or not source.strip():
            raise ValueError(f"case {index} requires a nonempty source path")
        normalized_source = normalized_relative_path(source, f"case {case_id} source")
        require_sha256(source_sha256, f"case {case_id} source_sha256")
        if case_id in case_ids:
            raise ValueError(f"duplicate case_id: {case_id}")
        if source_id in source_ids:
            raise ValueError(f"duplicate source_id: {source_id}")
        if normalized_source in source_paths:
            raise ValueError(f"duplicate normalized source path: {normalized_source}")
        if source_sha256 in source_hashes:
            raise ValueError(f"duplicate source_sha256: {source_sha256}")
        if case.get("is_synthetic") is not False:
            raise ValueError(f"case {case_id} must declare is_synthetic=false")
        validate_transform_values(
            case.get("T_target_source"), f"case {case_id} T_target_source"
        )
        effective_initial_pose(case)
        case_ids.add(case_id)
        source_ids.add(source_id)
        source_paths.add(normalized_source)
        source_hashes.add(source_sha256)


def resolve_bound_artifacts(manifest, cases_path, artifact_root, probe, build_root):
    validate_manifest(manifest)
    cases_path = cases_path.resolve()
    artifact_root = artifact_root.resolve()
    probe = probe.resolve()
    build_root = build_root.resolve()
    cases_directory = cases_path.parent
    try:
        cases_relative = cases_path.relative_to(artifact_root)
    except ValueError as error:
        raise ValueError("cases manifest must be inside the registration artifact directory") from error
    if any(part.lower() in FIXTURE_PATH_PARTS for part in cases_relative.parts):
        raise ValueError("real gate cannot use a fixture artifact layout")

    target_relative = normalized_relative_path(manifest["target"], "target")
    target = resolve_regular_file(
        cases_directory, target_relative, artifact_root, "target"
    )
    if sha256_file(target) != manifest["target_sha256"]:
        raise ValueError("target SHA-256 mismatch")

    source_manifest_relative = normalized_relative_path(
        manifest["dataset"]["source_manifest"], "dataset.source_manifest"
    )
    source_manifest = resolve_regular_file(
        cases_directory, source_manifest_relative, artifact_root, "source_manifest"
    )
    if sha256_file(source_manifest) != manifest["dataset"]["source_manifest_sha256"]:
        raise ValueError("source_manifest SHA-256 mismatch")

    if build_root not in probe.parents or not probe.is_file():
        raise ValueError("probe is not a regular file in the staging registration build")

    sources = {}
    for case in manifest["cases"]:
        source = resolve_regular_file(
            cases_directory,
            normalized_relative_path(case["source"], f"case {case['case_id']} source"),
            artifact_root,
            f"case {case['case_id']} source",
        )
        if sha256_file(source) != case["source_sha256"]:
            raise ValueError(f"case {case['case_id']} source SHA-256 mismatch")
        sources[case["case_id"]] = source
    return {
        "sources": sources,
        "target": target,
        "target_sha256": manifest["target_sha256"],
        "source_manifest": source_manifest,
        "source_manifest_sha256": manifest["dataset"]["source_manifest_sha256"],
        "probe_sha256": sha256_file(probe),
    }


def yaw(transform):
    return math.atan2(transform[4], transform[0])


def score_case(result, expected, thresholds, probe_exit_code):
    if not probe_exited_successfully(probe_exit_code):
        return {
            "probe_success": False,
            "translation_error_m": None,
            "yaw_error_deg": None,
            "evaluation_reason": f"probe exited with exit code {probe_exit_code}",
        }
    if result.get("transform_direction") != "source_to_target":
        return {
            "probe_success": False,
            "translation_error_m": None,
            "yaw_error_deg": None,
            "evaluation_reason": "probe transform_direction mismatch",
        }
    if result.get("thresholds") != thresholds:
        return {
            "probe_success": False,
            "translation_error_m": None,
            "yaw_error_deg": None,
            "evaluation_reason": "probe effective thresholds mismatch",
        }
    transform = result.get("transform")
    if not isinstance(transform, list) or len(transform) != 16:
        return {
            "probe_success": False,
            "translation_error_m": None,
            "yaw_error_deg": None,
            "evaluation_reason": "probe did not return a 4x4 transform",
        }
    translation_error = math.sqrt(
        sum((transform[index] - expected[index]) ** 2 for index in (3, 7, 11))
    )
    yaw_error = abs(math.atan2(math.sin(yaw(transform) - yaw(expected)),
                               math.cos(yaw(transform) - yaw(expected))))
    return {
        "probe_success": bool(result.get("coarse_converged") and result.get("fine_converged")),
        "translation_error_m": translation_error,
        "yaw_error_deg": math.degrees(yaw_error),
        "evaluation_reason": result.get("rejection_reason", ""),
    }


def summarize(results, manifest):
    validate_manifest(manifest)
    if len(results) != REQUIRED_CASES:
        raise ValueError("expected exactly one result per manifest case")
    manifest_cases = {case["case_id"]: case for case in manifest["cases"]}
    cases_sha256 = manifest["_cases_sha256"]
    thresholds = effective_thresholds(manifest)
    expected_dataset_identity = (
        manifest["target"],
        manifest["target_sha256"],
        manifest["dataset"]["source_manifest"],
        manifest["dataset"]["source_manifest_sha256"],
    )
    result_ids = set()
    probe_identities = set()
    for result in results:
        case_id = result.get("case_id")
        if case_id in result_ids:
            raise ValueError(f"duplicate result case_id: {case_id}")
        expected = manifest_cases.get(case_id)
        if expected is None:
            raise ValueError(f"result case_id is not in manifest: {case_id}")
        identity = (result.get("source_id"), result.get("source_sha256"))
        if identity != (expected["source_id"], expected["source_sha256"]):
            raise ValueError(f"result identity mismatch for case {case_id}")
        if result.get("cases_sha256") != cases_sha256:
            raise ValueError(f"result cases_sha256 mismatch for case {case_id}")
        if result.get("expected_T_target_source") != expected["T_target_source"]:
            raise ValueError(f"result expected transform mismatch for case {case_id}")
        if result.get("initial_pose") != effective_initial_pose(expected):
            raise ValueError(f"result initial pose mismatch for case {case_id}")
        dataset_identity = (
            result.get("target"), result.get("target_sha256"),
            result.get("source_manifest"), result.get("source_manifest_sha256"),
        )
        if dataset_identity != expected_dataset_identity:
            raise ValueError(f"result dataset identity mismatch for case {case_id}")
        require_sha256(result.get("probe_sha256"), f"result {case_id} probe_sha256")
        if not isinstance(result.get("probe"), str) or not result["probe"]:
            raise ValueError(f"result {case_id} requires a probe path identity")
        probe_identities.add((result["probe"], result["probe_sha256"]))
        if result.get("effective_thresholds") != thresholds:
            raise ValueError(f"result effective thresholds mismatch for case {case_id}")
        result_ids.add(case_id)
    if result_ids != set(manifest_cases):
        raise ValueError("expected exactly one result per manifest case")
    if len(probe_identities) != 1:
        raise ValueError("all results must use one probe binary identity")
    successful = sum(
        probe_exited_successfully(result.get("probe_exit_code"))
        and result["probe_success"]
        and result["translation_error_m"] is not None
        and result["translation_error_m"] <= TRANSLATION_LIMIT_M
        and result["yaw_error_deg"] is not None
        and result["yaw_error_deg"] <= YAW_LIMIT_DEG
        for result in results
    )
    probe_path, probe_sha256 = next(iter(probe_identities))
    return {
        "transform_direction": "source_to_target",
        "case_count": len(results),
        "required_cases": REQUIRED_CASES,
        "successful_cases": successful,
        "required_successes": REQUIRED_SUCCESSES,
        "translation_limit_m": TRANSLATION_LIMIT_M,
        "yaw_limit_deg": YAW_LIMIT_DEG,
        "cases_sha256": cases_sha256,
        "target": manifest["target"],
        "target_sha256": manifest["target_sha256"],
        "source_manifest": manifest["dataset"]["source_manifest"],
        "source_manifest_sha256": manifest["dataset"]["source_manifest_sha256"],
        "probe": probe_path,
        "probe_sha256": probe_sha256,
        "effective_thresholds": thresholds,
        "gate_passed": successful >= REQUIRED_SUCCESSES,
    }


def effective_thresholds(manifest):
    overrides = manifest.get("thresholds", {})
    if not isinstance(overrides, dict) or not set(overrides).issubset(DEFAULT_THRESHOLDS):
        raise ValueError("thresholds contains an unknown key or is not an object")
    return {**DEFAULT_THRESHOLDS, **overrides}


def ensure_output_safe(output, cases_path, identities, probe):
    output = output.resolve()
    collisions = {
        cases_path.resolve(),
        identities["target"].resolve(),
        identities["source_manifest"].resolve(),
        probe.resolve(),
        *(source.resolve() for source in identities["sources"].values()),
    }
    if output in collisions:
        raise ValueError("output collides with an input, manifest, or probe artifact")


def write_results_atomically(output, evaluations):
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", newline="\n", dir=output.parent,
            prefix=f".{output.name}.", suffix=".tmp", delete=False,
        ) as result_file:
            temporary = Path(result_file.name)
            for evaluation in evaluations:
                result_file.write(json.dumps(evaluation, separators=(",", ":")) + "\n")
        os.replace(temporary, output)
        temporary = None
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def threshold_arguments(thresholds):
    return [
        "--coarse-voxel-size", str(thresholds["coarse_voxel_size"]),
        "--fine-downsampling-resolution", str(thresholds["fine_downsampling_resolution"]),
        "--max-correspondence-distance", str(thresholds["max_correspondence_distance"]),
        "--min-coarse-inliers", str(thresholds["min_coarse_inliers"]),
        "--min-coarse-inlier-ratio", str(thresholds["min_coarse_inlier_ratio"]),
        "--min-fine-inliers", str(thresholds["min_fine_inliers"]),
        "--min-fine-inlier-ratio", str(thresholds["min_fine_inlier_ratio"]),
        "--num-threads", str(thresholds["num_threads"]),
        "--max-iterations", str(thresholds["max_iterations"]),
    ]


def main():
    parser = argparse.ArgumentParser(
        description="Read JSON-compatible YAML cases and evaluate the 19/20 registration gate."
    )
    parser.add_argument("--cases", required=True, type=Path)
    parser.add_argument("--probe", required=True, type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()

    if not ROOT.as_posix().startswith(STAGING_PREFIX):
        raise SystemExit("evaluation is allowed only in a 3D navigation staging tree")
    cases_path = args.cases.resolve()
    artifact_root = ARTIFACT_ROOT.resolve()
    if artifact_root not in cases_path.parents:
        raise SystemExit("cases must be below artifacts/3d_nav_feasibility/registration")
    try:
        cases_bytes = cases_path.read_bytes()
        data = parse_cases_bytes(cases_bytes)
    except (OSError, ValueError, json.JSONDecodeError) as error:
        raise SystemExit(f"invalid cases JSON: {error}") from error
    cases = data.get("cases", [])
    try:
        validate_manifest(data)
    except ValueError as error:
        raise SystemExit(f"invalid real-gate manifest: {error}") from error
    output = (args.output or cases_path.with_name("results.jsonl")).resolve()
    if artifact_root not in output.parents:
        raise SystemExit("output must be below artifacts/3d_nav_feasibility/registration")
    probe = args.probe.resolve()
    build_root = (ROOT / "artifacts/3d_nav_feasibility/registration_build").resolve()
    if build_root not in probe.parents:
        raise SystemExit("probe must come from a staging registration build")
    try:
        identities = resolve_bound_artifacts(data, cases_path, artifact_root, probe, build_root)
    except ValueError as error:
        raise SystemExit(f"invalid real-gate bound artifact: {error}") from error
    target = identities["target"]
    try:
        thresholds = effective_thresholds(data)
        ensure_output_safe(output, cases_path, identities, probe)
    except ValueError as error:
        raise SystemExit(f"invalid evaluator configuration: {error}") from error
    output.parent.mkdir(parents=True, exist_ok=True)

    evaluations = []
    for case in cases:
        source = identities["sources"][case["case_id"]]
        expected = case["T_target_source"]
        initial_pose = effective_initial_pose(case)
        command = [
            str(probe),
            "--source", str(source),
            "--target", str(target),
            *threshold_arguments(thresholds),
        ]
        if "initial_pose" in case:
            command.extend(["--initial-pose", ",".join(map(str, initial_pose))])
        process = subprocess.run(command, text=True, capture_output=True, check=False)
        lines = [line for line in process.stdout.splitlines() if line.strip()]
        if len(lines) != 1:
            probe_result = {
                "coarse_converged": False,
                "fine_converged": False,
                "rejection_reason": "probe stdout was not exactly one JSON line",
            }
        else:
            try:
                probe_result = json.loads(lines[0])
            except json.JSONDecodeError:
                probe_result = {
                    "coarse_converged": False,
                    "fine_converged": False,
                    "rejection_reason": "probe stdout was not valid JSON",
                }
        evaluation = score_case(probe_result, expected, thresholds, process.returncode)
        evaluation.update(
            {
                "case_id": case["case_id"],
                "source_id": case["source_id"],
                "source_sha256": case["source_sha256"],
                "cases_sha256": data["_cases_sha256"],
                "expected_T_target_source": list(expected),
                "initial_pose": initial_pose,
                "target": data["target"],
                "target_sha256": identities["target_sha256"],
                "source_manifest": data["dataset"]["source_manifest"],
                "source_manifest_sha256": identities["source_manifest_sha256"],
                "probe": str(probe),
                "probe_sha256": identities["probe_sha256"],
                "effective_thresholds": thresholds,
                "probe_exit_code": process.returncode,
                "probe_result": probe_result,
                "stderr": process.stderr,
            }
        )
        evaluations.append(evaluation)

    summary = summarize(evaluations, data)
    write_results_atomically(output, evaluations)
    print(json.dumps(summary, separators=(",", ":")))
    raise SystemExit(0 if summary["gate_passed"] else 1)


if __name__ == "__main__":
    main()
