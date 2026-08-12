#!/usr/bin/env python3
"""Validate a schema-2 PCT bundle without deserializing its Tomogram."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import re
import sys


SCRIPT_DIR = Path(__file__).resolve().parent
SCRIPTS_ROOT = SCRIPT_DIR.parent
if str(SCRIPTS_ROOT) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_ROOT))

from map_bundle import BundleError, validate_3d_bundle  # noqa: E402


PINNED_COMMIT = "35cd73fd82bcd51bc538429294af7646b2a09815"


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _json_object(path: Path, label: str) -> dict:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, json.JSONDecodeError) as exc:
        raise ValueError(f"{label} is not valid JSON") from exc
    if not isinstance(value, dict):
        raise ValueError(f"{label} must be a JSON object")
    return value


def _finite_number(value) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and value == value and abs(value) != float("inf")


def validate_pct_bundle(
    root: Path | str,
    expected_manifest_sha256: str,
) -> dict:
    root = Path(root)
    try:
        manifest = validate_3d_bundle(root)
    except BundleError as exc:
        raise ValueError(str(exc)) from exc
    actual_manifest_sha = sha256(root / "bundle_manifest.json")
    if re.fullmatch(r"[0-9a-f]{64}", expected_manifest_sha256 or "") is None:
        raise ValueError("expected bundle manifest SHA-256 is invalid")
    if actual_manifest_sha != expected_manifest_sha256:
        raise ValueError("stale bundle SHA does not match active bundle")

    metadata = _json_object(root / "tomogram_metadata.json", "Tomogram metadata")
    native = _json_object(root / "pct_native_manifest.json", "PCT native manifest")
    runtime = metadata.get("runtime")
    if not isinstance(runtime, dict) or any(
        runtime.get(name) in (None, "", "None")
        for name in ("python", "numpy", "open3d", "cupy", "cuda_runtime")
    ):
        raise ValueError("CUDA and Python runtime metadata are incomplete")
    if native.get("pct_commit") != PINNED_COMMIT:
        raise ValueError("PCT commit does not match the pinned commit")
    artifacts = native.get("artifacts")
    if not isinstance(artifacts, list) or not artifacts:
        raise ValueError("native artifact closure is missing")
    if metadata.get("scene") not in ("Spiral", "Building", "Plaza"):
        raise ValueError("Tomogram metadata scene is invalid")
    if not _finite_number(metadata.get("resolution")) or metadata["resolution"] <= 0:
        raise ValueError("Tomogram metadata resolution is invalid")
    center = metadata.get("center")
    if not isinstance(center, list) or len(center) != 2 or not all(_finite_number(item) for item in center):
        raise ValueError("Tomogram metadata center is invalid")
    map_dim = metadata.get("map_dim")
    if not isinstance(map_dim, list) or len(map_dim) != 2 or not all(type(item) is int and item > 0 for item in map_dim):
        raise ValueError("Tomogram metadata map_dim is invalid")
    if type(metadata.get("n_layers")) is not int or metadata["n_layers"] <= 0:
        raise ValueError("Tomogram metadata n_layers is invalid")
    return {
        "bundle_id": manifest.get("bundle_id"),
        "manifest_sha256": actual_manifest_sha,
        "metadata": metadata,
        "native_manifest": native,
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("--manifest-sha256", required=True)
    args = parser.parse_args(argv)
    try:
        result = validate_pct_bundle(args.root, args.manifest_sha256)
        output = {"status": "valid", **result}
        code = 0
    except (OSError, ValueError) as exc:
        output = {"status": "invalid", "error": str(exc)}
        code = 1
    print(json.dumps(output, separators=(",", ":"), allow_nan=False))
    return code


if __name__ == "__main__":
    raise SystemExit(main())
