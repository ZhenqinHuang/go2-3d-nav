#!/usr/bin/env python3
"""Shared fail-closed runtime helpers for pinned PCT build and planning."""

from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

from pct_offline_driver import (
    PINNED_COMMIT,
    apply_ground_height,
    atomic_json,
    collect_native_closure,
    controlled_ld_library_path,
    import_planner,
    import_tomography,
    require_request_in_bounds,
    runtime_versions,
    scene_parameters,
    sha256,
    verify_native_unchanged,
    write_native_manifest,
)


sys.dont_write_bytecode = True


class Cancelled(RuntimeError):
    pass


def check_cancelled(callback) -> None:
    if callback():
        raise Cancelled("PCT operation cancelled")


def verify_pct_checkout(pct_root: Path | str) -> None:
    pct_root = Path(pct_root).resolve(strict=True)
    commit = subprocess.run(
        ["git", "-C", str(pct_root), "rev-parse", "HEAD"],
        text=True,
        capture_output=True,
        check=False,
    )
    if commit.returncode != 0 or commit.stdout.strip() != PINNED_COMMIT:
        raise ValueError("PCT commit mismatch")
    status = subprocess.run(
        ["git", "-C", str(pct_root), "status", "--porcelain", "--untracked-files=all"],
        text=True,
        capture_output=True,
        check=False,
    )
    if status.returncode != 0 or status.stdout:
        raise ValueError("pinned PCT checkout is mutable")


def configure_native_environment(pct_root: Path | str) -> str:
    controlled = controlled_ld_library_path(Path(pct_root).resolve(strict=True))
    os.environ["LD_LIBRARY_PATH"] = controlled
    os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
    return controlled


def atomic_bytes(path: Path, payload: bytes) -> None:
    temporary = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    try:
        with temporary.open("xb") as stream:
            stream.write(payload)
        os.replace(temporary, path)
    except Exception:
        try:
            temporary.unlink()
        except FileNotFoundError:
            pass
        raise


def canonical_sha256(value) -> str:
    payload = json.dumps(
        value, sort_keys=True, separators=(",", ":"), allow_nan=False
    ).encode("utf-8")
    return hashlib.sha256(payload).hexdigest()


def require_runtime_metadata(runtime: dict) -> None:
    required = ("python", "numpy", "open3d", "cupy", "cuda_runtime")
    if not isinstance(runtime, dict) or any(
        runtime.get(name) in (None, "", "None") for name in required
    ):
        raise ValueError("CUDA and Python runtime metadata are incomplete")


def verify_native_manifest_unchanged(pct_root: Path | str, manifest: dict) -> None:
    if manifest.get("pct_commit") != PINNED_COMMIT:
        raise ValueError("PCT commit mismatch in native manifest")
    artifacts = manifest.get("artifacts")
    if not isinstance(artifacts, list):
        raise ValueError("native artifact closure is missing")
    expected = {
        item.get("resolved_path"): (item.get("size"), item.get("sha256"))
        for item in artifacts
        if isinstance(item, dict)
    }
    _, _, current, _ = collect_native_closure(Path(pct_root))
    observed = {
        item.get("resolved_path"): (item.get("size"), item.get("sha256"))
        for item in current
    }
    if observed != expected:
        raise ValueError("native artifact closure mutated")
