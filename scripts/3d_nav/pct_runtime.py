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


def _source_tree_sha256(pct_root: Path) -> str:
    digest = hashlib.sha256()
    for path in sorted(pct_root.rglob("*")):
        relative = path.relative_to(pct_root)
        if relative.parts and relative.parts[0] == ".git":
            continue
        if path.is_symlink():
            digest.update(b"L\0" + relative.as_posix().encode() + b"\0")
            digest.update(os.readlink(path).encode() + b"\0")
        elif path.is_file():
            digest.update(b"F\0" + relative.as_posix().encode() + b"\0")
            digest.update(str(path.stat().st_size).encode() + b"\0")
            digest.update(sha256(path).encode() + b"\0")
    return digest.hexdigest()


def verify_pct_checkout(
    pct_root: Path | str, audit_manifest: Path | str | None = None
) -> None:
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
    if status.returncode != 0:
        raise ValueError("could not inspect pinned PCT checkout")
    if not status.stdout:
        return
    if audit_manifest is None:
        raise ValueError("modified PCT checkout requires an audited manifest")
    try:
        audit = json.loads(Path(audit_manifest).read_text(encoding="utf-8"))
    except (OSError, UnicodeError, json.JSONDecodeError) as exc:
        raise ValueError("modified PCT checkout audit manifest is unavailable") from exc
    status_sha = hashlib.sha256(status.stdout.encode("utf-8")).hexdigest()
    if (
        not isinstance(audit, dict)
        or audit.get("schema_version") != 1
        or audit.get("pct_commit") != PINNED_COMMIT
        or audit.get("git_status_sha256") != status_sha
        or audit.get("source_tree_sha256") != _source_tree_sha256(pct_root)
    ):
        raise ValueError("modified PCT checkout does not match its audit manifest")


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
