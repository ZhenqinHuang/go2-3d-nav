#!/usr/bin/env python3
"""Validate and atomically promote the canonical FAST-LIO/Nav2 map bundle.

The manifest is JSON stored in ``map_manifest.yaml``. JSON is valid YAML 1.2,
while keeping this safety-critical utility limited to the Python standard
library available on the Jetson.
"""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import errno
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import stat
import sys
import tempfile
import secrets
from typing import Callable


DATA_FILES = ("MID360.pcd", "MID360_map.pgm", "MID360_map.yaml")
MANIFEST_NAME = "map_manifest.yaml"
ALL_FILES = (*DATA_FILES, MANIFEST_NAME)
REQUIRED_3D_FILES = (
    "MID360.pcd",
    "tomogram.pickle",
    "tomogram_metadata.json",
    "pct_native_manifest.json",
    "global_preview.json",
    "generation.log",
)
THREE_D_MANIFEST_NAME = "bundle_manifest.json"
THREE_D_ALL_FILES = (*REQUIRED_3D_FILES, THREE_D_MANIFEST_NAME)
ACTIVE_3D_NAME = "active.json"
PINNED_PCT_COMMIT = "35cd73fd82bcd51bc538429294af7646b2a09815"
DurabilityHelper = Callable[[str, Path], None]


class BundleError(RuntimeError):
    pass


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _required_file(root: Path, name: str) -> Path:
    path = root / name
    if not path.is_file() or path.stat().st_size <= 0:
        raise BundleError(f"map bundle is missing non-empty {name}")
    return path


def _valid_bundle_id(bundle_id: object) -> bool:
    return isinstance(bundle_id, str) and re.fullmatch(
        r"[A-Za-z0-9][A-Za-z0-9._-]{0,95}", bundle_id
    ) is not None


def _required_regular_file(root: Path, name: str) -> Path:
    path = root / name
    try:
        metadata = path.lstat()
    except OSError as exc:
        raise BundleError(f"3D map bundle is missing non-empty {name}") from exc
    if not stat.S_ISREG(metadata.st_mode) or path.is_symlink():
        raise BundleError(f"3D map bundle {name} must be a regular file")
    if metadata.st_size <= 0:
        raise BundleError(f"3D map bundle is missing non-empty {name}")
    return path


def _load_json_file(path: Path, label: str) -> dict:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, json.JSONDecodeError) as exc:
        raise BundleError(f"{label} is not valid JSON") from exc
    if not isinstance(value, dict):
        raise BundleError(f"{label} must contain a JSON object")
    return value


def _write_json_exclusive(path: Path, value: dict) -> None:
    payload = (json.dumps(value, ensure_ascii=False, indent=2) + "\n").encode("utf-8")
    descriptor = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    try:
        with os.fdopen(descriptor, "wb") as stream:
            stream.write(payload)
    except Exception:
        try:
            path.unlink()
        except FileNotFoundError:
            pass
        raise


def _default_durability(kind: str, path: Path) -> None:
    if kind == "file":
        flags = os.O_RDONLY
        if os.name == "nt":
            flags = os.O_RDWR | getattr(os, "O_BINARY", 0)
        descriptor = os.open(path, flags)
    elif kind == "directory":
        if os.name == "nt":
            return
        descriptor = os.open(path, os.O_RDONLY | getattr(os, "O_DIRECTORY", 0))
    else:
        raise ValueError(f"unsupported durability kind: {kind}")
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


def _durable(kind: str, path: Path, helper: DurabilityHelper | None) -> None:
    (helper or _default_durability)(kind, path)


def create_3d_manifest(root: Path | str, *, bundle_id: str) -> dict:
    root = Path(root)
    if root.is_symlink() or not root.is_dir():
        raise BundleError("3D map staging root must be a regular directory")
    if not _valid_bundle_id(bundle_id):
        raise BundleError("bundle_id contains unsupported characters")

    files = {}
    for name in REQUIRED_3D_FILES:
        path = _required_regular_file(root, name)
        files[name] = {"bytes": path.stat().st_size, "sha256": _sha256(path)}
    for name in (
        "tomogram_metadata.json",
        "pct_native_manifest.json",
        "global_preview.json",
    ):
        _load_json_file(root / name, name)

    manifest = {
        "schema_version": 2,
        "bundle_id": bundle_id,
        "created_at": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "files": files,
    }
    target = root / THREE_D_MANIFEST_NAME
    temporary = root / f".{THREE_D_MANIFEST_NAME}.tmp"
    try:
        _write_json_exclusive(temporary, manifest)
        os.replace(temporary, target)
    except OSError as exc:
        try:
            temporary.unlink()
        except FileNotFoundError:
            pass
        raise BundleError(f"could not write 3D map manifest: {exc}") from exc
    return manifest


def validate_3d_bundle(root: Path | str) -> dict:
    root = Path(root)
    if root.is_symlink() or not root.is_dir():
        raise BundleError("3D map bundle root must be a regular directory")
    actual_names = {path.name for path in root.iterdir()}
    if actual_names != set(THREE_D_ALL_FILES):
        raise BundleError("3D map bundle must contain exactly the canonical files")

    manifest_path = _required_regular_file(root, THREE_D_MANIFEST_NAME)
    manifest = _load_json_file(manifest_path, "3D map manifest")
    if manifest.get("schema_version") != 2:
        raise BundleError("unsupported 3D map manifest schema_version")
    if not _valid_bundle_id(manifest.get("bundle_id")):
        raise BundleError("3D map manifest has invalid bundle_id")
    records = manifest.get("files")
    if not isinstance(records, dict) or set(records) != set(REQUIRED_3D_FILES):
        raise BundleError("3D map manifest must list exactly the canonical files")

    for name in REQUIRED_3D_FILES:
        path = _required_regular_file(root, name)
        record = records.get(name)
        if not isinstance(record, dict):
            raise BundleError(f"invalid manifest record for {name}")
        if record.get("bytes") != path.stat().st_size:
            raise BundleError(f"size mismatch for {name}")
        if record.get("sha256") != _sha256(path):
            raise BundleError(f"SHA-256 mismatch for {name}")
    metadata = _load_json_file(root / "tomogram_metadata.json", "Tomogram metadata")
    native = _load_json_file(root / "pct_native_manifest.json", "PCT native manifest")
    if metadata.get("frame_id") != "map":
        raise BundleError("Tomogram metadata frame_id must be map")
    if metadata.get("pcd_sha256") != records["MID360.pcd"]["sha256"]:
        raise BundleError("Tomogram metadata PCD SHA-256 mismatch")
    if metadata.get("native_manifest_sha256") != records["pct_native_manifest.json"]["sha256"]:
        raise BundleError("Tomogram metadata native manifest SHA-256 mismatch")
    if (
        metadata.get("pct_commit") != PINNED_PCT_COMMIT
        or native.get("pct_commit") != PINNED_PCT_COMMIT
    ):
        raise BundleError("Tomogram metadata PCT commit mismatch")
    runtime = metadata.get("runtime")
    if not isinstance(runtime, dict) or any(
        runtime.get(name) in (None, "", "None")
        for name in ("python", "numpy", "open3d", "cupy", "cuda_runtime")
    ):
        raise BundleError("Tomogram runtime metadata is incomplete")
    artifacts = native.get("artifacts")
    if not isinstance(artifacts, list) or not artifacts:
        raise BundleError("PCT native artifact closure must be nonempty")
    for artifact in artifacts:
        if (
            not isinstance(artifact, dict)
            or not isinstance(artifact.get("resolved_path"), str)
            or not artifact["resolved_path"]
            or type(artifact.get("size")) is not int
            or artifact["size"] <= 0
            or not isinstance(artifact.get("sha256"), str)
            or re.fullmatch(r"[0-9a-f]{64}", artifact["sha256"]) is None
        ):
            raise BundleError("PCT native artifact closure record is invalid")
    shape = metadata.get("shape")
    map_dim = metadata.get("map_dim")
    if (
        not isinstance(shape, list)
        or len(shape) != 4
        or not all(type(item) is int and item > 0 for item in shape)
        or not isinstance(map_dim, list)
        or len(map_dim) != 2
        or shape[1] != metadata.get("n_layers")
        or shape[2:] != map_dim
    ):
        raise BundleError("Tomogram metadata shape is inconsistent")
    for name in ("resolution", "slice_h0", "slice_dh"):
        value = metadata.get(name)
        if not isinstance(value, (int, float)) or isinstance(value, bool) or not math.isfinite(value):
            raise BundleError(f"Tomogram metadata {name} is invalid")
    if metadata["resolution"] <= 0 or metadata["slice_dh"] <= 0:
        raise BundleError("Tomogram metadata resolution and slice_dh must be positive")
    return manifest


def validate_active_3d(maps_root: Path | str) -> dict:
    maps_root = Path(maps_root)
    if maps_root.is_symlink() or not maps_root.is_dir():
        raise BundleError("3D maps root must be a regular directory")
    active_path = _required_regular_file(maps_root, ACTIVE_3D_NAME)
    active = _load_json_file(active_path, "active 3D map pointer")
    if set(active) != {
        "schema_version",
        "active_bundle",
        "bundle_manifest_sha256",
    } or active.get("schema_version") != 1:
        raise BundleError("active 3D map pointer has an unsupported schema")
    bundle_id = active.get("active_bundle")
    if not _valid_bundle_id(bundle_id):
        raise BundleError("active 3D map pointer has invalid bundle_id")
    manifest_sha = active.get("bundle_manifest_sha256")
    if not isinstance(manifest_sha, str) or re.fullmatch(r"[0-9a-f]{64}", manifest_sha) is None:
        raise BundleError("active 3D map pointer has invalid manifest SHA-256")

    bundle_root = maps_root / "bundles" / bundle_id
    manifest = validate_3d_bundle(bundle_root)
    if manifest["bundle_id"] != bundle_id:
        raise BundleError("active 3D map bundle_id does not match its manifest")
    if _sha256(bundle_root / THREE_D_MANIFEST_NAME) != manifest_sha:
        raise BundleError("active 3D map manifest SHA-256 mismatch")
    return active


def promote_3d(
    staging: Path | str,
    maps_root: Path | str,
    *,
    durability: DurabilityHelper | None = None,
) -> dict:
    staging = Path(staging)
    maps_root = Path(maps_root)
    incoming = validate_3d_bundle(staging)
    if maps_root.is_symlink():
        raise BundleError("3D maps root must not be a symlink")
    maps_root.mkdir(parents=True, exist_ok=True)
    bundles_root = maps_root / "bundles"
    if bundles_root.is_symlink():
        raise BundleError("3D bundles root must not be a symlink")
    bundles_root.mkdir(exist_ok=True)

    active_path = maps_root / ACTIVE_3D_NAME
    if active_path.exists() or active_path.is_symlink():
        validate_active_3d(maps_root)
    target = bundles_root / incoming["bundle_id"]
    if target.exists() or target.is_symlink():
        raise BundleError(f"immutable 3D bundle already exists: {target}")
    if staging.stat().st_dev != bundles_root.stat().st_dev:
        raise BundleError("cross-device 3D map promotion is not supported")

    active_temporary = maps_root / (
        f".{ACTIVE_3D_NAME}.{os.getpid()}.{secrets.token_hex(8)}.tmp"
    )
    pointer_replaced = False
    temporary_written = False
    try:
        for name in THREE_D_ALL_FILES:
            _durable("file", staging / name, durability)
        _durable("directory", staging, durability)
        try:
            os.replace(staging, target)
        except OSError as exc:
            if exc.errno == errno.EXDEV:
                raise BundleError(
                    "cross-device 3D map promotion is not supported"
                ) from exc
            raise
        _durable("directory", bundles_root, durability)

        pointer = {
            "schema_version": 1,
            "active_bundle": incoming["bundle_id"],
            "bundle_manifest_sha256": _sha256(target / THREE_D_MANIFEST_NAME),
        }
        _write_json_exclusive(active_temporary, pointer)
        temporary_written = True
        _durable("file", active_temporary, durability)
        os.replace(active_temporary, active_path)
        pointer_replaced = True
        _durable("directory", maps_root, durability)
        return validate_active_3d(maps_root)
    except BundleError:
        raise
    except Exception as exc:
        raise BundleError(f"3D map promotion failed: {exc}") from exc
    finally:
        if temporary_written and not pointer_replaced:
            try:
                active_temporary.unlink()
            except FileNotFoundError:
                pass


def create_manifest(root: Path | str, *, bundle_id: str) -> dict:
    root = Path(root)
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._-]{0,95}", bundle_id):
        raise BundleError("bundle_id contains unsupported characters")
    files = {}
    for name in DATA_FILES:
        path = _required_file(root, name)
        files[name] = {"bytes": path.stat().st_size, "sha256": _sha256(path)}
    manifest = {
        "schema_version": 1,
        "bundle_id": bundle_id,
        "created_at": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "files": files,
    }
    target = root / MANIFEST_NAME
    temporary = root / f".{MANIFEST_NAME}.tmp"
    temporary.write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    os.replace(temporary, target)
    return manifest


def validate_bundle(root: Path | str) -> dict:
    root = Path(root)
    manifest_path = _required_file(root, MANIFEST_NAME)
    try:
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, json.JSONDecodeError) as exc:
        raise BundleError("map manifest is not valid JSON-compatible YAML") from exc
    if manifest.get("schema_version") != 1:
        raise BundleError("unsupported map manifest schema_version")
    if not isinstance(manifest.get("bundle_id"), str):
        raise BundleError("map manifest is missing bundle_id")
    records = manifest.get("files")
    if not isinstance(records, dict) or set(records) != set(DATA_FILES):
        raise BundleError("map manifest must list exactly the canonical files")

    for name in DATA_FILES:
        path = _required_file(root, name)
        record = records.get(name)
        if not isinstance(record, dict):
            raise BundleError(f"invalid manifest record for {name}")
        if record.get("bytes") != path.stat().st_size:
            raise BundleError(f"size mismatch for {name}")
        if record.get("sha256") != _sha256(path):
            raise BundleError(f"SHA-256 mismatch for {name}")

    yaml_text = (root / "MID360_map.yaml").read_text(encoding="utf-8")
    match = re.search(r"(?m)^\s*image\s*:\s*(.+?)\s*$", yaml_text)
    if match is None:
        raise BundleError("MID360_map.yaml is missing image")
    image = match.group(1).strip().strip("\"'")
    if Path(image).name != "MID360_map.pgm":
        raise BundleError("MID360_map.yaml must reference MID360_map.pgm")
    return manifest


def _archive_active(active: Path, archive_root: Path, manifest: dict) -> None:
    if not any((active / name).exists() for name in ALL_FILES):
        return
    validate_bundle(active)
    target = archive_root / manifest["bundle_id"]
    if target.exists():
        raise BundleError(f"archive already exists: {target}")
    archive_root.mkdir(parents=True, exist_ok=True)
    temporary = archive_root / f".{target.name}.tmp-{os.getpid()}"
    temporary.mkdir()
    try:
        for name in ALL_FILES:
            shutil.copy2(active / name, temporary / name)
        validate_bundle(temporary)
        os.replace(temporary, target)
    except Exception:
        shutil.rmtree(temporary, ignore_errors=True)
        raise


def promote_bundle(
    staging: Path | str,
    active: Path | str,
    archive_root: Path | str,
) -> dict:
    staging = Path(staging)
    active = Path(active)
    archive_root = Path(archive_root)
    incoming_manifest = validate_bundle(staging)
    active.mkdir(parents=True, exist_ok=True)

    current = None
    if any((active / name).exists() for name in ALL_FILES):
        current = validate_bundle(active)
        _archive_active(active, archive_root, current)

    incoming_dir = Path(
        tempfile.mkdtemp(prefix=".map-incoming-", dir=str(active))
    )
    try:
        for name in ALL_FILES:
            shutil.copy2(staging / name, incoming_dir / name)
        validate_bundle(incoming_dir)
        # The manifest is the commit marker: readers validate it after the
        # three payload replacements and therefore never accept a mixed set.
        for name in DATA_FILES:
            os.replace(incoming_dir / name, active / name)
        os.replace(incoming_dir / MANIFEST_NAME, active / MANIFEST_NAME)
        return validate_bundle(active)
    except Exception as exc:
        if current is not None:
            archived = archive_root / current["bundle_id"]
            for name in DATA_FILES:
                if (archived / name).is_file():
                    shutil.copy2(archived / name, active / name)
            shutil.copy2(archived / MANIFEST_NAME, active / MANIFEST_NAME)
        else:
            for name in ALL_FILES:
                try:
                    (active / name).unlink()
                except FileNotFoundError:
                    pass
        if isinstance(exc, BundleError):
            raise
        raise BundleError(f"map promotion failed: {exc}") from exc
    finally:
        shutil.rmtree(incoming_dir, ignore_errors=True)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="command", required=True)
    validate_parser = subparsers.add_parser("validate")
    validate_parser.add_argument("root", type=Path)
    manifest_parser = subparsers.add_parser("create-manifest")
    manifest_parser.add_argument("root", type=Path)
    manifest_parser.add_argument("--bundle-id", required=True)
    promote_parser = subparsers.add_parser("promote")
    promote_parser.add_argument("staging", type=Path)
    promote_parser.add_argument("active", type=Path)
    promote_parser.add_argument("--archive", type=Path, required=True)
    validate_3d_parser = subparsers.add_parser("validate-3d")
    validate_3d_parser.add_argument("root", type=Path)
    manifest_3d_parser = subparsers.add_parser("create-3d-manifest")
    manifest_3d_parser.add_argument("root", type=Path)
    manifest_3d_parser.add_argument("--bundle-id", required=True)
    promote_3d_parser = subparsers.add_parser("promote-3d")
    promote_3d_parser.add_argument("staging", type=Path)
    promote_3d_parser.add_argument("maps_root", type=Path)
    active_3d_parser = subparsers.add_parser("validate-active-3d")
    active_3d_parser.add_argument("maps_root", type=Path)
    args = parser.parse_args(argv)
    try:
        if args.command == "validate":
            result = validate_bundle(args.root)
        elif args.command == "create-manifest":
            result = create_manifest(args.root, bundle_id=args.bundle_id)
        elif args.command == "promote":
            result = promote_bundle(args.staging, args.active, args.archive)
        elif args.command == "validate-3d":
            result = validate_3d_bundle(args.root)
        elif args.command == "create-3d-manifest":
            result = create_3d_manifest(args.root, bundle_id=args.bundle_id)
        elif args.command == "promote-3d":
            result = promote_3d(args.staging, args.maps_root)
        else:
            result = validate_active_3d(args.maps_root)
    except BundleError as exc:
        print(f"map bundle error: {exc}", file=sys.stderr)
        return 2
    print(json.dumps(result, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
