import hashlib
import importlib.util
import errno
import json
import os
from pathlib import Path

import pytest


ROOT = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location(
    "map_bundle", ROOT / "scripts" / "map_bundle.py"
)
map_bundle = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
SPEC.loader.exec_module(map_bundle)


def test_canonical_map_yaml_has_platform_stable_bytes():
    yaml_bytes = (ROOT / "maps/MID360_map.yaml").read_bytes()
    attributes = (ROOT / ".gitattributes").read_text(encoding="utf-8")

    assert b"\r\n" not in yaml_bytes
    assert "maps/MID360_map.yaml text eol=lf" in attributes


def write_bundle(root: Path, bundle_id: str = "test-map") -> None:
    root.mkdir(parents=True, exist_ok=True)
    (root / "MID360.pcd").write_bytes(b"pcd-data")
    (root / "MID360_map.pgm").write_bytes(b"P5\n1 1\n255\n\0")
    (root / "MID360_map.yaml").write_text(
        "image: MID360_map.pgm\nresolution: 0.05\n"
        "origin: [0.0, 0.0, 0.0]\nnegate: 0\n"
        "occupied_thresh: 0.65\nfree_thresh: 0.196\n",
        encoding="utf-8",
    )
    map_bundle.create_manifest(root, bundle_id=bundle_id)


THREE_D_PAYLOADS = {
    "MID360.pcd": b"pcd-data-3d",
    "tomogram.pickle": b"tomogram-data",
    "tomogram_metadata.json": b'{"shape":[5,2,3,4],"resolution":0.2,"center":[0,0],"map_dim":[3,4],"n_layers":2,"slice_h0":0.2,"slice_dh":0.2,"frame_id":"map","scene":"Building","runtime":{"python":"3.10","numpy":"1","open3d":"1","cupy":"1","cuda_runtime":"11040"},"pct_commit":"35cd73fd82bcd51bc538429294af7646b2a09815","pcd_sha256":"8b7df2564a533aaaffb6c56105e23ca082683365966d257ee02eb361c23d0336","native_manifest_sha256":"dc5e4220e2642e6e714b6edc155d5441d63b98477fd188263b06856f1f76890f"}\n',
    "pct_native_manifest.json": b'{"pct_commit":"35cd73fd82bcd51bc538429294af7646b2a09815","artifacts":[{"resolved_path":"/pct/lib.so","size":1,"sha256":"cccccccccccccccccccccccccccccccccccccccccccccccccccccccccccccccc"}]}\n',
    "global_preview.json": b'{"frame_id":"map","points":[[0,0,0]]}\n',
    "generation.log": b"PCT build completed\n",
}


def write_3d_bundle(root: Path, bundle_id: str = "site-20260812-001") -> dict:
    root.mkdir(parents=True, exist_ok=True)
    for name, content in THREE_D_PAYLOADS.items():
        (root / name).write_bytes(content)
    return map_bundle.create_3d_manifest(root, bundle_id=bundle_id)


def test_complete_bundle_validates_and_records_sha256(tmp_path):
    write_bundle(tmp_path)

    manifest = map_bundle.validate_bundle(tmp_path)

    assert manifest["schema_version"] == 1
    assert manifest["bundle_id"] == "test-map"
    expected = hashlib.sha256((tmp_path / "MID360.pcd").read_bytes()).hexdigest()
    assert manifest["files"]["MID360.pcd"]["sha256"] == expected


def test_sha256_mismatch_is_rejected(tmp_path):
    write_bundle(tmp_path)
    (tmp_path / "MID360.pcd").write_bytes(b"pcd-datx")

    with pytest.raises(map_bundle.BundleError, match="SHA-256"):
        map_bundle.validate_bundle(tmp_path)


def test_yaml_must_reference_the_canonical_pgm(tmp_path):
    write_bundle(tmp_path)
    (tmp_path / "MID360_map.yaml").write_text(
        "image: other.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    map_bundle.create_manifest(tmp_path, bundle_id="bad-image")

    with pytest.raises(map_bundle.BundleError, match="MID360_map.pgm"):
        map_bundle.validate_bundle(tmp_path)


def test_incomplete_staging_never_changes_active_bundle(tmp_path):
    active = tmp_path / "maps"
    staging = tmp_path / "staging"
    archive = tmp_path / "archive"
    write_bundle(active, "active-v1")
    before = (active / "MID360.pcd").read_bytes()
    staging.mkdir()
    (staging / "MID360.pcd").write_bytes(b"partial")

    with pytest.raises(map_bundle.BundleError):
        map_bundle.promote_bundle(staging, active, archive)

    assert (active / "MID360.pcd").read_bytes() == before
    assert map_bundle.validate_bundle(active)["bundle_id"] == "active-v1"


def test_promotion_archives_previous_complete_bundle(tmp_path):
    active = tmp_path / "maps"
    staging = tmp_path / "staging"
    archive = tmp_path / "archive"
    write_bundle(active, "active-v1")
    write_bundle(staging, "active-v2")

    promoted = map_bundle.promote_bundle(staging, active, archive)

    assert promoted["bundle_id"] == "active-v2"
    archived = archive / "active-v1"
    assert map_bundle.validate_bundle(archived)["bundle_id"] == "active-v1"
    assert map_bundle.validate_bundle(active)["bundle_id"] == "active-v2"
    assert json.loads((active / "map_manifest.yaml").read_text())["bundle_id"] == "active-v2"


def test_localization_and_nav2_defaults_use_only_the_canonical_active_pair():
    localization = (
        ROOT
        / "src/Go2_localization/fast_lio_localization_ros2/launch/localize_go2.launch.py"
    ).read_text(encoding="utf-8")
    nav2 = (ROOT / "src/Go2_nav2/launch/nav2_bringup.launch.py").read_text(
        encoding="utf-8"
    )

    assert "/home/nvidia/Go2_Nav_ws/maps/MID360.pcd" in localization
    assert "/home/nvidia/Go2_Nav_ws/maps/MID360_map.yaml" in nav2
    assert "MID360_web_" not in localization + nav2


def test_3d_manifest_and_atomic_active_pointer(tmp_path):
    staging = tmp_path / "staging"
    maps_root = tmp_path / "maps"

    manifest = write_3d_bundle(staging)
    active = map_bundle.promote_3d(staging, maps_root)

    assert manifest["schema_version"] == 2
    assert set(manifest["files"]) == set(map_bundle.REQUIRED_3D_FILES)
    assert active["active_bundle"] == "site-20260812-001"
    assert active["bundle_manifest_sha256"] == hashlib.sha256(
        (maps_root / "bundles/site-20260812-001/bundle_manifest.json").read_bytes()
    ).hexdigest()
    assert map_bundle.validate_active_3d(maps_root) == active


@pytest.mark.parametrize("failure", ["missing", "empty"])
def test_3d_manifest_rejects_missing_or_empty_payload(tmp_path, failure):
    root = tmp_path / "staging"
    root.mkdir()
    for name, content in THREE_D_PAYLOADS.items():
        (root / name).write_bytes(content)
    target = root / "tomogram.pickle"
    if failure == "missing":
        target.unlink()
    else:
        target.write_bytes(b"")

    with pytest.raises(map_bundle.BundleError, match="tomogram.pickle"):
        map_bundle.create_3d_manifest(root, bundle_id="site-1")


def test_3d_bundle_rejects_hash_mismatch(tmp_path):
    write_3d_bundle(tmp_path)
    (tmp_path / "MID360.pcd").write_bytes(b"pcd-data-XX")

    with pytest.raises(map_bundle.BundleError, match="SHA-256"):
        map_bundle.validate_3d_bundle(tmp_path)


def test_3d_bundle_rejects_symlink_payload(tmp_path):
    root = tmp_path / "staging"
    root.mkdir()
    for name, content in THREE_D_PAYLOADS.items():
        (root / name).write_bytes(content)
    (root / "tomogram.pickle").unlink()
    external = tmp_path / "external.pickle"
    external.write_bytes(b"tomogram-data")
    try:
        (root / "tomogram.pickle").symlink_to(external)
    except OSError:
        pytest.skip("symlink creation is unavailable")

    with pytest.raises(map_bundle.BundleError, match="regular file"):
        map_bundle.create_3d_manifest(root, bundle_id="site-1")


@pytest.mark.parametrize("bundle_id", ["../escape", "site/escape", ".hidden"])
def test_3d_bundle_id_cannot_traverse_paths(tmp_path, bundle_id):
    root = tmp_path / "staging"
    root.mkdir()
    for name, content in THREE_D_PAYLOADS.items():
        (root / name).write_bytes(content)

    with pytest.raises(map_bundle.BundleError, match="bundle_id"):
        map_bundle.create_3d_manifest(root, bundle_id=bundle_id)


def test_3d_duplicate_bundle_id_preserves_active_pointer(tmp_path):
    maps_root = tmp_path / "maps"
    first = tmp_path / "first"
    duplicate = tmp_path / "duplicate"
    write_3d_bundle(first, "site-1")
    map_bundle.promote_3d(first, maps_root)
    before = (maps_root / "active.json").read_bytes()
    write_3d_bundle(duplicate, "site-1")

    with pytest.raises(map_bundle.BundleError, match="already exists"):
        map_bundle.promote_3d(duplicate, maps_root)

    assert (maps_root / "active.json").read_bytes() == before


def test_3d_cross_device_move_preserves_active_pointer(tmp_path, monkeypatch):
    maps_root = tmp_path / "maps"
    first = tmp_path / "first"
    second = tmp_path / "second"
    write_3d_bundle(first, "site-1")
    map_bundle.promote_3d(first, maps_root)
    before = (maps_root / "active.json").read_bytes()
    write_3d_bundle(second, "site-2")
    real_replace = os.replace

    def reject_staging_move(source, target):
        if Path(source) == second:
            raise OSError(errno.EXDEV, "cross-device link")
        return real_replace(source, target)

    monkeypatch.setattr(map_bundle.os, "replace", reject_staging_move)

    with pytest.raises(map_bundle.BundleError, match="cross-device"):
        map_bundle.promote_3d(second, maps_root)

    assert (maps_root / "active.json").read_bytes() == before
    assert map_bundle.validate_active_3d(maps_root)["active_bundle"] == "site-1"


def test_3d_promotion_has_exact_durability_order(tmp_path):
    staging = tmp_path / "staging"
    maps_root = tmp_path / "maps"
    write_3d_bundle(staging)
    events = []

    map_bundle.promote_3d(
        staging,
        maps_root,
        durability=lambda kind, path: events.append((kind, Path(path))),
    )

    expected = [
        ("file", staging / name)
        for name in (*map_bundle.REQUIRED_3D_FILES, map_bundle.THREE_D_MANIFEST_NAME)
    ]
    expected.extend(
        [
            ("directory", staging),
            ("directory", maps_root / "bundles"),
            ("file", events[-2][1]),
            ("directory", maps_root),
        ]
    )
    assert events == expected


@pytest.mark.parametrize(
    "failure_event",
    [
        ("file", "MID360.pcd"),
        ("directory", "staging"),
        ("directory", "bundles"),
        ("file", "active.json.tmp"),
    ],
)
def test_3d_failure_before_pointer_replace_keeps_old_active_bytes(
    tmp_path, failure_event
):
    maps_root = tmp_path / "maps"
    first = tmp_path / "first"
    staging = tmp_path / "staging"
    write_3d_bundle(first, "site-1")
    map_bundle.promote_3d(first, maps_root)
    before = (maps_root / "active.json").read_bytes()
    write_3d_bundle(staging, "site-2")

    def fail_at(kind, path):
        name = Path(path).name
        if failure_event == ("file", "active.json.tmp"):
            matched = kind == "file" and name.startswith(".active.json.")
        else:
            matched = (kind, name) == failure_event
        if matched:
            raise OSError("injected durability failure")

    with pytest.raises(map_bundle.BundleError, match="durability failure"):
        map_bundle.promote_3d(staging, maps_root, durability=fail_at)

    assert (maps_root / "active.json").read_bytes() == before
    assert map_bundle.validate_active_3d(maps_root)["active_bundle"] == "site-1"


def test_3d_startup_revalidation_accepts_new_pointer_or_fails_closed(tmp_path):
    maps_root = tmp_path / "maps"
    first = tmp_path / "first"
    second = tmp_path / "second"
    write_3d_bundle(first, "site-1")
    map_bundle.promote_3d(first, maps_root)
    write_3d_bundle(second, "site-2")

    def fail_after_pointer(kind, path):
        if kind == "directory" and Path(path) == maps_root:
            raise OSError("maps fsync failed")

    with pytest.raises(map_bundle.BundleError, match="maps fsync failed"):
        map_bundle.promote_3d(second, maps_root, durability=fail_after_pointer)

    assert map_bundle.validate_active_3d(maps_root)["active_bundle"] == "site-2"
    (maps_root / "bundles/site-2/tomogram.pickle").write_bytes(b"tomogram-xxxx")
    with pytest.raises(map_bundle.BundleError, match="SHA-256"):
        map_bundle.validate_active_3d(maps_root)
    assert json.loads((maps_root / "active.json").read_text(encoding="utf-8"))[
        "active_bundle"
    ] == "site-2"


def test_3d_startup_revalidation_rejects_symlink_maps_root(tmp_path):
    maps_root = tmp_path / "maps"
    staging = tmp_path / "staging"
    alias = tmp_path / "maps-alias"
    write_3d_bundle(staging)
    map_bundle.promote_3d(staging, maps_root)
    try:
        alias.symlink_to(maps_root, target_is_directory=True)
    except OSError:
        pytest.skip("directory symlink creation is unavailable")

    with pytest.raises(map_bundle.BundleError, match="regular directory"):
        map_bundle.validate_active_3d(alias)


def test_3d_promotion_does_not_delete_another_process_temporary_pointer(tmp_path):
    maps_root = tmp_path / "maps"
    first = tmp_path / "first"
    second = tmp_path / "second"
    write_3d_bundle(first, "site-1")
    map_bundle.promote_3d(first, maps_root)
    write_3d_bundle(second, "site-2")
    temporary = maps_root / "active.json.tmp"
    temporary.write_bytes(b"other-process")

    promoted = map_bundle.promote_3d(second, maps_root)

    assert temporary.read_bytes() == b"other-process"
    assert promoted["active_bundle"] == "site-2"


def test_3d_promotion_uses_unique_pointer_temporary_after_crash_debris(tmp_path):
    maps_root = tmp_path / "maps"
    staging = tmp_path / "staging"
    maps_root.mkdir()
    debris = maps_root / "active.json.tmp"
    debris.write_bytes(b"crash-debris")
    write_3d_bundle(staging)

    result = map_bundle.promote_3d(staging, maps_root)

    assert result["active_bundle"] == "site-20260812-001"
    assert debris.read_bytes() == b"crash-debris"


def test_3d_bundle_rejects_cross_hash_and_semantic_mismatch(tmp_path):
    root = tmp_path / "bundle"
    write_3d_bundle(root)
    metadata_path = root / "tomogram_metadata.json"
    metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
    metadata.update(
        {
            "frame_id": "odom",
            "pcd_sha256": "0" * 64,
            "native_manifest_sha256": "1" * 64,
        }
    )
    metadata_path.write_text(json.dumps(metadata), encoding="utf-8")
    map_bundle.create_3d_manifest(root, bundle_id="site-20260812-001")

    with pytest.raises(map_bundle.BundleError, match="frame_id|PCD|native"):
        map_bundle.validate_3d_bundle(root)


def test_3d_bundle_requires_pinned_runtime_and_nonempty_native_closure(tmp_path):
    root = tmp_path / "bundle"
    write_3d_bundle(root)
    native_path = root / "pct_native_manifest.json"
    native = json.loads(native_path.read_text(encoding="utf-8"))
    native["artifacts"] = []
    native_path.write_text(json.dumps(native), encoding="utf-8")
    metadata_path = root / "tomogram_metadata.json"
    metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
    metadata["runtime"].pop("cupy")
    metadata["native_manifest_sha256"] = hashlib.sha256(
        native_path.read_bytes()
    ).hexdigest()
    metadata_path.write_text(json.dumps(metadata), encoding="utf-8")
    map_bundle.create_3d_manifest(root, bundle_id="site-20260812-001")

    with pytest.raises(map_bundle.BundleError, match="runtime|closure"):
        map_bundle.validate_3d_bundle(root)
