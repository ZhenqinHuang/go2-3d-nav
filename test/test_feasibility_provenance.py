import hashlib
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import tarfile
from types import SimpleNamespace
import pytest


ROOT = Path(__file__).resolve().parents[1]
HELPER = ROOT / "scripts/3d_nav/feasibility_provenance.py"
EXPORT = ROOT / "scripts/3d_nav/export_feasibility_source.sh"
PINNED = {
    "kiss_matcher": "669fe866b1c612daa3702292571c25dc1bc61c86",
    "small_gicp": "8a2d3734f699c042db74ae61d295b0b928163526",
    "scan_planner": "103bce48bd9de783511d20e286c5e6299b79e47a",
}
CRITICAL = (
    "scripts/3d_nav/run_shadow_benchmark.sh",
    "scripts/3d_nav/summarize_shadow_benchmark.py",
    "scripts/3d_nav/validate_feasibility_bag.py",
    "scripts/3d_nav/publish_test_initial_path.py",
    "scripts/3d_nav/build_foxy_feasibility.sh",
    "scripts/3d_nav/export_feasibility_source.sh",
    "scripts/3d_nav/feasibility_provenance.py",
    "config/3d_nav/feasibility_topics.yaml",
    "manifests/go2_3d_nav_versions.lock",
    "src/Go2_navigation/go2_3d_nav_bringup/launch/scan_shadow.launch.py",
    "src/Go2_navigation/go2_3d_nav_bringup/config/scan_shadow.yaml",
    "compat/foxy/scan_planner/0001-foxy-api.patch",
    "compat/foxy/scan_planner/0002-foxy-plan-env-callbacks.patch",
    "compat/foxy/scan_planner/0003-export-pcl-dependency.patch",
    "scripts/3d_nav/build_fastlio_capture_staging.sh",
    "compat/foxy/fast_lio/0001-foxy-trigger-request.patch",
    "compat/foxy/fast_lio/0002-capture-no-write.patch",
    "compat/foxy/livox_ros_driver2/0001-mid360s-network.patch",
    "scripts/3d_nav/build_rosbag2_capture_staging.sh",
    "compat/foxy/rosbag2/0001-wait-for-publisher-qos.patch",
)


def run_helper(*args):
    return subprocess.run(
        [sys.executable, str(HELPER), *map(str, args)],
        capture_output=True,
        text=True,
        check=False,
    )


def make_source(tmp_path):
    root = tmp_path / "source"
    for index, relative in enumerate(CRITICAL):
        path = root / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(f"critical-{index}\n", encoding="utf-8")
    vendor_input = root / "src/vendor/scan_planner/src/planner.cpp"
    vendor_input.parent.mkdir(parents=True, exist_ok=True)
    vendor_input.write_text("int planner_input = 1;\n", encoding="utf-8")
    vendor_link = root / "src/vendor/scan_planner/include/planner-link.cpp"
    vendor_link.parent.mkdir(parents=True, exist_ok=True)
    try:
        vendor_link.symlink_to(Path("../src/planner.cpp"))
    except OSError:
        pytest.skip("symlink creation is required for provenance closure tests")
    archive = tmp_path / "source.tar"
    with tarfile.open(archive, "w") as stream:
        for path in sorted(item for item in root.rglob("*") if item.is_file() or item.is_symlink()):
            stream.add(path, arcname=f"stage/{path.relative_to(root).as_posix()}", recursive=False)
    sidecar = tmp_path / "source-provenance.json"
    command = [
        "source", "--source-root", root, "--archive", archive,
        "--archive-prefix", "stage", "--workspace-commit", "1" * 40,
        "--output", sidecar,
    ]
    for name, commit in PINNED.items():
        command.extend(("--dependency", f"{name}={commit}"))
    completed = run_helper(*command)
    assert completed.returncode == 0, completed.stderr
    return root, archive, sidecar


def test_source_sidecar_executes_and_revalidates_archive_and_critical_files(tmp_path):
    root, archive, sidecar = make_source(tmp_path)
    value = json.loads(sidecar.read_text(encoding="utf-8"))
    assert value["schema_version"] == 2
    assert value["source_archive"]["path"] == str(archive.resolve())
    assert value["source_archive"]["sha256"] == hashlib.sha256(archive.read_bytes()).hexdigest()
    assert set(value["files"]) == set(CRITICAL)
    assert value["dependencies"] == PINNED
    assert value["archive_members"]
    assert any(
        item["path"] == "src/vendor/scan_planner/src/planner.cpp"
        for item in value["archive_members"]
    )
    assert any(item["type"] == "symlink" for item in value["archive_members"])
    assert len(value["archive_tree_sha256"]) == 64

    valid = run_helper(
        "validate-source", "--source-root", root,
        "--source-provenance", sidecar,
    )
    assert valid.returncode == 0, valid.stderr

    (root / "scripts/3d_nav/validate_feasibility_bag.py").write_text(
        "tampered\n", encoding="utf-8"
    )
    invalid = run_helper(
        "validate-source", "--source-root", root,
        "--source-provenance", sidecar,
    )
    assert invalid.returncode != 0


def test_source_closure_rejects_added_or_modified_vendor_build_input(tmp_path):
    root, _, sidecar = make_source(tmp_path)
    added = root / "src/vendor/scan_planner/src/injected.cpp"
    added.write_text("injected\n", encoding="utf-8")
    assert run_helper(
        "validate-source", "--source-root", root, "--source-provenance", sidecar,
    ).returncode != 0
    added.unlink()
    (root / "src/vendor/scan_planner/src/planner.cpp").write_text(
        "tampered\n", encoding="utf-8"
    )
    assert run_helper(
        "validate-source", "--source-root", root, "--source-provenance", sidecar,
    ).returncode != 0


def test_archive_is_safely_extracted_to_a_new_private_tree(tmp_path):
    _, _, sidecar = make_source(tmp_path)
    output_parent = tmp_path / "private"
    output_parent.mkdir()
    completed = run_helper(
        "extract", "--source-provenance", sidecar, "--output-parent", output_parent,
    )
    assert completed.returncode == 0, completed.stderr
    extracted = Path(completed.stdout.strip())
    assert output_parent.resolve() in extracted.parents
    assert extracted.parent.name.startswith(".source.")
    assert run_helper(
        "validate-source", "--source-root", extracted,
        "--source-provenance", sidecar,
    ).returncode == 0


def test_extract_validates_and_reads_archive_through_one_open_stream(tmp_path, monkeypatch):
    _, _, sidecar = make_source(tmp_path)
    output_parent = tmp_path / "private"
    output_parent.mkdir()
    spec = importlib.util.spec_from_file_location("feasibility_provenance", HELPER)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    real_open = module.tarfile.open
    calls = []

    def watched_open(*args, **kwargs):
        calls.append((args, kwargs))
        return real_open(*args, **kwargs)

    monkeypatch.setattr(module.tarfile, "open", watched_open)
    module.command_extract(SimpleNamespace(
        source_provenance=str(sidecar), output_parent=str(output_parent),
    ))
    assert len(calls) == 1
    assert not calls[0][0]
    assert calls[0][1].get("fileobj") is not None


def test_source_sidecar_rejects_archive_replacement(tmp_path):
    root, archive, sidecar = make_source(tmp_path)
    archive.write_bytes(archive.read_bytes() + b"tamper")
    completed = run_helper(
        "validate-source", "--source-root", root,
        "--source-provenance", sidecar,
    )
    assert completed.returncode != 0


def test_build_manifest_and_shadow_preflight_execute_against_nested_install(tmp_path):
    root, _, sidecar = make_source(tmp_path)
    build_root = root / "artifacts/3d_nav_feasibility/build/run-1"
    private_parent = build_root / "source"
    private_parent.mkdir(parents=True)
    extracted = run_helper(
        "extract", "--source-provenance", sidecar, "--output-parent", private_parent,
    )
    assert extracted.returncode == 0, extracted.stderr
    patched_source = Path(extracted.stdout.strip())
    patched_marker = patched_source / "src/vendor/scan_planner/patched.txt"
    patched_marker.write_text("patched\n", encoding="utf-8")
    snapshot = build_root / "patched-source-before.json"
    snapped = run_helper(
        "snapshot-patched", "--patched-source-root", patched_source,
        "--output", snapshot,
    )
    assert snapped.returncode == 0, snapped.stderr
    install = build_root / "install"
    source_launch = patched_source / "src/Go2_navigation/go2_3d_nav_bringup/launch/scan_shadow.launch.py"
    source_config = patched_source / "src/Go2_navigation/go2_3d_nav_bringup/config/scan_shadow.yaml"
    install_launch = install / "go2_3d_nav_bringup/share/go2_3d_nav_bringup/launch/scan_shadow.launch.py"
    install_config = install / "go2_3d_nav_bringup/share/go2_3d_nav_bringup/config/scan_shadow.yaml"
    install_share = install / "go2_3d_nav_bringup/share/go2_3d_nav_bringup"
    install_share.mkdir(parents=True)
    install_launch.parent.symlink_to(source_launch.parent, target_is_directory=True)
    install_config.parent.symlink_to(source_config.parent, target_is_directory=True)
    scan_binary = install / "scan_planner/lib/scan_planner/scan_planner_node"
    scan_binary.parent.mkdir(parents=True)
    scan_binary.write_text("binary\n", encoding="utf-8")
    generated = build_root / "build/scan_planner/libgenerated.so"
    generated.parent.mkdir(parents=True)
    generated.write_text("generated\n", encoding="utf-8")
    generated_link = install / "scan_planner/lib/libgenerated.so"
    generated_link.symlink_to(generated)
    symlink = install / "scan_planner/share/source-launch-link"
    symlink.parent.mkdir(parents=True)
    try:
        symlink.symlink_to(source_launch)
    except OSError:
        pass  # Windows may not grant symlink creation; Jetson exercises this path.
    foxy = tmp_path / "opt/ros/foxy"
    foxy_hook = foxy / "share/ament_index/resource_index/packages/rclpy"
    foxy_hook.parent.mkdir(parents=True)
    foxy_hook.write_text("foxy-hook\n", encoding="utf-8")
    install_hook = install / "scan_planner/share/foxy-hook"
    install_hook.symlink_to(foxy_hook)
    environment = build_root / "build-environment.txt"
    environment.write_text("ROS_DISTRO=foxy\n", encoding="utf-8")
    build_command = build_root / "build-command.txt"
    build_command.write_text(
        "colcon build --install-base <run>/install\n", encoding="utf-8"
    )
    manifest = install.parent / "build_manifest.json"

    built = run_helper(
        "build", "--source-root", root, "--source-provenance", sidecar,
        "--patched-source-root", patched_source, "--build-root", build_root,
        "--patched-source-before", snapshot,
        "--install-prefix", install, "--build-environment", environment,
        "--build-command-file", build_command,
        "--foxy-prefix", foxy,
        "--output", manifest,
    )
    assert built.returncode == 0, built.stderr
    observed = run_helper(
        "preflight", "--source-root", root, "--source-provenance", sidecar,
        "--install-prefix", install, "--build-manifest", manifest,
        "--foxy-prefix", foxy,
    )
    assert observed.returncode == 0, observed.stderr
    provenance = json.loads(observed.stdout)
    assert provenance["scan_install_prefix"] == str(install.resolve())
    assert provenance["scan_source_commit"] == PINNED["scan_planner"]
    assert provenance["bag_validator_sha256"] == hashlib.sha256(
        (root / "scripts/3d_nav/validate_feasibility_bag.py").read_bytes()
    ).hexdigest()
    build_value = json.loads(manifest.read_text(encoding="utf-8"))
    closure = build_value["install_closure"]
    assert {item["role"] for item in closure} >= {"patched_source", "build", "foxy"}
    assert build_value["roots"] == {
        "patched_source": str(patched_source.resolve()),
        "build": str(build_root.resolve()),
        "install": str(install.resolve()),
        "foxy": str(foxy.resolve()),
    }
    assert all(set(item) == {
        "logical_path", "resolved_path", "role", "type", "size", "sha256"
    } for item in closure)

    original_manifest = manifest.read_text(encoding="utf-8")
    for label, filename in (
        ("command", "fake-command.txt"),
        ("environment", "fake-environment.txt"),
    ):
        fake = tmp_path / filename
        fake.write_text(f"fake {label}\n", encoding="utf-8")
        rebound = json.loads(original_manifest)
        rebound["build"][label] = {
            "file": str(fake.resolve()),
            "sha256": hashlib.sha256(fake.read_bytes()).hexdigest(),
        }
        manifest.write_text(json.dumps(rebound) + "\n", encoding="utf-8")
        escaped_evidence = run_helper(
            "preflight", "--source-root", root, "--source-provenance", sidecar,
            "--install-prefix", install, "--build-manifest", manifest,
            "--foxy-prefix", foxy,
        )
        assert escaped_evidence.returncode != 0
    manifest.write_text(original_manifest, encoding="utf-8")

    outside_manifest = tmp_path / "build_manifest.json"
    outside_manifest.write_text(original_manifest, encoding="utf-8")
    escaped_manifest = run_helper(
        "preflight", "--source-root", root, "--source-provenance", sidecar,
        "--install-prefix", install, "--build-manifest", outside_manifest,
        "--foxy-prefix", foxy,
    )
    assert escaped_manifest.returncode != 0

    install_config.write_text("tampered\n", encoding="utf-8")
    rejected = run_helper(
        "preflight", "--source-root", root, "--source-provenance", sidecar,
        "--install-prefix", install, "--build-manifest", manifest,
        "--foxy-prefix", foxy,
    )
    assert rejected.returncode != 0

    source_config.write_text("critical-10\n", encoding="utf-8")
    patched_marker.write_text("changed after build\n", encoding="utf-8")
    rejected_source = run_helper(
        "preflight", "--source-root", root, "--source-provenance", sidecar,
        "--install-prefix", install, "--build-manifest", manifest,
        "--foxy-prefix", foxy,
    )
    assert rejected_source.returncode != 0

    patched_marker.write_text("patched\n", encoding="utf-8")
    outside = tmp_path / "outside.so"
    outside.write_text("outside\n", encoding="utf-8")
    (install / "scan_planner/lib/outside.so").symlink_to(outside)
    rejected_escape = run_helper(
        "preflight", "--source-root", root, "--source-provenance", sidecar,
        "--install-prefix", install, "--build-manifest", manifest,
        "--foxy-prefix", foxy,
    )
    assert rejected_escape.returncode != 0


def test_source_export_shell_atomically_promotes_one_private_bundle_directory():
    text = EXPORT.read_text(encoding="utf-8")
    for value in (
        "set -euo pipefail", " archive --format=tar", "tar --concatenate",
        "feasibility_provenance.py", "--dependency", "mv -T --no-clobber",
        ".bundle.", "source-provenance.json", "--recorded-archive",
        '"$SOURCE_ROOT/src/vendor/$dependency"', "kiss_matcher", "small_gicp", "scan_planner",
        "status --porcelain --untracked-files=all", "rev-parse --is-inside-work-tree",
        ":(exclude)src/vendor/**",
    ):
        assert value in text
    assert '-d "$SOURCE_ROOT/.git"' not in text
    assert 'tar -C "${SOURCE_ROOT}"' not in text
    assert 'archive="$OUTPUT_DIR/$NAME.tar"' not in text
