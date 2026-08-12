import hashlib
from pathlib import Path
import re


ROOT = Path(__file__).resolve().parents[2]
PCT_COMMIT = "35cd73fd82bcd51bc538429294af7646b2a09815"
SCAN_COMMIT = "103bce48bd9de783511d20e286c5e6299b79e47a"


def test_pinned_pct_scan_sources_and_foxy_patches_are_present():
    lock = (ROOT / "manifests/go2_3d_nav_versions.lock").read_text(
        encoding="utf-8"
    )
    repos = (ROOT / "manifests/go2_3d_nav_foxy.repos").read_text(
        encoding="utf-8"
    )

    assert PCT_COMMIT in lock and PCT_COMMIT in repos
    assert SCAN_COMMIT in lock and SCAN_COMMIT in repos
    assert "jetson_cuda: 11.4.19" in lock
    assert 'upstream_minimum_cuda: "11.7"' in lock
    assert "existing_copy_has_local_changes: true" in lock

    patch_dir = ROOT / "compat/foxy/scan_planner"
    patches = sorted(patch_dir.glob("*.patch"))
    assert [path.name for path in patches] == [
        "0001-foxy-api.patch",
        "0002-foxy-plan-env-callbacks.patch",
        "0003-export-pcl-dependency.patch",
        "0004-production-freeze-gate.patch",
    ]
    for patch in patches:
        digest = hashlib.sha256(patch.read_bytes()).hexdigest()
        assert re.search(
            rf"path: compat/foxy/scan_planner/{re.escape(patch.name)}\s+"
            rf"sha256: {digest}",
            lock,
        )


def test_imported_pct_and_scan_regression_assets_are_complete():
    required = {
        "docs/third_party/go2-3d-navigation.md",
        "scripts/3d_nav/feasibility_provenance.py",
        "scripts/3d_nav/build_foxy_feasibility.sh",
        "scripts/3d_nav/pct_offline_driver.py",
        "scripts/3d_nav/publish_test_initial_path.py",
        "scripts/3d_nav/run_pct_offline.sh",
        "scripts/3d_nav/validate_pct_route.py",
        "src/Go2_navigation/go2_3d_nav_bringup/CMakeLists.txt",
        "src/Go2_navigation/go2_3d_nav_bringup/package.xml",
        "src/Go2_navigation/go2_3d_nav_bringup/README.md",
        "src/Go2_navigation/go2_3d_nav_bringup/launch/scan_shadow.launch.py",
        "src/Go2_navigation/go2_3d_nav_bringup/config/scan_shadow.yaml",
        "src/Go2_navigation/go2_3d_nav_bringup/test/test_scan_shadow_contract.py",
        "test/test_pct_offline_contract.py",
    }

    assert not [path for path in sorted(required) if not (ROOT / path).is_file()]


def test_feasibility_build_is_staging_only_and_never_launches_motion():
    script = (ROOT / "scripts/3d_nav/build_foxy_feasibility.sh").read_text(
        encoding="utf-8"
    )

    assert "/home/nvidia/Go2_Nav_ws_staging/3d-nav-feasibility-" in script
    assert "artifacts/3d_nav_feasibility/build" in script
    assert "--install-base" in script
    for forbidden in (
        "/cmd_vel",
        "/lowcmd",
        "/api/sport/request",
        "systemctl",
        "ros2 launch",
        "ros2 topic pub",
    ):
        assert forbidden not in script


def test_feasibility_provenance_declares_a_complete_local_closure():
    import importlib.util

    path = ROOT / "scripts/3d_nav/feasibility_provenance.py"
    spec = importlib.util.spec_from_file_location("feasibility_provenance", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    assert not [
        relative for relative in module.CRITICAL_FILES if not (ROOT / relative).is_file()
    ]
    assert set(module.critical_snapshot(ROOT)) == set(module.CRITICAL_FILES)
