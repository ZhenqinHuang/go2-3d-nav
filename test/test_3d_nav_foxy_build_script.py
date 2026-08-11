from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts/3d_nav/build_foxy_feasibility.sh"
PATCH = ROOT / "compat/foxy/scan_planner/0001-foxy-api.patch"
PLAN_ENV_PATCH = ROOT / "compat/foxy/scan_planner/0002-foxy-plan-env-callbacks.patch"
PCL_EXPORT_PATCH = ROOT / "compat/foxy/scan_planner/0003-export-pcl-dependency.patch"
PATCH_NOTES = ROOT / "compat/foxy/scan_planner/README.md"


def test_build_script_is_staging_scoped_and_reproducible():
    text = SCRIPT.read_text(encoding="utf-8")

    required = (
        "set -euo pipefail",
        "export PYTHONDONTWRITEBYTECODE=1",
        "source /opt/ros/foxy/setup.bash",
        "src/vendor/scan_planner",
        "0002-foxy-plan-env-callbacks.patch",
        "0003-export-pcl-dependency.patch",
        "git apply --check",
        "git apply --reverse --check",
        "--ignore-space-change",
        'cmake -S "${KISS_REPO}/cpp/kiss_matcher"',
        '-DUSE_SYSTEM_TBB=ON',
        '-DUSE_SYSTEM_ROBIN=OFF',
        '-DCMAKE_FIND_USE_PACKAGE_REGISTRY=OFF',
        '-DCMAKE_EXPORT_NO_PACKAGE_REGISTRY=ON',
        '-DBUILD_TESTS=OFF',
        "--packages-up-to scan_planner small_gicp",
        "--symlink-install",
        "artifacts/3d_nav_feasibility/build",
    )
    for value in required:
        assert value in text

    forbidden = (
        "apt upgrade",
        "apt-get upgrade",
        "sudo ",
        "rm -rf",
        "/home/nvidia/Go2_Nav_ws/build",
        "/home/nvidia/Go2_Nav_ws/install",
        "/home/nvidia/Go2_Nav_ws/log",
        "--packages-up-to scan_planner kiss_matcher_ros",
    )
    for value in forbidden:
        assert value not in text

    assert "set +u\nsource /opt/ros/foxy/setup.bash\nset -u" in text


def test_successful_build_generates_bound_manifest_in_actual_nested_install():
    text = SCRIPT.read_text(encoding="utf-8")
    for value in (
        "--source-provenance",
        'INSTALL_ROOT="${RUN_ROOT}/install"',
        "go2_3d_nav_bringup",
        "build-environment.txt",
        "feasibility_provenance.py",
        "validate-source",
        '"${RUN_ROOT}/build_manifest.json"',
        '"${INSTALL_ROOT}/setup.bash"',
        "--build-command",
        "mktemp -d",
        ".build.lock",
        "feasibility_provenance.py\" extract",
        "BUILD_SOURCE_ROOT",
        '--base-paths "${BUILD_SOURCE_ROOT}/src"',
        "snapshot-patched",
        "--patched-source-root",
        "--build-root",
        "LOCK_INODE",
        "verify_private_layout",
    ):
        assert value in text
    assert text.count('--base-paths "${BUILD_SOURCE_ROOT}/src"') == 2
    assert 'WORKSPACE_ROOT}/install/setup.bash' not in text
    assert 'mkdir -p "${RUN_ROOT}"' not in text
    assert text.index(".build.lock") < text.index("git apply --check")


def test_builder_consumes_exported_vendor_trees_without_git_metadata():
    text = SCRIPT.read_text(encoding="utf-8")
    assert 'test -d "${SCAN_REPO}/.git"' not in text
    assert 'test -d "${KISS_REPO}/.git"' not in text
    assert 'git -C "${SCAN_REPO}" rev-parse' not in text
    assert 'git -C "${KISS_REPO}" rev-parse' not in text
    assert "103bce48bd9de783511d20e286c5e6299b79e47a" in text
    assert "669fe866b1c612daa3702292571c25dc1bc61c86" in text


def test_scan_patch_contains_only_known_foxy_api_compatibility_changes():
    text = PATCH.read_text(encoding="utf-8")

    assert "tf2_geometry_msgs/tf2_geometry_msgs.hpp" in text
    assert "tf2_geometry_msgs/tf2_geometry_msgs.h" in text
    assert "tf2/utils.hpp" in text
    assert "tf2/utils.h" in text
    assert "ConstSharedPtr &msg" in text
    assert "SharedPtr msg" in text
    assert "/cmd_vel" not in text
    assert "initial_path" not in text


def test_patch_notes_define_source_commit_and_removal_condition():
    text = PATCH_NOTES.read_text(encoding="utf-8")

    assert "103bce48bd9de783511d20e286c5e6299b79e47a" in text
    assert "ROS 2 Foxy" in text
    assert "remove" in text.lower()
    assert "tf2_geometry_msgs.hpp" in text
    assert "SharedPtr" in text


def test_plan_env_patch_only_passes_subscription_messages_by_value():
    text = PLAN_ENV_PATCH.read_text(encoding="utf-8")
    removed = [line for line in text.splitlines() if line.startswith("-") and not line.startswith("---")]
    added = [line for line in text.splitlines() if line.startswith("+") and not line.startswith("+++")]

    assert sum("ConstSharedPtr" in line and "&" in line for line in removed) == 10
    assert sum("ConstSharedPtr" in line and "&" not in line for line in added) == 10
    assert "create_subscription" not in text
    assert "/cmd_vel" not in text


def test_pcl_export_patch_only_exports_the_existing_dependency():
    text = PCL_EXPORT_PATCH.read_text(encoding="utf-8")
    removed = [line for line in text.splitlines() if line.startswith("-") and not line.startswith("---")]
    added = [line for line in text.splitlines() if line.startswith("+") and not line.startswith("+++")]

    assert removed == ["-  cv_bridge Eigen3 geometry_msgs message_filters nav_msgs pcl_conversions"]
    assert added == ["+  cv_bridge Eigen3 geometry_msgs message_filters nav_msgs PCL pcl_conversions"]
