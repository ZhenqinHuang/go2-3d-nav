from pathlib import Path
import re
import shutil
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts/3d_nav/build_fastlio_capture_staging.sh"
FOXY_PATCH = ROOT / "compat/foxy/fast_lio/0001-foxy-trigger-request.patch"
CAPTURE_PATCH = ROOT / "compat/foxy/fast_lio/0002-capture-no-write.patch"
NOTES = ROOT / "compat/foxy/fast_lio/README.md"
LIVOX_PATCH = ROOT / "compat/foxy/livox_ros_driver2/0001-mid360s-network.patch"
LIVOX_NOTES = ROOT / "compat/foxy/livox_ros_driver2/README.md"

UPSTREAM_COMMIT = "2fffc570a25d0df172720bac034fbdb6a13d2162"
UPSTREAM_URL = "https://github.com/Ericsii/FAST_LIO_ROS2.git"
LIVOX_UPSTREAM_COMMIT = "13eb05e4e6dd7a765b934d0c5fd6236676a57b49"
LIVOX_UPSTREAM_URL = "https://github.com/Livox-SDK/livox_ros_driver2.git"


def _shell_function(text, name):
    start = text.index(f"{name}()\n{{")
    end = text.index("\n}\n", start) + 3
    return text[start:end]


def _bash():
    found = shutil.which("bash")
    if found:
        return found
    windows_git_bash = Path(r"C:\Program Files\Git\bin\bash.exe")
    return str(windows_git_bash) if windows_git_bash.is_file() else None


def test_build_script_is_pinned_staging_only_and_non_operational():
    text = SCRIPT.read_text(encoding="utf-8")

    required = (
        "set -euo pipefail",
        UPSTREAM_URL,
        UPSTREAM_COMMIT,
        'EXPECTED_PARENT="/home/nvidia/Go2_Nav_ws_staging"',
        "3d-nav-feasibility-*",
        "clean_git clone --recurse-submodules",
        "status --porcelain",
        "apply --check",
        "sha256sum",
        "0001-foxy-trigger-request.patch",
        "0002-capture-no-write.patch",
        "0001-mid360s-network.patch",
        LIVOX_UPSTREAM_URL,
        LIVOX_UPSTREAM_COMMIT,
        'source "${FOXY_PREFIX}/setup.bash"',
        'source "${LIVOX_PREFIX}/local_setup.bash"',
        "colcon --log-base",
        "--build-base",
        "--install-base",
        "--base-paths",
        "--packages-select fast_lio",
        "test -x",
        "ldd",
    )
    for value in required:
        assert value in text

    forbidden = (
        "sudo ",
        "apt-get",
        "apt ",
        "rm -rf",
        "/home/nvidia/ws_fastlio2",
        "/home/nvidia/ws_Livox",
        "/home/nvidia/Go2_Nav_ws/install",
        "ros2 launch",
        "ros2 run",
        "pkill",
        "killall",
    )
    for value in forbidden:
        assert value not in text


def test_build_script_has_valid_bash_syntax():
    bash = _bash()
    if bash is None:
        return
    result = subprocess.run(
        [bash, "-n", str(SCRIPT)], capture_output=True, text=True, check=False
    )
    assert result.returncode == 0, result.stderr


def test_build_script_fixes_outer_locale_for_stable_closure_hashes():
    text = SCRIPT.read_text(encoding="utf-8")
    assert "export LANG=C LC_ALL=C" in text
    assert text.index("export LANG=C LC_ALL=C") < text.index("snapshot_livox_closure()")


def test_build_script_resolves_exact_workspace_and_rejects_symlink_chain():
    text = SCRIPT.read_text(encoding="utf-8")

    for value in (
        "pwd -P",
        "realpath -e",
        "reject_symlink_chain",
        "test ! -L",
        'EXPECTED_PARENT="/home/nvidia/Go2_Nav_ws_staging"',
        'WORKSPACE_NAME="$(basename -- "${WORKSPACE_ROOT}")"',
        'WORKSPACE_PARENT="$(dirname -- "${WORKSPACE_ROOT}")"',
    ):
        assert value in text
    assert re.search(
        r'test "\$\{WORKSPACE_PARENT\}" = "\$\{EXPECTED_PARENT\}"', text
    )


def test_build_script_uses_private_locked_atomic_run_directory():
    text = SCRIPT.read_text(encoding="utf-8")

    for value in (
        "LOCK_DIR",
        'mkdir --mode=700 "${LOCK_DIR}"',
        "mktemp -d",
        'chmod 700 "${RUN_TMP}"',
        "trap finalize EXIT",
        "manifest.partial",
        "build-output.partial",
        'mv -T --no-clobber "${RUN_TMP}" "${RUN_ROOT}"',
    ):
        assert value in text
    assert "mkdir -p \"${RUN_ROOT}" not in text


def test_build_script_builds_pinned_livox_underlay_in_the_private_run():
    text = SCRIPT.read_text(encoding="utf-8")

    for value in (
        "env -i",
        "AMENT_PREFIX_PATH",
        "CMAKE_PREFIX_PATH",
        "COLCON_PREFIX_PATH",
        "LD_LIBRARY_PATH",
        "PYTHONPATH",
        'FOXY_PREFIX="/opt/ros/foxy"',
        'LIVOX_SOURCE_ROOT="${RUN_TMP}/src/livox_ros_driver2"',
        'LIVOX_BUILD_SOURCE_ROOT="${RUN_TMP}/livox_ws/src/livox_ros_driver2"',
        'LIVOX_BUILD_ROOT="${RUN_TMP}/livox-build"',
        'LIVOX_INSTALL_ROOT="${RUN_TMP}/livox-install"',
        'LIVOX_PREFIX="${LIVOX_INSTALL_ROOT}"',
        'LIVOX_AMENT_PREFIX="${LIVOX_INSTALL_ROOT}/livox_ros_driver2"',
        LIVOX_UPSTREAM_URL,
        LIVOX_UPSTREAM_COMMIT,
        'clean_git clone --no-checkout "${LIVOX_UPSTREAM_URL}"',
        '--packages-select livox_ros_driver2',
        '-DROS_EDITION=ROS2',
        '-DDISTRO_ROS=',
        'cp -a -- "${LIVOX_BUILD_SOURCE_ROOT}/launch_ROS2"',
        '"${LIVOX_BUILD_SOURCE_ROOT}/launch"',
        'source "${LIVOX_PREFIX}/local_setup.bash"',
        "livox_source_commit=",
        "livox_source_status=",
        "livox_patched_commit=",
        "livox_patch_observed_sha256=",
        "patched_commit=",
        "source_status=",
        "binary_ldd_sha256=",
    ):
        assert value in text


def test_build_script_records_livox_source_build_install_and_runtime_closures():
    text = SCRIPT.read_text(encoding="utf-8")

    for value in (
        "snapshot_livox_closure",
        "snapshot_livox_source",
        "snapshot_livox_sdk",
        "logical_path",
        "resolved_path",
        "size_bytes",
        "sha256",
        "livox-source-closure-before.tsv",
        "livox-source-closure-after.tsv",
        "livox-build-input-closure-before.tsv",
        "livox-build-input-closure-after.tsv",
        "livox-install-closure-before.tsv",
        "livox-install-closure-after.tsv",
        "livox-sdk-closure-before.tsv",
        "livox-sdk-closure-after.tsv",
        "livox-node-runtime-closure.tsv",
        "livox-component-runtime-closure.tsv",
        "cmp -s",
        "dangling Livox symlink",
        "Livox closure target escaped fixed roots",
    ):
        assert value in text


def test_livox_component_identity_and_needed_set_are_bound_before_and_after_fastlio():
    text = SCRIPT.read_text(encoding="utf-8")
    for value in (
        "livox_ros::DriverNode;lib/liblivox_ros_driver2.so",
        "resolve_livox_component",
        "livox-component-needed-before.txt",
        "livox-component-needed-after.txt",
        "livox_component_resource_sha256=",
        "livox_component_sha256=",
        "livox_component_needed_sha256=",
        "livox_component_ldd_sha256=",
        "livox_component_runtime_closure_sha256=",
        'grep -Fxq "[${sdk_soname}]" "${component_needed}"',
        'NR > 1 && $2 == expected { found = 1 }',
    ):
        assert value in text

    before = text.index('LIVOX_COMPONENT_SHA256="$(sha256sum --')
    fast_build = text.index("PHASE=clone-and-patch", before)
    after = text.index(
        'test "$(sha256sum -- "${LIVOX_COMPONENT_PATH}"', fast_build
    )
    needed_compare = text.index(
        'cmp -s "${RUN_TMP}/livox-component-needed-before.txt"', after
    )
    assert before < fast_build < after < needed_compare


def test_livox_runtime_gate_accepts_lightweight_loader_and_binds_component_sdk():
    bash = _bash()
    if bash is None:
        return
    text = SCRIPT.read_text(encoding="utf-8")
    functions = "\n".join(
        _shell_function(text, name)
        for name in (
            "die",
            "snapshot_binary_runtime",
            "resolve_livox_component",
            "verify_livox_runtime_linkage",
        )
    )

    with tempfile.TemporaryDirectory(dir=ROOT) as temporary:
        fixture = Path(temporary)
        relative = fixture.resolve().relative_to(ROOT.resolve()).as_posix()
        prefix = fixture / "install" / "livox_ros_driver2"
        resource = (
            prefix
            / "share/ament_index/resource_index/rclcpp_components/livox_ros_driver2"
        )
        component = prefix / "lib/liblivox_ros_driver2.so"
        sdk = fixture / "sdk/liblivox_lidar_sdk_shared.so"
        libc = fixture / "system/libc.so.6"
        resource.parent.mkdir(parents=True)
        component.parent.mkdir(parents=True)
        sdk.parent.mkdir(parents=True)
        libc.parent.mkdir(parents=True)
        resource.write_bytes(
            b"livox_ros::DriverNode;lib/liblivox_ros_driver2.so\n"
        )
        component.write_bytes(b"component")
        sdk.write_bytes(b"sdk")
        libc.write_bytes(b"libc")

        shell = f"""set -euo pipefail
export LANG=C LC_ALL=C
{functions}
FIXTURE="$PWD/{relative}"
LIVOX_AMENT_PREFIX="$FIXTURE/install/livox_ros_driver2"
LIVOX_SDK_LIBRARY="$FIXTURE/sdk/liblivox_lidar_sdk_shared.so"
LIVOX_COMPONENT_ENTRY_EXPECTED="livox_ros::DriverNode;lib/liblivox_ros_driver2.so"
resolve_livox_component
test "$LIVOX_COMPONENT_CLASS" = livox_ros::DriverNode
test "$LIVOX_COMPONENT_PATH" = "$LIVOX_AMENT_PREFIX/lib/liblivox_ros_driver2.so"
printf 'libc.so.6 => %s (0x1)\n' "$FIXTURE/system/libc.so.6" > "$FIXTURE/node.ldd"
printf 'liblivox_lidar_sdk_shared.so => %s (0x2)\n' "$LIVOX_SDK_LIBRARY" > "$FIXTURE/component.ldd"
printf '[liblivox_lidar_sdk_shared.so]\n' > "$FIXTURE/component.needed"
snapshot_binary_runtime "$FIXTURE/node.ldd" "$FIXTURE/node-closure.tsv"
snapshot_binary_runtime "$FIXTURE/component.ldd" "$FIXTURE/component-closure.tsv"
verify_livox_runtime_linkage "$FIXTURE/node.ldd" "$FIXTURE/node-closure.tsv" \
  "$FIXTURE/component.ldd" "$FIXTURE/component-closure.tsv" \
  "$FIXTURE/component.needed"
if grep -Fq "$LIVOX_SDK_LIBRARY" "$FIXTURE/node-closure.tsv"; then exit 10; fi
grep -Fq "$LIVOX_SDK_LIBRARY" "$FIXTURE/component-closure.tsv"

cp "$FIXTURE/node.ldd" "$FIXTURE/node-not-found.ldd"
printf 'libmissing.so => not found\n' >> "$FIXTURE/node-not-found.ldd"
if verify_livox_runtime_linkage "$FIXTURE/node-not-found.ldd" \
  "$FIXTURE/node-closure.tsv" "$FIXTURE/component.ldd" \
  "$FIXTURE/component-closure.tsv" "$FIXTURE/component.needed"; then exit 11; fi

cp "$FIXTURE/component.ldd" "$FIXTURE/component-not-found.ldd"
printf 'libmissing.so => not found\n' >> "$FIXTURE/component-not-found.ldd"
if verify_livox_runtime_linkage "$FIXTURE/node.ldd" "$FIXTURE/node-closure.tsv" \
  "$FIXTURE/component-not-found.ldd" "$FIXTURE/component-closure.tsv" \
  "$FIXTURE/component.needed"; then exit 12; fi

printf 'logical_path\tresolved_path\tsize_bytes\tsha256\n%s\t%s.evil\t1\tdeadbeef\n' \
  "$LIVOX_SDK_LIBRARY" "$LIVOX_SDK_LIBRARY" > "$FIXTURE/component-substring-closure.tsv"
if verify_livox_runtime_linkage "$FIXTURE/node.ldd" "$FIXTURE/node-closure.tsv" \
  "$FIXTURE/component.ldd" "$FIXTURE/component-substring-closure.tsv" \
  "$FIXTURE/component.needed"; then exit 13; fi

printf '[liblivox_lidar_sdk_shared.so]suffix]\n' > "$FIXTURE/component-substring.needed"
if verify_livox_runtime_linkage "$FIXTURE/node.ldd" "$FIXTURE/node-closure.tsv" \
  "$FIXTURE/component.ldd" "$FIXTURE/component-closure.tsv" \
  "$FIXTURE/component-substring.needed"; then exit 14; fi

if verify_livox_runtime_linkage "$FIXTURE/missing-node.ldd" \
  "$FIXTURE/node-closure.tsv" "$FIXTURE/component.ldd" \
  "$FIXTURE/component-closure.tsv" "$FIXTURE/component.needed"; then exit 15; fi

if verify_livox_runtime_linkage "$FIXTURE/node.ldd" "$FIXTURE/node-closure.tsv" \
  "$FIXTURE/missing-component.ldd" "$FIXTURE/component-closure.tsv" \
  "$FIXTURE/component.needed"; then exit 16; fi
"""
        result = subprocess.run(
            [bash, "-c", shell],
            cwd=ROOT,
            capture_output=True,
            text=True,
            check=False,
        )
        assert result.returncode == 0, result.stderr


def test_livox_closure_rejects_dangling_and_external_install_targets():
    text = SCRIPT.read_text(encoding="utf-8")
    for value in (
        '"${LIVOX_INSTALL_ROOT}"/*) resolved_role=install;;',
        '"${LIVOX_BUILD_ROOT}"/*) resolved_role=build;;',
        '"${LIVOX_SOURCE_ROOT}"/*) resolved_role=source;;',
        '"${FOXY_PREFIX}"/*) resolved_role=foxy;;',
    ):
        assert value in text
    assert "resolved_role" in text
    assert '*) die "Livox closure target escaped fixed roots:' in text
    assert "/home/nvidia/ws_Livox" not in text


def test_livox_build_pins_and_records_the_external_sdk2_inputs():
    text = SCRIPT.read_text(encoding="utf-8")

    for value in (
        'LIVOX_SDK_LIBRARY="/usr/local/lib/liblivox_lidar_sdk_shared.so"',
        'LIVOX_SDK_INCLUDE="/usr/local/include"',
        "livox_lidar_api.h",
        "livox_lidar_def.h",
        '-DLIVOX_LIDAR_SDK_LIBRARY=${LIVOX_SDK_LIBRARY}',
        '-DLIVOX_LIDAR_SDK_INCLUDE_DIR=${LIVOX_SDK_INCLUDE}',
        "livox_sdk_closure_sha256=",
    ):
        assert value in text

    captured = text.index('snapshot_livox_sdk "${RUN_TMP}/livox-sdk-closure-before.tsv"')
    bound = text.index("LIVOX_SDK_CLOSURE_SHA256=", captured)
    build = text.index("PHASE=clone-and-patch-livox", captured)
    assert captured < bound < build


def test_local_patch_commits_use_upstream_epoch_for_reproducible_archives():
    text = SCRIPT.read_text(encoding="utf-8")
    for value in (
        "STAGING_GIT_DATE",
        "GIT_AUTHOR_DATE",
        "GIT_COMMITTER_DATE",
    ):
        assert value in text
    assert re.search(r'show -s --format=%ct \\\s+"\$\{LIVOX_UPSTREAM_COMMIT\}"', text)
    assert re.search(r'show -s --format=%ct \\\s+"\$\{UPSTREAM_COMMIT\}"', text)
    assert text.count('STAGING_GIT_DATE="@${') == 2


def test_build_and_ldd_use_private_home_and_disable_user_cmake_registry():
    text = SCRIPT.read_text(encoding="utf-8")

    for value in (
        'BUILD_HOME="${RUN_TMP}/build-home"',
        'mkdir --mode=700 "${BUILD_HOME}"',
        'HOME="${BUILD_HOME}"',
        "-DCMAKE_FIND_USE_PACKAGE_REGISTRY=FALSE",
        "-DCMAKE_FIND_PACKAGE_NO_PACKAGE_REGISTRY=TRUE",
        "-DCMAKE_EXPORT_NO_PACKAGE_REGISTRY=TRUE",
    ):
        assert value in text
    assert "HOME=/home/nvidia" not in text


def test_build_script_finalizes_once_after_lock_and_parent_identity_decision():
    text = SCRIPT.read_text(encoding="utf-8")

    for value in (
        "ARTIFACT_PARENT_UID",
        "ARTIFACT_PARENT_MODE",
        "ARTIFACT_PARENT_DEVICE_INODE",
        'test "${ARTIFACT_PARENT_UID}" = "$(id -u)"',
        'test "${ARTIFACT_PARENT_MODE}" = "700"',
        "verify_artifact_parent_identity",
        "release_lock",
        "write_final_manifest",
        "publish_run_directory",
        "cleanup_private_run",
    ):
        assert value in text
    assert text.count("write_final_manifest") == 2  # definition plus one call
    assert text.index("release_lock") < text.index("write_final_manifest", text.index("finalize()"))
    finalizer = text[text.index("finalize()") : text.index("trap finalize EXIT")]
    manifest_writer = text[text.index("write_final_manifest()") : text.index("publish_run_directory()")]
    assert "set +e" not in finalizer
    assert "prepare_manifest_values" in finalizer
    assert "sha256sum" not in manifest_writer
    assert "$(date" not in manifest_writer


def test_finalize_records_gate_phase_reason_and_rechecks_before_promotion():
    text = SCRIPT.read_text(encoding="utf-8")
    finalizer_start = text.index("finalize()")
    finalizer_end = text.index(
        "\nreject_inherited_git_environment\n\nSCRIPT", finalizer_start
    )
    finalizer = text[finalizer_start:finalizer_end]

    for value in (
        "REASON",
        "reason=%s",
        "finalize-parent-precheck",
        "finalize-target-selection",
        "finalize-lock-release",
        "finalize-parent-postlock",
        "finalize-manifest-values",
        "finalize-promotion-precheck",
    ):
        assert value in text
    precheck = finalizer.rindex("verify_artifact_parent_identity")
    manifest = finalizer.index("write_final_manifest")
    promotion = finalizer.index("publish_run_directory")
    assert precheck < manifest < promotion


def test_build_script_runs_every_git_command_in_rejected_clean_environment():
    text = SCRIPT.read_text(encoding="utf-8")

    for value in (
        "reject_inherited_git_environment",
        "GIT_DIR",
        "GIT_WORK_TREE",
        "GIT_INDEX_FILE",
        "GIT_CONFIG_",
        "clean_git",
        "env -i",
        'PATH="${CLEAN_GIT_PATH}"',
        "git-stderr.log",
    ):
        assert value in text
    command_lines = [
        line.strip()
        for line in text.splitlines()
        if re.search(r"(^|[ ;])git( |$)", line) and not line.strip().startswith("#")
    ]
    assert command_lines == ['PATH="${CLEAN_GIT_PATH}" git "$@"']


def test_build_script_binds_archive_builder_patches_and_runtime_closure():
    text = SCRIPT.read_text(encoding="utf-8")

    for value in (
        "--source-provenance",
        "workspace_commit=",
        "source_archive_sha256=",
        "source_sidecar_sha256=",
        "builder_sha256=",
        "patch_observed_sha256[",
        "clone_patch_stderr_sha256=",
        "livox_source_closure_sha256=",
        "livox_install_closure_sha256=",
        "livox_runtime_closure_sha256=",
        "binary_runtime_closure_sha256=",
        "binary-runtime-closure.tsv",
    ):
        assert value in text
    assert text.count('sha256sum -- "${SCRIPT_LOGICAL}"') == 2
    assert text.count('sha256sum -- "${SOURCE_SIDECAR}"') == 2
    assert re.search(
        r'sha256sum -- "\$\{PATCH_FILES\[index\]\}".*?PATCH_OBSERVED_SHA256\[index\]',
        text,
        re.DOTALL,
    )


def test_build_script_requires_explicit_canonical_source_provenance():
    text = SCRIPT.read_text(encoding="utf-8")
    for value in (
        'die "Usage: $0 --source-provenance FILE"',
        'reject_symlink_chain "${SOURCE_SIDECAR}"',
        'SOURCE_SIDECAR="$(realpath -e -- "${SOURCE_SIDECAR}")"',
        'test -f "${SOURCE_SIDECAR}" && test ! -L "${SOURCE_SIDECAR}"',
        '"${PROVENANCE_HELPER}" validate-source',
    ):
        assert value in text
    assert '${WORKSPACE_ROOT}.source-provenance.json' not in text


def test_build_script_reuses_common_v2_source_provenance_validator():
    text = SCRIPT.read_text(encoding="utf-8")

    for value in (
        'PROVENANCE_HELPER="${WORKSPACE_ROOT}/scripts/3d_nav/feasibility_provenance.py"',
        '"${PROVENANCE_HELPER}" validate-source',
        '"${SOURCE_SIDECAR}"',
        "source_archive_path=",
        "source_archive_size=",
        "source_archive_sha256=",
        "archive_prefix=",
        "pinned_dependencies_json=",
        "source_critical_files_sha256=",
        "provenance_helper_sha256=",
        "source_provenance_stderr_sha256=",
    ):
        assert value in text
    provenance_block = text[
        text.index("PHASE=source-provenance") : text.index("PHASE=validate-inputs")
    ]
    assert "schema_version" not in provenance_block
    assert "invalid source archive sidecar schema" not in provenance_block


def test_foxy_patch_freezes_only_the_jetson_semantic_dirty_diff():
    text = FOXY_PATCH.read_text(encoding="utf-8")
    removed = [
        line for line in text.splitlines() if line.startswith("-") and not line.startswith("---")
    ]
    added = [
        line for line in text.splitlines() if line.startswith("+") and not line.startswith("+++")
    ]

    assert removed == [
        "-    void map_save_callback(std_srvs::srv::Trigger::Request::ConstSharedPtr req, std_srvs::srv::Trigger::Response::SharedPtr res)"
    ]
    assert added == [
        "+    void map_save_callback(std_srvs::srv::Trigger::Request::SharedPtr req, std_srvs::srv::Trigger::Response::SharedPtr res)"
    ]
    assert "rviz" not in text.lower()


def test_livox_patch_freezes_only_mid360s_sensor_ip_and_preserves_host_ip():
    text = LIVOX_PATCH.read_text(encoding="utf-8")
    removed = [
        line for line in text.splitlines() if line.startswith("-") and not line.startswith("---")
    ]
    added = [
        line for line in text.splitlines() if line.startswith("+") and not line.startswith("+++")
    ]

    assert removed == ['-      "ip" : "192.168.1.12",']
    assert added == ['+      "ip" : "192.168.1.158",']
    assert '"host_ip"        : "192.168.1.5"' in text
    assert "MID360s_config.json" in text


def test_capture_patch_guards_debug_files_and_hard_disables_map_outputs():
    text = CAPTURE_PATCH.read_text(encoding="utf-8")
    added_text = "\n".join(
        line[1:]
        for line in text.splitlines()
        if line.startswith("+") and not line.startswith("+++")
    )

    guarded_open = re.compile(
        r"if \(runtime_pos_log\)\s*\{.*?fopen\(pos_log_dir\.c_str\(\),\s*\"w\"\);"
        r".*?fout_pre\.open.*?fout_out\.open.*?fout_dbg\.open",
        re.DOTALL,
    )
    assert guarded_open.search(added_text)
    assert "FILE *fp = nullptr;" in text
    assert "if (fp != nullptr)" in text

    for assignment in (
        "pcd_save_en = false;",
        "map_pub_en = false;",
        "path_en = false;",
        "effect_pub_en = false;",
    ):
        assert assignment in text

    assert "-            path_en: true" in text
    assert "+            path_en: false" in text
    assert "-            map_en: true" in text
    assert "+            map_en: false" in text
    assert "-            pcd_save_en: true" in text
    assert "+            pcd_save_en: false" in text
    assert "/cmd_vel" not in text
    assert "camera_init" not in text
    assert "sendTransform" not in text


def test_capture_patch_hard_disables_runtime_logging():
    text = CAPTURE_PATCH.read_text(encoding="utf-8")
    script_text = SCRIPT.read_text(encoding="utf-8")

    assert "runtime_pos_log = false;" in text
    assert "runtime_pos_log_enable: false" in script_text


def test_capture_patch_disables_logging_if_any_primary_log_cannot_open():
    text = CAPTURE_PATCH.read_text(encoding="utf-8")
    added_text = "\n".join(
        line[1:]
        for line in text.splitlines()
        if line.startswith("+") and not line.startswith("+++")
    )

    assert re.search(
        r"if \(fp == nullptr \|\| !fout_pre \|\| !fout_out \|\| !fout_dbg\)"
        r"\s*\{\s*runtime_pos_log = false;",
        added_text,
    )
    for cleanup in (
        "if (fp != nullptr)",
        "if (fout_pre.is_open())",
        "if (fout_out.is_open())",
        "if (fout_dbg.is_open())",
    ):
        assert cleanup in text


def test_capture_patch_guards_every_primary_log_output_site():
    text = CAPTURE_PATCH.read_text(encoding="utf-8")
    added_text = "\n".join(
        line[1:]
        for line in text.splitlines()
        if line.startswith("+") and not line.startswith("+++")
    )

    assert "+    if (fp == nullptr) return;" in text
    assert re.search(
        r"if \(runtime_pos_log && fout_pre\.is_open\(\)\)\s*"
        r"\{.*?fout_pre\s*<<",
        added_text,
        re.DOTALL,
    )
    guarded_out = "+            if (runtime_pos_log && fp != nullptr && fout_out.is_open())"
    assert guarded_out in text
    assert "-            if (runtime_pos_log)" in text
    for close_guard in (
        "if (fout_pre.is_open()) fout_pre.close();",
        "if (fout_out.is_open()) fout_out.close();",
        "if (fout_dbg.is_open()) fout_dbg.close();",
        "if (fp != nullptr) fclose(fp);",
    ):
        assert close_guard in text


def test_capture_patch_never_uses_null_shutdown_csv_handle():
    text = CAPTURE_PATCH.read_text(encoding="utf-8")
    added_text = "\n".join(
        line[1:]
        for line in text.splitlines()
        if line.startswith("+") and not line.startswith("+++")
    )

    assert "FILE *fp2 = fopen(log_dir.c_str(),\"w\");" in text
    assert re.search(
        r"if \(fp2 != nullptr\)\s*\{.*?fprintf\(fp2,.*?fclose\(fp2\);\s*\}",
        added_text,
        re.DOTALL,
    )


def test_notes_record_provenance_and_capture_contract():
    text = NOTES.read_text(encoding="utf-8")

    for value in (
        UPSTREAM_COMMIT,
        UPSTREAM_URL,
        "ConstSharedPtr",
        "SharedPtr",
        "runtime_pos_log_enable",
        "pcd_save_en=false",
        "map_en=false",
        "path_en=false",
        "effect_map_en=false",
        "active workspace",
    ):
        assert value in text


def test_livox_notes_record_pinned_foxy_build_and_network_contract():
    text = LIVOX_NOTES.read_text(encoding="utf-8")
    for value in (
        LIVOX_UPSTREAM_URL,
        LIVOX_UPSTREAM_COMMIT,
        "192.168.1.158",
        "192.168.1.5",
        "ROS_EDITION=ROS2",
        "DISTRO_ROS",
        "/usr/local/lib/liblivox_lidar_sdk_shared.so",
        "livox_lidar_api.h",
        "active workspace",
    ):
        assert value in text
