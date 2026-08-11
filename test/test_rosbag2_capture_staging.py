import hashlib
from pathlib import Path
import subprocess

import pytest


ROOT = Path(__file__).resolve().parents[1]
BUILDER = ROOT / "scripts/3d_nav/build_rosbag2_capture_staging.sh"
PATCH = ROOT / "compat/foxy/rosbag2/0001-wait-for-publisher-qos.patch"
CAPTURE = ROOT / "scripts/3d_nav/capture_stationary_full_sensors.sh"
PROVENANCE = ROOT / "scripts/3d_nav/feasibility_provenance.py"
FOXY_HEADER_INVENTORY = ROOT / "test/fixtures/jetson_foxy_rclcpp_topic_endpoint_headers.txt"
FOXY_ARCH_LIBRARY_INVENTORY = (
    ROOT / "test/fixtures/jetson_foxy_arch_library_inventory.txt"
)


def find_bash():
    for candidate in (Path(r"C:\Program Files\Git\bin\bash.exe"), Path("/bin/bash")):
        if candidate.is_file():
            return str(candidate)
    return None


def extract_function(text, name):
    start = text.index(name + "()")
    depth = 0
    opened = False
    for index in range(start, len(text)):
        if text[index] == "{":
            depth += 1
            opened = True
        elif text[index] == "}":
            depth -= 1
            if opened and depth == 0:
                return text[start:index + 1]
    raise AssertionError("unterminated function")


def test_rosbag_builder_is_pinned_private_and_provenance_bound():
    text = BUILDER.read_text(encoding="utf-8")
    assert 'UPSTREAM_COMMIT="77f5a51b4d5cd70ea6a78d53cffe964e3b9afaf7"' in text
    assert 'UPSTREAM_TAG="0.3.11"' in text
    assert 'UPSTREAM_URL="https://github.com/ros2/rosbag2.git"' in text
    assert 'EXPECTED_PARENT="/home/nvidia/Go2_Nav_ws_staging"' in text
    assert "3d-nav-feasibility-*" in text
    assert 'die "Usage: $0 --source-provenance FILE"' in text
    assert "validate-source" in text
    assert "GIT_CONFIG_NOSYSTEM=1" in text
    assert "CMAKE_FIND_USE_PACKAGE_REGISTRY=FALSE" in text
    assert "CMAKE_FIND_PACKAGE_NO_PACKAGE_REGISTRY=TRUE" in text
    assert "--packages-select rosbag2_transport" in text
    assert "/opt/ros/foxy/setup.bash" in text
    assert "/home/nvidia/ws_" not in text
    assert "apt " not in text and "sudo " not in text
    assert "artifacts/3d_nav_feasibility/rosbag2_capture" in text
    assert "manifest.txt" in text
    assert "failure-" in text


def test_patch_waits_for_writer_and_uses_one_endpoint_snapshot():
    text = PATCH.read_text(encoding="utf-8")
    assert "reader_only_topic_waits_for_publisher_qos" in text
    assert "EXPECT_TRUE(writer.get_topics().empty())" in text
    assert "if (endpoints.empty())" in text
    assert "continue;" in text
    assert "serialized_offered_qos_profiles_for_topic(endpoints)" in text
    assert "subscription_qos_for_topic(topic_with_type.first, endpoints)" in text
    assert "node_->get_publishers_info_by_topic(topic_name)" in text
    assert text.count("+    const auto endpoints = node_->get_publishers_info_by_topic") == 1
    assert "EXPECT_FALSE(metadata.offered_qos_profiles.empty())" in text


def test_patch_integration_qos_assertions_do_not_match_a_literal_backslash_n():
    patch_bytes = PATCH.read_bytes()
    recorder_start = patch_bytes.index(
        b"diff --git a/rosbag2_transport/src/rosbag2_transport/recorder.cpp"
    )
    recorder_end = patch_bytes.index(b"diff --git ", recorder_start + 1)
    assert hashlib.sha256(patch_bytes[recorder_start:recorder_end]).hexdigest() == (
        "6d95c526fab08fcd55207908d5881a22905726dbaf563d7fa7fbb0abb077da1e"
    )
    text = patch_bytes.decode("utf-8")
    assert "EXPECT_TRUE(writer.get_topics().empty())" in text
    assert "return !writer.get_messages().empty();" in text
    assert '::testing::HasSubstr("reliability: 1\\n")' in text
    assert '::testing::HasSubstr("durability: 2\\n")' in text
    assert 'ContainsRegex("reliability: 1\\\\n")' not in text
    assert 'ContainsRegex("durability: 2\\\\n")' not in text


def test_patch_uses_the_topic_endpoint_header_present_on_jetson_foxy():
    inventory = FOXY_HEADER_INVENTORY.read_text(encoding="utf-8")
    text = PATCH.read_text(encoding="utf-8")
    assert "present ec9e0bc0218b71d493f517560b27c7a98f267c18dfdc18108c770414cfb826f6 " \
        "rclcpp/node_interfaces/node_graph_interface.hpp" in inventory
    assert "absent rclcpp/topic_endpoint_info.hpp" in inventory
    assert '+#include "rclcpp/node_interfaces/node_graph_interface.hpp"' in text
    assert 'rclcpp/topic_endpoint_info.hpp' not in text


def test_builder_uses_the_validated_jetson_foxy_arch_library_directory():
    inventory = FOXY_ARCH_LIBRARY_INVENTORY.read_text(encoding="utf-8")
    text = BUILDER.read_text(encoding="utf-8")
    assert "platform aarch64" in inventory
    assert "root root 755 directory /opt/ros/foxy/lib/aarch64-linux-gnu" in inventory
    assert "root root 644 regular file " \
        "/opt/ros/foxy/lib/aarch64-linux-gnu/libconsole_bridge.so.1.0" in inventory
    assert 'FOXY_ARCH_LIBRARY_DIR="/opt/ros/foxy/lib/aarch64-linux-gnu"' in text
    assert 'FOXY_CONSOLE_BRIDGE_SHA256="0332014ed469b0504c2a2dd5cec26e564' \
        '98f2d6f08e25ea3260ac8609eb1632d"' in text
    assert 'validate_fixed_runtime_directory "${FOXY_ARCH_LIBRARY_DIR}"' in text
    assert 'validate_fixed_runtime_file "${FOXY_CONSOLE_BRIDGE_LIBRARY}"' in text
    assert '${FOXY_ARCH_LIBRARY_DIR}:/opt/ros/foxy/lib' in text


def test_builder_runtime_directory_and_ldd_gate_fail_closed(tmp_path):
    bash = find_bash()
    if bash is None:
        pytest.skip("bash unavailable")
    text = BUILDER.read_text(encoding="utf-8")
    functions = "\n".join(
        extract_function(text, name)
        for name in (
            "validate_fixed_runtime_directory",
            "validate_fixed_runtime_file",
            "reject_unresolved_ldd",
            "require_exact_ldd_target",
        )
    )
    valid_dir = tmp_path / "foxy" / "lib" / "aarch64-linux-gnu"
    valid_dir.mkdir(parents=True)
    valid_dir.chmod(0o755)
    missing_dir = tmp_path / "missing"
    wrong_dir = tmp_path / "wrong"
    wrong_dir.mkdir()
    escape_dir = tmp_path / "escape"
    escape_dir.mkdir()
    console_bridge = valid_dir / "libconsole_bridge.so.1.0"
    console_bridge.write_bytes(b"fixture")
    console_bridge_sha = hashlib.sha256(console_bridge.read_bytes()).hexdigest()
    unresolved = tmp_path / "unresolved.ldd"
    unresolved.write_text(
        "libconsole_bridge.so.1.0 => not found\n", encoding="utf-8"
    )
    resolved = tmp_path / "resolved.ldd"
    resolved.write_text(
        f"libconsole_bridge.so.1.0 => {console_bridge.as_posix()} (0x1)\n",
        encoding="utf-8",
    )
    suffix = tmp_path / "suffix.ldd"
    suffix.write_text(
        f"libconsole_bridge.so.1.0 => {console_bridge.as_posix()}.evil (0x1)\n",
        encoding="utf-8",
    )
    shell = f"""set -u
{functions}
uid="$(id -u)"
validate_fixed_runtime_directory {valid_dir.as_posix()!r} {valid_dir.as_posix()!r} "$uid"
! validate_fixed_runtime_directory {missing_dir.as_posix()!r} {missing_dir.as_posix()!r} "$uid"
! validate_fixed_runtime_directory {wrong_dir.as_posix()!r} {valid_dir.as_posix()!r} "$uid"
( stat() {{
    if test "$2" = '%u'; then printf '%s\n' 99999; else command stat "$@"; fi
  }}
  ! validate_fixed_runtime_directory {valid_dir.as_posix()!r} {valid_dir.as_posix()!r} "$uid"
)
( stat() {{
    if test "$2" = '%a'; then printf '%s\n' 777; else command stat "$@"; fi
  }}
  ! validate_fixed_runtime_directory {valid_dir.as_posix()!r} {valid_dir.as_posix()!r} "$uid"
)
realpath() {{
  eval 'last=${{'"'$#'"'}}'
  if test "$last" = {escape_dir.as_posix()!r}; then
    printf '%s\n' /outside/staging
  else
    command realpath "$@"
  fi
}}
! validate_fixed_runtime_directory {escape_dir.as_posix()!r} {escape_dir.as_posix()!r} "$uid"
validate_fixed_runtime_file {console_bridge.as_posix()!r} {console_bridge.as_posix()!r} "$uid" {console_bridge_sha!r}
! validate_fixed_runtime_file {console_bridge.as_posix()!r} {console_bridge.as_posix()!r} "$uid" {'0' * 64!r}
( stat() {{
    if test "$2" = '%a'; then printf '%s\n' 666; else command stat "$@"; fi
  }}
  ! validate_fixed_runtime_file {console_bridge.as_posix()!r} {console_bridge.as_posix()!r} "$uid" {console_bridge_sha!r}
)
! reject_unresolved_ldd {unresolved.as_posix()!r}
reject_unresolved_ldd {resolved.as_posix()!r}
require_exact_ldd_target {resolved.as_posix()!r} {console_bridge.as_posix()!r}
! require_exact_ldd_target {suffix.as_posix()!r} {console_bridge.as_posix()!r}
"""
    result = subprocess.run([bash, "--noprofile", "--norc", "-c", shell])
    assert result.returncode == 0


def test_builder_manifest_records_the_foxy_runtime_library_closure():
    text = BUILDER.read_text(encoding="utf-8")
    for field in (
        "foxy_arch_library_dir",
        "foxy_arch_library_dir_identity",
        "foxy_console_bridge_library",
        "foxy_console_bridge_library_sha256",
    ):
        assert f"{field}=%s" in text
    runtime = text[text.index("PHASE=runtime-closure"):]
    assert runtime.count(
        'require_exact_ldd_target "${RUN_TMP}/transport-library.ldd.txt" \\\n'
        '  "${FOXY_CONSOLE_BRIDGE_LIBRARY}"'
    ) == 1
    assert runtime.count(
        'require_exact_ldd_target "${RUN_TMP}/python-extension.ldd.txt" \\\n'
        '  "${FOXY_CONSOLE_BRIDGE_LIBRARY}"'
    ) == 1


def test_builder_binds_patch_source_runtime_and_private_python_extension():
    text = BUILDER.read_text(encoding="utf-8")
    digest = hashlib.sha256(PATCH.read_bytes()).hexdigest()
    assert f'PATCH_SHA256="{digest}"' in text
    for token in (
        "apply --check", "apply --index", "diff --check",
        "source-closure-before.tsv", "source-closure-after.tsv",
        "cmp --", "librosbag2_transport.so", "_rosbag2_transport_py",
        "ldd", "not found", "ros2 pkg prefix rosbag2_transport",
        "runtime-paths.txt",
    ):
        assert token in text
    after_build = text[text.index('cmp -- "${RUN_TMP}/source-closure-before.tsv"'):]
    assert 'status --porcelain --untracked-files=all' in after_build
    assert '> "${RUN_TMP}/source-status-after-build.txt"' in after_build
    assert 'test ! -s "${RUN_TMP}/source-status-after-build.txt"' in after_build


def test_private_rosbag_ldd_gate_rejects_missing_unresolved_and_suffix_targets(tmp_path):
    bash = find_bash()
    if bash is None:
        pytest.skip("bash unavailable")
    text = CAPTURE.read_text(encoding="utf-8")
    functions = "\n".join(
        extract_function(text, name)
        for name in ("reject_unresolved_ldd", "require_exact_ldd_target")
    )
    expected = "/private/lib/librosbag2_transport.so"
    valid = tmp_path / "valid.ldd"
    valid.write_text(f"librosbag2_transport.so => {expected} (0x1)\n", encoding="utf-8")
    unresolved = tmp_path / "unresolved.ldd"
    unresolved.write_text("libmissing.so => not found\n", encoding="utf-8")
    suffix = tmp_path / "suffix.ldd"
    suffix.write_text(f"librosbag2_transport.so => {expected}.evil (0x1)\n", encoding="utf-8")
    missing = tmp_path / "missing.ldd"
    shell = f"""set -u
{functions}
reject_unresolved_ldd {valid.as_posix()!r}
require_exact_ldd_target {valid.as_posix()!r} {expected!r}
! reject_unresolved_ldd {unresolved.as_posix()!r}
! reject_unresolved_ldd {missing.as_posix()!r}
! require_exact_ldd_target {suffix.as_posix()!r} {expected!r}
"""
    result = subprocess.run([bash, "--noprofile", "--norc", "-c", shell])
    assert result.returncode == 0


def test_rosbag_builder_manifest_records_validated_source_archive_provenance():
    text = BUILDER.read_text(encoding="utf-8")
    for field in (
        "source_archive_path", "source_archive_size", "source_archive_sha256",
        "source_archive_prefix", "source_dependencies_sha256",
        "source_critical_files_sha256",
    ):
        assert f"{field}=%s" in text


def test_rosbag_builder_records_the_controlled_build_environment():
    text = BUILDER.read_text(encoding="utf-8")
    assert "build-environment.txt" in text
    assert "build_environment_sha256=%s" in text
    assert "BUILD_ENVIRONMENT_SHA256" in text


def test_production_builder_ignores_only_the_unbuilt_test_common_package():
    text = BUILDER.read_text(encoding="utf-8")
    build = text[text.index("PHASE=build"):text.index("PHASE=runtime-closure")]
    assert "-DBUILD_TESTING=OFF" in build
    assert "--packages-select rosbag2_transport" in build
    assert "--packages-ignore rosbag2_test_common" in build
    assert "--packages-ignore-regex" not in build


def test_builder_hashes_the_build_log_before_propagating_build_failure():
    text = BUILDER.read_text(encoding="utf-8")
    build = text[text.index("PHASE=build"):text.index("PHASE=runtime-closure")]
    command_end = build.index('2>&1')
    hash_position = build.index('BUILD_LOG_SHA256=')
    failure_position = build.index('exit "${build_rc}"')
    assert command_end < hash_position < failure_position
    assert 'BUILD_LOG_SHA256=unavailable-sha256-failed' in build
    assert 'REASON=build-log-hash-failed' in build


def test_builder_publish_gate_refuses_a_run_without_a_complete_manifest(tmp_path):
    bash = find_bash()
    if bash is None:
        pytest.skip("bash unavailable")
    text = BUILDER.read_text(encoding="utf-8")
    function = extract_function(text, "publish_run_directory")
    parent = tmp_path / "artifacts"
    source = parent / ".private"
    destination = parent / "success"
    source.mkdir(parents=True)
    shell = f"""set -u
{function}
ARTIFACT_PARENT={parent.as_posix()!r}
ARTIFACT_PARENT_ID="$(stat -c '%u:%a:%d:%i' -- "$ARTIFACT_PARENT")"
RUN_TMP={source.as_posix()!r}
! publish_run_directory {destination.as_posix()!r}
test -d "$RUN_TMP"
test ! -e {destination.as_posix()!r}
"""
    result = subprocess.run([bash, "--noprofile", "--norc", "-c", shell])
    assert result.returncode == 0


def test_builder_manifest_failure_never_calls_success_promotion(tmp_path):
    bash = find_bash()
    if bash is None:
        pytest.skip("bash unavailable")
    text = BUILDER.read_text(encoding="utf-8")
    functions = "\n".join(
        extract_function(text, name) for name in ("cleanup_private_run", "finalize")
    )
    parent = tmp_path / "artifacts"
    run_tmp = parent / ".rosbag2-capture.test"
    lock = parent / ".build.lock"
    run_tmp.mkdir(parents=True)
    lock.mkdir()
    marker = tmp_path / "published"
    shell = f"""set -u
{functions}
write_manifest() {{ return 1; }}
publish_run_directory() {{ : > {marker.as_posix()!r}; return 0; }}
ARTIFACT_PARENT={parent.as_posix()!r}
ARTIFACT_PARENT_ID="$(stat -c '%u:%a:%d:%i' -- "$ARTIFACT_PARENT")"
RUN_TMP={run_tmp.as_posix()!r}
SUCCESS_ROOT={parent.as_posix()!r}/success
FAILURE_ROOT={parent.as_posix()!r}/failure
LOCK_DIR={lock.as_posix()!r}
LOCK_HELD=true
PHASE=complete
REASON=complete
(finalize)
rc=$?
test "$rc" = 3
test ! -e {marker.as_posix()!r}
test ! -e {parent.as_posix()!r}/success
test ! -e "$RUN_TMP"
"""
    result = subprocess.run([bash, "--noprofile", "--norc", "-c", shell])
    assert result.returncode == 0


def test_private_rosbag_manifest_binds_patch_builder_and_runtime_hashes(tmp_path):
    bash = find_bash()
    if bash is None:
        pytest.skip("bash unavailable")
    text = CAPTURE.read_text(encoding="utf-8")
    functions = "\n".join(
        extract_function(text, name)
        for name in ("manifest_value", "verify_rosbag_builder_manifest")
    )
    prefix = tmp_path / "artifact/install"
    lib = prefix / "lib/librosbag2_transport.so"
    module = prefix / "lib/python/rosbag2_transport/_rosbag2_transport_py.so"
    setup = prefix / "local_setup.bash"
    builder = tmp_path / "build_rosbag2_capture_staging.sh"
    for path in (lib, module, setup, builder):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(path.name, encoding="utf-8")
    sha = lambda path: hashlib.sha256(path.read_bytes()).hexdigest()
    manifest = prefix.parent / "manifest.txt"
    manifest.write_text("\n".join((
        "status=success",
        "upstream_commit=77f5a51b4d5cd70ea6a78d53cffe964e3b9afaf7",
        f"patch_sha256={hashlib.sha256(PATCH.read_bytes()).hexdigest()}",
        f"builder_sha256={sha(builder)}",
        f"install_setup={setup.as_posix()}",
        f"install_setup_sha256={sha(setup)}",
        f"transport_library={lib.as_posix()}",
        f"transport_library_sha256={sha(lib)}",
        f"python_extension={module.as_posix()}",
        f"python_extension_sha256={sha(module)}",
    )) + "\n", encoding="utf-8")
    shell = f"""set -u
{functions}
SCRIPT_DIR={tmp_path.as_posix()!r}
ROSBAG_PATCH_SHA256={hashlib.sha256(PATCH.read_bytes()).hexdigest()!r}
verify_rosbag_builder_manifest {manifest.as_posix()!r} {setup.as_posix()!r} \
  {module.as_posix()!r} {prefix.as_posix()!r}
cp {manifest.as_posix()!r} {manifest.as_posix()!r}.bad
sed -i 's/^patch_sha256=.*/patch_sha256=bad/' {manifest.as_posix()!r}.bad
! verify_rosbag_builder_manifest {manifest.as_posix()!r}.bad {setup.as_posix()!r} \
  {module.as_posix()!r} {prefix.as_posix()!r}
! verify_rosbag_builder_manifest /opt/ros/foxy/manifest.txt \
  /opt/ros/foxy/local_setup.bash /opt/ros/foxy/lib/fake.so /opt/ros/foxy
"""
    result = subprocess.run([bash, "--noprofile", "--norc", "-c", shell])
    assert result.returncode == 0


def test_capture_reverifies_private_rosbag_artifact_after_cleanup():
    text = CAPTURE.read_text(encoding="utf-8")
    shutdown = text[text.index("begin_phase shutdown-and-publisher-audit"):]
    assert 'verify_rosbag_builder_manifest "${ROSBAG_RUNTIME_MANIFEST}"' in shutdown
    assert 'private-rosbag-runtime-changed' in shutdown
    assert 'ROSBAG_RUNTIME_MANIFEST_SHA256' in shutdown


def test_capture_requires_private_rosbag_and_waits_for_all_requested_topics():
    text = CAPTURE.read_text(encoding="utf-8")
    assert "--rosbag-setup FILE" in text
    assert '--rosbag-setup) ROSBAG_SETUP="${2:-}"' in text
    assert 'canonical_file "${ROSBAG_SETUP}" ROSBAG_SETUP' in text
    assert 'start_ros_process "livox_rate_bag" bag ' in text
    assert 'start_ros_process "bag" bag ' in text
    assert 'source "${ROSBAG_SETUP}"' in text
    assert text.count('source "${ROSBAG_SETUP}"') == 1
    assert "wait_for_rosbag_subscriptions" in text
    assert "All requested topics are subscribed. Stopping discovery..." in text
    assert 'wait_for_rosbag_subscriptions "livox_rate_bag" /livox/lidar /livox/imu' in text
    assert 'wait_for_rosbag_subscriptions "bag" \\\n' in text
    assert "rosbag2_transport" in text
    assert "runtime-module-path" in text
    assert "runtime-prefix" in text


def test_rosbag_subscription_waiter_passes_exact_count_and_fails_timeout_or_missing(tmp_path):
    bash = find_bash()
    if bash is None:
        pytest.skip("bash unavailable")
    function = extract_function(CAPTURE.read_text(encoding="utf-8"), "wait_for_rosbag_subscriptions")
    run = tmp_path.as_posix()
    logs = tmp_path / "logs"
    evidence = tmp_path / "evidence"
    logs.mkdir()
    evidence.mkdir()
    ready = "\n".join(
        f"[INFO] Subscribed to topic '/topic_{index}'" for index in range(12)
    ) + "\n[INFO] All requested topics are subscribed. Stopping discovery...\n"
    (logs / "bag.stdout-stderr.txt").write_text(ready, encoding="utf-8")
    expected_topics = " ".join(f"/topic_{index}" for index in range(12))
    shell = f"""set -u
{function}
RUN_TMP={run!r}
assert_process_alive() {{ return 0; }}
sleep() {{ return 0; }}
wait_for_rosbag_subscriptions bag {expected_topics}
"""
    passed = subprocess.run([bash, "--noprofile", "--norc", "-c", shell])
    assert passed.returncode == 0
    (logs / "bag.stdout-stderr.txt").write_text("", encoding="utf-8")
    timed_out = subprocess.run([bash, "--noprofile", "--norc", "-c", shell])
    assert timed_out.returncode != 0
    (logs / "bag.stdout-stderr.txt").write_text(ready, encoding="utf-8")
    wrong_set = shell.replace("/topic_11", "/wrong_topic")
    rejected = subprocess.run([bash, "--noprofile", "--norc", "-c", wrong_set])
    assert rejected.returncode != 0


def test_rosbag_subscription_waiter_treats_log_io_error_as_terminal(tmp_path):
    bash = find_bash()
    if bash is None:
        pytest.skip("bash unavailable")
    function = extract_function(CAPTURE.read_text(encoding="utf-8"), "wait_for_rosbag_subscriptions")
    (tmp_path / "logs/bag.stdout-stderr.txt").mkdir(parents=True)
    (tmp_path / "evidence").mkdir()
    sleep_marker = tmp_path / "slept"
    shell = f"""set -u
{function}
RUN_TMP={tmp_path.as_posix()!r}
assert_process_alive() {{ return 0; }}
sleep() {{ : > {sleep_marker.as_posix()!r}; return 0; }}
! wait_for_rosbag_subscriptions bag /topic
test ! -e {sleep_marker.as_posix()!r}
"""
    result = subprocess.run([bash, "--noprofile", "--norc", "-c", shell])
    assert result.returncode == 0


def test_rosbag_builder_and_patch_are_source_provenance_critical():
    text = PROVENANCE.read_text(encoding="utf-8")
    assert '"scripts/3d_nav/build_rosbag2_capture_staging.sh"' in text
    assert '"compat/foxy/rosbag2/0001-wait-for-publisher-qos.patch"' in text
