#!/usr/bin/env bash
set -euo pipefail
umask 077
export LANG=C LC_ALL=C

die()
{
  printf '%s\n' "$*" >&2
  exit 2
}

reject_inherited_git_environment()
{
  local name
  for name in GIT_DIR GIT_WORK_TREE GIT_INDEX_FILE GIT_OBJECT_DIRECTORY \
    GIT_ALTERNATE_OBJECT_DIRECTORIES; do
    test -z "${!name+x}" || die "Inherited Git environment refused: ${name}"
  done
  while IFS='=' read -r name _; do
    case "${name}" in
      GIT_CONFIG_*) die "Inherited Git configuration environment refused: ${name}" ;;
    esac
  done < <(env)
}

reject_symlink_chain()
{
  local path="$1" component current=""
  case "${path}" in
    /*) ;;
    *) die "Path is not absolute: ${path}" ;;
  esac
  IFS='/' read -r -a components <<< "${path#/}"
  for component in "${components[@]}"; do
    test -n "${component}" || continue
    current="${current}/${component}"
    test ! -L "${current}" || die "Symlink path component refused: ${current}"
  done
}

make_private_directory()
{
  local path="$1"
  test ! -L "${path}" || die "Symlink directory refused: ${path}"
  if test ! -e "${path}"; then
    mkdir --mode=700 -- "${path}"
  fi
  test -d "${path}" && test ! -L "${path}" || die "Unsafe directory: ${path}"
}

clean_git()
{
  local -a date_environment=()
  if test -n "${STAGING_GIT_DATE:-}"; then
    date_environment=(
      "GIT_AUTHOR_DATE=${STAGING_GIT_DATE}"
      "GIT_COMMITTER_DATE=${STAGING_GIT_DATE}"
    )
  fi
  env -i HOME="${GIT_HOME}" USER=nvidia LOGNAME=nvidia LANG=C.UTF-8 LC_ALL=C.UTF-8 \
    GIT_CONFIG_NOSYSTEM=1 \
    "${date_environment[@]}" \
    PATH="${CLEAN_GIT_PATH}" git "$@"
}

snapshot_livox_closure()
{
  local output="$1" partial="${1}.partial" paths="${1}.paths" logical resolved resolved_role kind size digest link_text
  if ! find -L "${LIVOX_INSTALL_ROOT}" -type f -print0 > "${paths}"; then return 1; fi
  if ! find "${LIVOX_INSTALL_ROOT}" -type l -print0 >> "${paths}"; then return 1; fi
  if ! {
    printf 'logical_path\tresolved_path\tresolved_role\ttype\tsize_bytes\tsha256\n'
    sort -zu "${paths}" | while IFS= read -r -d '' logical; do
      case "${logical}" in
        *$'\n'*|*$'\t'*) die "Livox closure path contains a control separator" ;;
      esac
      resolved="$(realpath -e -- "${logical}")" || die "dangling Livox symlink: ${logical}"
      case "${resolved}" in
        "${LIVOX_INSTALL_ROOT}"/*) resolved_role=install;;
        "${LIVOX_BUILD_ROOT}"/*) resolved_role=build;;
        "${LIVOX_SOURCE_ROOT}"/*) resolved_role=source;;
        "${FOXY_PREFIX}"/*) resolved_role=foxy;;
        *) die "Livox closure target escaped fixed roots: ${logical} -> ${resolved}" ;;
      esac
      if test -f "${resolved}"; then
        if test -L "${logical}"; then kind="symlink-file"; else kind="regular"; fi
        size="$(stat -Lc '%s' -- "${resolved}")"
        digest="$(sha256sum -- "${resolved}" | cut -d' ' -f1)"
      elif test -L "${logical}" && test -d "${resolved}"; then
        kind="symlink-directory"
        link_text="$(readlink -- "${logical}")"
        size="${#link_text}"
        digest="$(printf '%s' "${link_text}" | sha256sum | cut -d' ' -f1)"
      else
        die "Livox closure entry is not a regular file or symlink: ${logical}"
      fi
      printf '%s\t%s\t%s\t%s\t%s\t%s\n' \
        "${logical#${LIVOX_INSTALL_ROOT}/}" "${resolved}" "${resolved_role}" \
        "${kind}" "${size}" "${digest}"
    done
  } > "${partial}"; then
    return 1
  fi
  if ! find "${paths}" -maxdepth 0 -delete; then return 1; fi
  if ! chmod 600 -- "${partial}"; then return 1; fi
  if ! mv -T -- "${partial}" "${output}"; then return 1; fi
}

snapshot_livox_source()
{
  local output="$1" partial="${1}.partial" logical resolved size digest
  if ! {
    printf 'logical_path\tresolved_path\tsize_bytes\tsha256\n'
    clean_git -C "${LIVOX_SOURCE_ROOT}" ls-files -z \
      | while IFS= read -r -d '' logical; do
        case "${logical}" in *$'\n'*|*$'\t'*) die "Livox source path contains a control separator" ;; esac
        resolved="$(realpath -e -- "${LIVOX_SOURCE_ROOT}/${logical}")" \
          || die "missing Livox tracked source: ${logical}"
        case "${resolved}" in
          "${LIVOX_SOURCE_ROOT}"/*) ;;
          *) die "Livox tracked source escaped clone: ${logical} -> ${resolved}" ;;
        esac
        test -f "${resolved}" || die "Livox tracked source is not a file: ${logical}"
        size="$(stat -Lc '%s' -- "${resolved}")"
        digest="$(sha256sum -- "${resolved}" | cut -d' ' -f1)"
        printf '%s\t%s\t%s\t%s\n' "${logical}" "${resolved}" "${size}" "${digest}"
      done
  } > "${partial}"; then return 1; fi
  chmod 600 -- "${partial}" && mv -T -- "${partial}" "${output}"
}

snapshot_regular_tree()
{
  local root="$1" output="$2" partial="${2}.partial" logical resolved size digest
  if ! {
    printf 'logical_path\tresolved_path\tsize_bytes\tsha256\n'
    if find "${root}" -type l -print -quit | grep -q .; then
      die "Symlink refused in materialized Livox build input"
    fi
    find "${root}" -type f -print0 | LC_ALL=C sort -z \
      | while IFS= read -r -d '' logical; do
        resolved="$(realpath -e -- "${logical}")" || die "missing Livox build input: ${logical}"
        case "${resolved}" in "${root}"/*) ;; *) die "Livox build input escaped private root" ;; esac
        size="$(stat -Lc '%s' -- "${resolved}")"
        digest="$(sha256sum -- "${resolved}" | cut -d' ' -f1)"
        printf '%s\t%s\t%s\t%s\n' "${logical#${root}/}" "${resolved}" "${size}" "${digest}"
      done
  } > "${partial}"; then return 1; fi
  chmod 600 -- "${partial}" && mv -T -- "${partial}" "${output}"
}

snapshot_livox_sdk()
{
  local output="$1" partial="${1}.partial" logical resolved size digest
  if ! {
    printf 'logical_path\tresolved_path\tsize_bytes\tsha256\n'
    for logical in "${LIVOX_SDK_LIBRARY}" \
      "${LIVOX_SDK_INCLUDE}/livox_lidar_api.h" \
      "${LIVOX_SDK_INCLUDE}/livox_lidar_def.h"; do
      resolved="$(realpath -e -- "${logical}")" || die "missing Livox-SDK2 input: ${logical}"
      test -f "${resolved}" || die "Livox-SDK2 input is not a file: ${logical}"
      case "${resolved}" in /usr/local/lib/*|/usr/local/include/*) ;; *) die "Livox-SDK2 input escaped /usr/local" ;; esac
      size="$(stat -Lc '%s' -- "${resolved}")"
      digest="$(sha256sum -- "${resolved}" | cut -d' ' -f1)"
      printf '%s\t%s\t%s\t%s\n' "${logical}" "${resolved}" "${size}" "${digest}"
    done
  } > "${partial}"; then return 1; fi
  chmod 600 -- "${partial}" && mv -T -- "${partial}" "${output}"
}

snapshot_binary_runtime()
{
  local ldd_file="$1" output="$2" partial="${2}.partial" logical resolved size digest
  if ! {
    printf 'logical_path\tresolved_path\tsize_bytes\tsha256\n'
    awk '$2 == "=>" && $3 ~ /^\// {print $3} $1 ~ /^\// {print $1}' "${ldd_file}" \
      | LC_ALL=C sort -u | while IFS= read -r logical; do
        resolved="$(realpath -e -- "${logical}")" || die "ldd target is missing: ${logical}"
        test -f "${resolved}" || die "ldd target is not a regular file: ${logical}"
        size="$(stat -Lc '%s' -- "${resolved}")"
        digest="$(sha256sum -- "${resolved}" | cut -d' ' -f1)"
        printf '%s\t%s\t%s\t%s\n' "${logical}" "${resolved}" "${size}" "${digest}"
      done
  } > "${partial}"; then
    return 1
  fi
  if ! chmod 600 -- "${partial}"; then return 1; fi
  if ! mv -T -- "${partial}" "${output}"; then return 1; fi
}

resolve_livox_component()
{
  local resource="${LIVOX_AMENT_PREFIX}/share/ament_index/resource_index/rclcpp_components/livox_ros_driver2"
  local candidate extra
  local -a lines
  test -f "${resource}" && test ! -L "${resource}" \
    || die "Livox component resource is missing or symlinked"
  mapfile -t lines < "${resource}"
  test "${#lines[@]}" = 1 || die "Livox component resource must contain exactly one entry"
  test "${lines[0]}" = "${LIVOX_COMPONENT_ENTRY_EXPECTED}" \
    || die "Unexpected Livox component resource entry"
  IFS=';' read -r LIVOX_COMPONENT_CLASS LIVOX_COMPONENT_RELATIVE_PATH extra \
    <<< "${lines[0]}"
  test -z "${extra}" || die "Livox component resource has extra fields"
  test "${LIVOX_COMPONENT_CLASS}" = "livox_ros::DriverNode" \
    || die "Unexpected Livox component class"
  test "${LIVOX_COMPONENT_RELATIVE_PATH}" = "lib/liblivox_ros_driver2.so" \
    || die "Unexpected Livox component library path"
  candidate="${LIVOX_AMENT_PREFIX}/${LIVOX_COMPONENT_RELATIVE_PATH}"
  LIVOX_COMPONENT_PATH="$(realpath -e -- "${candidate}")" \
    || die "Livox component library is missing"
  case "${LIVOX_COMPONENT_PATH}" in
    "${LIVOX_AMENT_PREFIX}"/*) ;;
    *) die "Livox component library escaped staging install" ;;
  esac
  test -f "${LIVOX_COMPONENT_PATH}" || die "Livox component is not a regular file"
  LIVOX_COMPONENT_RESOURCE_PATH="${resource}"
}

verify_livox_runtime_linkage()
{
  local node_ldd="$1" node_closure="$2" component_ldd="$3"
  local component_closure="$4" component_needed="$5" sdk_real sdk_soname grep_rc
  if grep -Fq 'not found' "${node_ldd}"; then
    return 1
  else
    grep_rc=$?
    test "${grep_rc}" = 1 || return 1
  fi
  if grep -Fq 'not found' "${component_ldd}"; then
    return 1
  else
    grep_rc=$?
    test "${grep_rc}" = 1 || return 1
  fi
  sdk_real="$(realpath -e -- "${LIVOX_SDK_LIBRARY}")" \
    || die "Livox-SDK2 runtime library is missing"
  if ! awk -F '\t' -v expected="${sdk_real}" \
    'NR > 1 && $2 == expected { found = 1 } END { exit !found }' \
    "${component_closure}"; then return 1; fi
  sdk_soname="$(basename -- "${sdk_real}")"
  if ! grep -Fxq "[${sdk_soname}]" "${component_needed}"; then return 1; fi
  test -s "${node_closure}" && test -s "${component_closure}" || return 1
}

verify_artifact_parent_identity()
{
  test ! -L "${ARTIFACT_PARENT}" \
    && test "$(stat -Lc '%u' -- "${ARTIFACT_PARENT}")" = "${ARTIFACT_PARENT_UID}" \
    && test "$(stat -Lc '%a' -- "${ARTIFACT_PARENT}")" = "${ARTIFACT_PARENT_MODE}" \
    && test "$(stat -Lc '%d:%i' -- "${ARTIFACT_PARENT}")" = "${ARTIFACT_PARENT_DEVICE_INODE}"
}

release_lock()
{
  if test "${LOCK_HELD}" != true; then return 0; fi
  verify_artifact_parent_identity || return 1
  test -d "${LOCK_DIR}" && test ! -L "${LOCK_DIR}" || return 1
  rmdir -- "${LOCK_DIR}" || return 1
  test ! -e "${LOCK_DIR}" && test ! -L "${LOCK_DIR}" || return 1
  LOCK_HELD=false
}

cleanup_private_run()
{
  local resolved
  test -n "${RUN_TMP}" || return 0
  if test ! -e "${RUN_TMP}" && test ! -L "${RUN_TMP}"; then return 0; fi
  test -d "${RUN_TMP}" && test ! -L "${RUN_TMP}" || return 1
  resolved="$(realpath -e -- "${RUN_TMP}")" || return 1
  test "$(dirname -- "${resolved}")" = "${ARTIFACT_PARENT}" || return 1
  case "$(basename -- "${resolved}")" in .fastlio-capture.*) ;; *) return 1 ;; esac
  find "${resolved}" -depth -delete
  test ! -e "${resolved}" && test ! -L "${resolved}"
}

hash_manifest_file()
{
  local path="$1" variable="$2" digest
  if test ! -f "${path}"; then
    printf -v "${variable}" '%s' not-recorded
    return 0
  fi
  if ! digest="$(sha256sum -- "${path}" | cut -d' ' -f1)"; then
    printf -v "${variable}" '%s' hash-error
    return 1
  fi
  printf -v "${variable}" '%s' "${digest}"
}

prepare_manifest_values()
{
  local failed=false
  if ! FINISHED_AT="$(date -u +%Y-%m-%dT%H:%M:%SZ)"; then
    FINISHED_AT=unknown
    failed=true
  fi
  if ! hash_manifest_file "${RUN_TMP}/git-stderr.log" GIT_STDERR_SHA256; then failed=true; fi
  if ! hash_manifest_file "${RUN_TMP}/source-provenance-stderr.log" SOURCE_PROVENANCE_STDERR_SHA256; then failed=true; fi
  if ! hash_manifest_file "${RUN_TMP}/livox-build-environment.txt" LIVOX_BUILD_ENVIRONMENT_SHA256; then failed=true; fi
  if ! hash_manifest_file "${RUN_TMP}/livox-build-output.txt" LIVOX_BUILD_OUTPUT_SHA256; then failed=true; fi
  if ! hash_manifest_file "${RUN_TMP}/livox-binary-ldd.txt" LIVOX_BINARY_LDD_SHA256; then failed=true; fi
  if ! hash_manifest_file "${RUN_TMP}/livox-node-runtime-closure.tsv" LIVOX_NODE_RUNTIME_CLOSURE_SHA256; then failed=true; fi
  if ! hash_manifest_file "${RUN_TMP}/livox-component-ldd.txt" LIVOX_COMPONENT_LDD_SHA256; then failed=true; fi
  if ! hash_manifest_file "${RUN_TMP}/livox-component-runtime-closure.tsv" LIVOX_COMPONENT_RUNTIME_CLOSURE_SHA256; then failed=true; fi
  if ! hash_manifest_file "${RUN_TMP}/livox-component-needed-before.txt" LIVOX_COMPONENT_NEEDED_SHA256; then failed=true; fi
  if ! hash_manifest_file "${RUN_TMP}/build-environment.txt" BUILD_ENVIRONMENT_SHA256; then failed=true; fi
  if ! hash_manifest_file "${RUN_TMP}/build-output.txt" BUILD_OUTPUT_SHA256; then failed=true; fi
  if ! hash_manifest_file "${RUN_TMP}/binary-ldd.txt" BINARY_LDD_SHA256; then failed=true; fi
  if ! hash_manifest_file "${RUN_TMP}/binary-runtime-closure.tsv" BINARY_RUNTIME_CLOSURE_SHA256; then failed=true; fi
  if test -n "${BINARY_PATH}" && test -f "${BINARY_PATH}"; then
    BINARY_MANIFEST_PATH="${BINARY_PATH#${RUN_TMP}}"
    if ! hash_manifest_file "${BINARY_PATH}" BINARY_SHA256; then failed=true; fi
  else
    BINARY_MANIFEST_PATH=not-recorded
    BINARY_SHA256=not-recorded
  fi
  test "${failed}" = false
}

write_final_manifest()
{
  local exit_code="$1" partial="${RUN_TMP}/manifest.partial"
  if ! {
    printf 'status=%s\n' "${RUN_STATUS}"
    printf 'exit_code=%s\n' "${exit_code}"
    printf 'phase=%s\n' "${PHASE}"
    printf 'reason=%s\n' "${REASON}"
    printf 'started_at=%s\n' "${STARTED_AT}"
    printf 'finished_at=%s\n' "${FINISHED_AT}"
    printf 'workspace_root=%s\n' "${WORKSPACE_ROOT}"
    printf 'workspace_commit=%s\n' "${WORKSPACE_COMMIT}"
    printf 'source_archive_path=%s\n' "${SOURCE_ARCHIVE_PATH}"
    printf 'source_archive_size=%s\n' "${SOURCE_ARCHIVE_SIZE}"
    printf 'source_archive_sha256=%s\n' "${SOURCE_ARCHIVE_SHA256}"
    printf 'archive_prefix=%s\n' "${ARCHIVE_PREFIX}"
    printf 'pinned_dependencies_json=%s\n' "${PINNED_DEPENDENCIES_JSON}"
    printf 'source_critical_files_sha256=%s\n' "${SOURCE_CRITICAL_FILES_SHA256}"
    printf 'source_sidecar_sha256=%s\n' "${SOURCE_SIDECAR_SHA256}"
    printf 'provenance_helper_sha256=%s\n' "${PROVENANCE_HELPER_SHA256}"
    printf 'source_provenance_stderr_sha256=%s\n' "${SOURCE_PROVENANCE_STDERR_SHA256}"
    printf 'builder_sha256=%s\n' "${BUILDER_SHA256}"
    printf 'upstream_url=%s\n' "${UPSTREAM_URL}"
    printf 'upstream_commit=%s\n' "${UPSTREAM_COMMIT}"
    printf 'patched_commit=%s\n' "${PATCHED_COMMIT}"
    printf 'source_status=%s\n' "${SOURCE_STATUS}"
    printf 'artifact_parent_uid=%s\n' "${ARTIFACT_PARENT_UID}"
    printf 'artifact_parent_mode=%s\n' "${ARTIFACT_PARENT_MODE}"
    printf 'artifact_parent_device_inode=%s\n' "${ARTIFACT_PARENT_DEVICE_INODE}"
    printf 'livox_upstream_url=%s\n' "${LIVOX_UPSTREAM_URL}"
    printf 'livox_source_commit=%s\n' "${LIVOX_UPSTREAM_COMMIT}"
    printf 'livox_patched_commit=%s\n' "${LIVOX_PATCHED_COMMIT}"
    printf 'livox_source_status=%s\n' "${LIVOX_SOURCE_STATUS}"
    printf 'livox_patch_expected_sha256=%s\n' "${LIVOX_PATCH_SHA256}"
    printf 'livox_patch_observed_sha256=%s\n' "${LIVOX_PATCH_OBSERVED_SHA256}"
    printf 'livox_source_archive_sha256=%s\n' "${LIVOX_SOURCE_ARCHIVE_SHA256}"
    printf 'livox_source_closure_sha256=%s\n' "${LIVOX_SOURCE_CLOSURE_SHA256}"
    printf 'livox_build_input_closure_sha256=%s\n' "${LIVOX_BUILD_INPUT_CLOSURE_SHA256}"
    printf 'livox_install_closure_sha256=%s\n' "${LIVOX_INSTALL_CLOSURE_SHA256}"
    printf 'livox_sdk_closure_sha256=%s\n' "${LIVOX_SDK_CLOSURE_SHA256}"
    printf 'livox_runtime_closure_sha256=%s\n' "${LIVOX_RUNTIME_CLOSURE_SHA256}"
    printf 'livox_build_environment_sha256=%s\n' "${LIVOX_BUILD_ENVIRONMENT_SHA256}"
    printf 'livox_build_output_sha256=%s\n' "${LIVOX_BUILD_OUTPUT_SHA256}"
    printf 'livox_binary_ldd_sha256=%s\n' "${LIVOX_BINARY_LDD_SHA256}"
    printf 'livox_node_runtime_closure_sha256=%s\n' "${LIVOX_NODE_RUNTIME_CLOSURE_SHA256}"
    printf 'livox_component_class=%s\n' "${LIVOX_COMPONENT_CLASS}"
    printf 'livox_component_resource_path=%s\n' "${LIVOX_COMPONENT_RESOURCE_MANIFEST_PATH}"
    printf 'livox_component_resource_sha256=%s\n' "${LIVOX_COMPONENT_RESOURCE_SHA256}"
    printf 'livox_component_path=%s\n' "${LIVOX_COMPONENT_MANIFEST_PATH}"
    printf 'livox_component_sha256=%s\n' "${LIVOX_COMPONENT_SHA256}"
    printf 'livox_component_needed_sha256=%s\n' "${LIVOX_COMPONENT_NEEDED_SHA256}"
    printf 'livox_component_ldd_sha256=%s\n' "${LIVOX_COMPONENT_LDD_SHA256}"
    printf 'livox_component_runtime_closure_sha256=%s\n' "${LIVOX_COMPONENT_RUNTIME_CLOSURE_SHA256}"
    for index in "${!PATCH_FILES[@]}"; do
      printf 'patch_expected_sha256[%s]=%s\n' \
        "${PATCH_FILES[index]##*/}" "${PATCH_SHA256[index]}"
      printf 'patch_observed_sha256[%s]=%s\n' \
        "${PATCH_FILES[index]##*/}" "${PATCH_OBSERVED_SHA256[index]}"
    done
    printf 'clone_patch_stderr_sha256=%s\n' "${GIT_STDERR_SHA256}"
    printf 'build_environment_sha256=%s\n' "${BUILD_ENVIRONMENT_SHA256}"
    printf 'build_output_sha256=%s\n' "${BUILD_OUTPUT_SHA256}"
    printf 'binary_ldd_sha256=%s\n' "${BINARY_LDD_SHA256}"
    printf 'binary_runtime_closure_sha256=%s\n' "${BINARY_RUNTIME_CLOSURE_SHA256}"
    printf 'binary_path=%s\n' "${BINARY_MANIFEST_PATH}"
    printf 'binary_sha256=%s\n' "${BINARY_SHA256}"
  } > "${partial}"; then
    return 1
  fi
  if ! chmod 600 -- "${partial}"; then return 1; fi
  if ! mv -T -- "${partial}" "${RUN_TMP}/manifest.txt"; then return 1; fi
}

publish_run_directory()
{
  test ! -e "${RUN_ROOT}" && test ! -L "${RUN_ROOT}" || return 1
  mv -T --no-clobber "${RUN_TMP}" "${RUN_ROOT}" || return 1
  test ! -e "${RUN_TMP}" && test ! -L "${RUN_TMP}" || return 1
  test -d "${RUN_ROOT}" && test ! -L "${RUN_ROOT}"
}

finalize()
{
  local original_rc=$? original_phase="${PHASE}" final_rc target_was_occupied=false
  trap - EXIT HUP INT TERM
  final_rc="${original_rc}"
  if test "${final_rc}" = 0 && test "${RUN_STATUS}" != success; then
    final_rc=1
    REASON="command-failed-during-${original_phase}"
  elif test "${final_rc}" != 0; then
    REASON="command-failed-during-${original_phase}"
  fi

  if test -n "${RUN_TMP}" && test -d "${RUN_TMP}"; then
    if test -f "${RUN_TMP}/build-output.partial" \
      && ! mv -T -- "${RUN_TMP}/build-output.partial" "${RUN_TMP}/build-output.txt"; then
      final_rc=3
      PHASE=finalize-build-log
      REASON="failed-to-finalize-build-log"
    fi
  fi
  if ! verify_artifact_parent_identity; then
    final_rc=3
    PHASE=finalize-parent-precheck
    REASON="artifact-parent-identity-changed-before-lock-release"
  fi
  if test -e "${RUN_ROOT}" || test -L "${RUN_ROOT}"; then
    target_was_occupied=true
    final_rc=3
    PHASE=finalize-target-selection
    REASON="primary-run-target-occupied"
  fi
  if ! release_lock; then
    final_rc=3
    PHASE=finalize-lock-release
    REASON="private-lock-release-failed"
  fi
  if ! verify_artifact_parent_identity; then
    final_rc=3
    PHASE=finalize-parent-postlock
    REASON="artifact-parent-identity-changed-after-lock-release"
  fi

  if test "${target_was_occupied}" = true; then RUN_ROOT="${FAILURE_ROOT}"; fi
  if test -e "${RUN_ROOT}" || test -L "${RUN_ROOT}"; then
    if ! cleanup_private_run; then printf '%s\n' "Failed to clean private run directory" >&2; fi
    exit 3
  fi
  if ! prepare_manifest_values; then
    final_rc=3
    PHASE=finalize-manifest-values
    REASON="manifest-value-preparation-failed"
  fi
  if ! verify_artifact_parent_identity; then
    final_rc=3
    PHASE=finalize-promotion-precheck
    REASON="artifact-parent-identity-changed-before-promotion"
  fi
  if test "${final_rc}" = 0; then
    RUN_STATUS=success
    PHASE=complete
    REASON=completed
  else
    RUN_STATUS=failure
  fi
  if test -n "${RUN_TMP}" && test -d "${RUN_TMP}"; then
    if ! write_final_manifest "${final_rc}"; then
      if ! cleanup_private_run; then printf '%s\n' "Failed to clean private run directory" >&2; fi
      exit 3
    fi
    if ! publish_run_directory; then
      if ! cleanup_private_run; then printf '%s\n' "Failed to clean private run directory" >&2; fi
      exit 3
    fi
    printf '%s\n' "${RUN_ROOT}"
  fi
  exit "${final_rc}"
}

reject_inherited_git_environment

SCRIPT_DIR_LOGICAL="$(cd -L -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -L)"
SCRIPT_LOGICAL="${SCRIPT_DIR_LOGICAL}/$(basename -- "${BASH_SOURCE[0]}")"
reject_symlink_chain "${SCRIPT_LOGICAL}"
test "$(realpath -e -- "${SCRIPT_LOGICAL}")" = "${SCRIPT_LOGICAL}" || die "Script path is not canonical"

WORKSPACE_LOGICAL="$(cd -L -- "${SCRIPT_DIR_LOGICAL}/../.." && pwd -L)"
reject_symlink_chain "${WORKSPACE_LOGICAL}"
WORKSPACE_ROOT="$(realpath -e -- "${WORKSPACE_LOGICAL}")"
test "${WORKSPACE_ROOT}" = "$(cd -P -- "${WORKSPACE_LOGICAL}" && pwd -P)" || die "Workspace physical path mismatch"
test "${WORKSPACE_ROOT}" = "${WORKSPACE_LOGICAL}" || die "Workspace contains a symlink"
EXPECTED_PARENT="/home/nvidia/Go2_Nav_ws_staging"
WORKSPACE_NAME="$(basename -- "${WORKSPACE_ROOT}")"
WORKSPACE_PARENT="$(dirname -- "${WORKSPACE_ROOT}")"
test "${WORKSPACE_PARENT}" = "${EXPECTED_PARENT}" || die "Refusing FAST-LIO build outside staging parent"
case "${WORKSPACE_NAME}" in 3d-nav-feasibility-*) ;; *) die "Invalid staging name: ${WORKSPACE_NAME}" ;; esac

if test "${1:-}" = --source-provenance && test -n "${2:-}" && test "$#" = 2; then
  SOURCE_SIDECAR="$2"
else
  die "Usage: $0 --source-provenance FILE"
fi
reject_symlink_chain "${SOURCE_SIDECAR}"
SOURCE_SIDECAR="$(realpath -e -- "${SOURCE_SIDECAR}")"
test -f "${SOURCE_SIDECAR}" && test ! -L "${SOURCE_SIDECAR}" \
  || die "Source provenance must be a regular non-symlink file"

UPSTREAM_URL="https://github.com/Ericsii/FAST_LIO_ROS2.git"
UPSTREAM_COMMIT="2fffc570a25d0df172720bac034fbdb6a13d2162"
CLEAN_GIT_PATH="/usr/bin:/bin"
FOXY_PREFIX="/opt/ros/foxy"
LIVOX_UPSTREAM_URL="https://github.com/Livox-SDK/livox_ros_driver2.git"
LIVOX_UPSTREAM_COMMIT="13eb05e4e6dd7a765b934d0c5fd6236676a57b49"
LIVOX_SDK_LIBRARY="/usr/local/lib/liblivox_lidar_sdk_shared.so"
LIVOX_SDK_INCLUDE="/usr/local/include"
LIVOX_COMPONENT_ENTRY_EXPECTED="livox_ros::DriverNode;lib/liblivox_ros_driver2.so"
PROVENANCE_HELPER="${WORKSPACE_ROOT}/scripts/3d_nav/feasibility_provenance.py"
LIVOX_PATCH_FILE="${WORKSPACE_ROOT}/compat/foxy/livox_ros_driver2/0001-mid360s-network.patch"
LIVOX_PATCH_SHA256="4df0f60ec6c93f24614f1c89bf9592404fbb09213b1b488b01a3ed5b9d08c078"
PATCH_FILES=(
  "${WORKSPACE_ROOT}/compat/foxy/fast_lio/0001-foxy-trigger-request.patch"
  "${WORKSPACE_ROOT}/compat/foxy/fast_lio/0002-capture-no-write.patch"
)
PATCH_SHA256=(
  "a602adeb8600ad9567adcae02b71123fe1b316d8f9ecf4062d11a98578d71281"
  "effed14121783757bd798c61126d41a0b30ef5e392992566ca311e2334ddcf35"
)
PATCH_OBSERVED_SHA256=(unknown unknown)

ARTIFACT_ROOT="${WORKSPACE_ROOT}/artifacts"
ARTIFACT_GROUP="${ARTIFACT_ROOT}/3d_nav_feasibility"
ARTIFACT_PARENT="${ARTIFACT_GROUP}/fastlio_capture"
make_private_directory "${ARTIFACT_ROOT}"
make_private_directory "${ARTIFACT_GROUP}"
make_private_directory "${ARTIFACT_PARENT}"
reject_symlink_chain "${ARTIFACT_PARENT}"
test "$(realpath -e -- "${ARTIFACT_PARENT}")" = "${ARTIFACT_PARENT}" || die "Artifact path is not canonical"
ARTIFACT_PARENT_UID="$(stat -Lc '%u' -- "${ARTIFACT_PARENT}")"
ARTIFACT_PARENT_MODE="$(stat -Lc '%a' -- "${ARTIFACT_PARENT}")"
ARTIFACT_PARENT_DEVICE_INODE="$(stat -Lc '%d:%i' -- "${ARTIFACT_PARENT}")"
test "${ARTIFACT_PARENT_UID}" = "$(id -u)" || die "Artifact parent owner mismatch"
test "${ARTIFACT_PARENT_MODE}" = "700" || die "Artifact parent mode must be 0700"

LOCK_DIR="${ARTIFACT_PARENT}/.build.lock"
mkdir --mode=700 "${LOCK_DIR}" 2>/dev/null || die "FAST-LIO staging is locked"
LOCK_HELD=true
RUN_TMP=""
RUN_ROOT=""
FAILURE_ROOT=""
RUN_STATUS=failure
PHASE=initialize
REASON=not-started
STARTED_AT="$(date -u +%Y-%m-%dT%H:%M:%SZ)"
WORKSPACE_COMMIT=unknown
SOURCE_ARCHIVE_PATH=unknown
SOURCE_ARCHIVE_SIZE=unknown
SOURCE_ARCHIVE_SHA256=unknown
ARCHIVE_PREFIX=unknown
PINNED_DEPENDENCIES_JSON=unknown
SOURCE_CRITICAL_FILES_SHA256=unknown
SOURCE_SIDECAR_SHA256=unknown
PROVENANCE_HELPER_SHA256=unknown
BUILDER_SHA256=unknown
LIVOX_PATCHED_COMMIT=unknown
LIVOX_SOURCE_STATUS=unknown
LIVOX_PATCH_OBSERVED_SHA256=unknown
LIVOX_SOURCE_ARCHIVE_SHA256=unknown
LIVOX_SOURCE_CLOSURE_SHA256=unknown
LIVOX_BUILD_INPUT_CLOSURE_SHA256=unknown
LIVOX_INSTALL_CLOSURE_SHA256=unknown
LIVOX_SDK_CLOSURE_SHA256=unknown
LIVOX_RUNTIME_CLOSURE_SHA256=unknown
LIVOX_BUILD_ENVIRONMENT_SHA256=not-recorded
LIVOX_BUILD_OUTPUT_SHA256=not-recorded
LIVOX_BINARY_LDD_SHA256=not-recorded
LIVOX_NODE_RUNTIME_CLOSURE_SHA256=not-recorded
LIVOX_COMPONENT_CLASS=not-recorded
LIVOX_COMPONENT_RELATIVE_PATH=not-recorded
LIVOX_COMPONENT_RESOURCE_PATH=""
LIVOX_COMPONENT_RESOURCE_MANIFEST_PATH=not-recorded
LIVOX_COMPONENT_RESOURCE_SHA256=not-recorded
LIVOX_COMPONENT_PATH=""
LIVOX_COMPONENT_MANIFEST_PATH=not-recorded
LIVOX_COMPONENT_SHA256=not-recorded
LIVOX_COMPONENT_NEEDED_SHA256=not-recorded
LIVOX_COMPONENT_LDD_SHA256=not-recorded
LIVOX_COMPONENT_RUNTIME_CLOSURE_SHA256=not-recorded
PATCHED_COMMIT=unknown
SOURCE_STATUS=unknown
BINARY_PATH=""
FINISHED_AT=unknown
GIT_STDERR_SHA256=not-recorded
SOURCE_PROVENANCE_STDERR_SHA256=not-recorded
BUILD_ENVIRONMENT_SHA256=not-recorded
BUILD_OUTPUT_SHA256=not-recorded
BINARY_LDD_SHA256=not-recorded
BINARY_RUNTIME_CLOSURE_SHA256=not-recorded
BINARY_MANIFEST_PATH=not-recorded
BINARY_SHA256=not-recorded

trap finalize EXIT
trap 'exit 129' HUP
trap 'exit 130' INT
trap 'exit 143' TERM

RUN_TMP="$(mktemp -d --tmpdir="${ARTIFACT_PARENT}" ".fastlio-capture.$(date -u +%Y%m%dT%H%M%SZ)-$$.XXXXXX")"
chmod 700 "${RUN_TMP}"
RUN_TOKEN="${RUN_TMP##*/.fastlio-capture.}"
RUN_ROOT="${ARTIFACT_PARENT}/${RUN_TOKEN}"
FAILURE_ROOT="${ARTIFACT_PARENT}/failure-${RUN_TOKEN}"
test ! -e "${RUN_ROOT}" && test ! -L "${RUN_ROOT}" || die "Run target must be new"
test ! -e "${FAILURE_ROOT}" && test ! -L "${FAILURE_ROOT}" || die "Failure target must be new"
GIT_HOME="${RUN_TMP}/git-home"
mkdir --mode=700 "${GIT_HOME}"
BUILD_HOME="${RUN_TMP}/build-home"
mkdir --mode=700 "${BUILD_HOME}"
GIT_STDERR_LOG="${RUN_TMP}/git-stderr.log"
: > "${GIT_STDERR_LOG}"
SOURCE_ROOT="${RUN_TMP}/src/FAST_LIO_ROS2"
BUILD_ROOT="${RUN_TMP}/build"
INSTALL_ROOT="${RUN_TMP}/install"
LOG_ROOT="${RUN_TMP}/log"
LIVOX_SOURCE_ROOT="${RUN_TMP}/src/livox_ros_driver2"
LIVOX_BUILD_SOURCE_ROOT="${RUN_TMP}/livox_ws/src/livox_ros_driver2"
LIVOX_BUILD_ROOT="${RUN_TMP}/livox-build"
LIVOX_INSTALL_ROOT="${RUN_TMP}/livox-install"
LIVOX_LOG_ROOT="${RUN_TMP}/livox-log"
LIVOX_PREFIX="${LIVOX_INSTALL_ROOT}"
LIVOX_AMENT_PREFIX="${LIVOX_INSTALL_ROOT}/livox_ros_driver2"

PHASE=source-provenance
test -f "${SOURCE_SIDECAR}" && test ! -L "${SOURCE_SIDECAR}" || die "Source archive sidecar missing or symlinked"
test -f "${PROVENANCE_HELPER}" && test ! -L "${PROVENANCE_HELPER}" || die "Source provenance helper missing or symlinked"
test ! -e "${WORKSPACE_ROOT}/.git" && test ! -L "${WORKSPACE_ROOT}/.git" || die "Builder requires an exported source archive"
BUILDER_SHA256="$(sha256sum -- "${SCRIPT_LOGICAL}" | cut -d' ' -f1)"
SOURCE_SIDECAR_SHA256="$(sha256sum -- "${SOURCE_SIDECAR}" | cut -d' ' -f1)"
PROVENANCE_HELPER_SHA256="$(sha256sum -- "${PROVENANCE_HELPER}" | cut -d' ' -f1)"
env -i HOME="${GIT_HOME}" PATH=/usr/bin:/bin LANG=C.UTF-8 LC_ALL=C.UTF-8 \
  python3 "${PROVENANCE_HELPER}" validate-source \
  --source-root "${WORKSPACE_ROOT}" --source-provenance "${SOURCE_SIDECAR}" \
  2> "${RUN_TMP}/source-provenance-stderr.log"
env -i PATH=/usr/bin:/bin LANG=C.UTF-8 LC_ALL=C.UTF-8 \
  python3 - "${SOURCE_SIDECAR}" > "${RUN_TMP}/source-provenance-values.txt" <<'PY'
import json
import sys
from pathlib import Path

sidecar_path = Path(sys.argv[1])
data = json.loads(sidecar_path.read_text(encoding="utf-8"))
archive = data["source_archive"]
files_json = json.dumps(data["files"], sort_keys=True, separators=(",", ":"))
import hashlib
values = (
    data["workspace_commit"], archive["path"], str(archive["size"]),
    archive["sha256"], data["archive_prefix"],
    json.dumps(data["dependencies"], sort_keys=True, separators=(",", ":")),
    hashlib.sha256(files_json.encode()).hexdigest(),
)
print("\n".join(values))
PY
mapfile -t source_values < "${RUN_TMP}/source-provenance-values.txt"
test "${#source_values[@]}" = 7
WORKSPACE_COMMIT="${source_values[0]}"
SOURCE_ARCHIVE_PATH="${source_values[1]}"
SOURCE_ARCHIVE_SIZE="${source_values[2]}"
SOURCE_ARCHIVE_SHA256="${source_values[3]}"
ARCHIVE_PREFIX="${source_values[4]}"
PINNED_DEPENDENCIES_JSON="${source_values[5]}"
SOURCE_CRITICAL_FILES_SHA256="${source_values[6]}"

PHASE=validate-inputs
for index in "${!PATCH_FILES[@]}"; do
  patch_file="${PATCH_FILES[index]}"
  reject_symlink_chain "${patch_file}"
  test -f "${patch_file}"
  PATCH_OBSERVED_SHA256[index]="$(sha256sum -- "${patch_file}" | cut -d' ' -f1)"
  test "${PATCH_OBSERVED_SHA256[index]}" = "${PATCH_SHA256[index]}"
done

reject_symlink_chain "${FOXY_PREFIX}"
test -f "${FOXY_PREFIX}/setup.bash"
reject_symlink_chain "${LIVOX_PATCH_FILE}"
reject_symlink_chain "$(dirname -- "${LIVOX_SDK_LIBRARY}")"
reject_symlink_chain "${LIVOX_SDK_INCLUDE}"
test -f "${LIVOX_PATCH_FILE}"
LIVOX_PATCH_OBSERVED_SHA256="$(sha256sum -- "${LIVOX_PATCH_FILE}" | cut -d' ' -f1)"
test "${LIVOX_PATCH_OBSERVED_SHA256}" = "${LIVOX_PATCH_SHA256}"
snapshot_livox_sdk "${RUN_TMP}/livox-sdk-closure-before.tsv"
LIVOX_SDK_CLOSURE_SHA256="$(sha256sum -- \
  "${RUN_TMP}/livox-sdk-closure-before.tsv" | cut -d' ' -f1)"

PHASE=clone-and-patch-livox
mkdir --mode=700 -p "$(dirname -- "${LIVOX_SOURCE_ROOT}")"
clean_git clone --no-checkout "${LIVOX_UPSTREAM_URL}" "${LIVOX_SOURCE_ROOT}" \
  2>> "${GIT_STDERR_LOG}"
clean_git -C "${LIVOX_SOURCE_ROOT}" checkout --detach "${LIVOX_UPSTREAM_COMMIT}" \
  2>> "${GIT_STDERR_LOG}"
test "$(clean_git -C "${LIVOX_SOURCE_ROOT}" rev-parse HEAD 2>> "${GIT_STDERR_LOG}")" \
  = "${LIVOX_UPSTREAM_COMMIT}"
test -z "$(clean_git -C "${LIVOX_SOURCE_ROOT}" status --porcelain --untracked-files=all \
  2>> "${GIT_STDERR_LOG}")"
clean_git -C "${LIVOX_SOURCE_ROOT}" apply --check --ignore-space-change \
  "${LIVOX_PATCH_FILE}" 2>> "${GIT_STDERR_LOG}"
clean_git -C "${LIVOX_SOURCE_ROOT}" apply --index --ignore-space-change \
  "${LIVOX_PATCH_FILE}" 2>> "${GIT_STDERR_LOG}"
LIVOX_COMMIT_EPOCH="$(clean_git -C "${LIVOX_SOURCE_ROOT}" show -s --format=%ct \
  "${LIVOX_UPSTREAM_COMMIT}" 2>> "${GIT_STDERR_LOG}")"
STAGING_GIT_DATE="@${LIVOX_COMMIT_EPOCH}" clean_git -C "${LIVOX_SOURCE_ROOT}" \
  -c user.name='Codex staging builder' \
  -c user.email='staging@localhost' commit --quiet \
  -m "Apply $(basename -- "${LIVOX_PATCH_FILE}")" 2>> "${GIT_STDERR_LOG}"
clean_git -C "${LIVOX_SOURCE_ROOT}" merge-base --is-ancestor \
  "${LIVOX_UPSTREAM_COMMIT}" HEAD 2>> "${GIT_STDERR_LOG}"
clean_git -C "${LIVOX_SOURCE_ROOT}" diff --check \
  "${LIVOX_UPSTREAM_COMMIT}..HEAD" 2>> "${GIT_STDERR_LOG}"
LIVOX_PATCHED_COMMIT="$(clean_git -C "${LIVOX_SOURCE_ROOT}" rev-parse HEAD \
  2>> "${GIT_STDERR_LOG}")"
test -z "$(clean_git -C "${LIVOX_SOURCE_ROOT}" status --porcelain \
  --untracked-files=all 2>> "${GIT_STDERR_LOG}")"
LIVOX_SOURCE_STATUS=clean
grep -Fq '"host_ip"        : "192.168.1.5"' \
  "${LIVOX_SOURCE_ROOT}/config/MID360s_config.json"
grep -Fq '"ip" : "192.168.1.158"' \
  "${LIVOX_SOURCE_ROOT}/config/MID360s_config.json"
snapshot_livox_source "${RUN_TMP}/livox-source-closure-before.tsv"
LIVOX_SOURCE_CLOSURE_SHA256="$(sha256sum -- \
  "${RUN_TMP}/livox-source-closure-before.tsv" | cut -d' ' -f1)"
clean_git -C "${LIVOX_SOURCE_ROOT}" archive --format=tar \
  --output="${RUN_TMP}/livox-source.tar" HEAD 2>> "${GIT_STDERR_LOG}"
LIVOX_SOURCE_ARCHIVE_SHA256="$(sha256sum -- "${RUN_TMP}/livox-source.tar" | cut -d' ' -f1)"
mkdir --mode=700 -p "${LIVOX_BUILD_SOURCE_ROOT}"
tar -xf "${RUN_TMP}/livox-source.tar" -C "${LIVOX_BUILD_SOURCE_ROOT}"
cp -- "${LIVOX_BUILD_SOURCE_ROOT}/package_ROS2.xml" \
  "${LIVOX_BUILD_SOURCE_ROOT}/package.xml"
cp -a -- "${LIVOX_BUILD_SOURCE_ROOT}/launch_ROS2" \
  "${LIVOX_BUILD_SOURCE_ROOT}/launch"
cmp -s "${LIVOX_BUILD_SOURCE_ROOT}/package_ROS2.xml" \
  "${LIVOX_BUILD_SOURCE_ROOT}/package.xml"
snapshot_regular_tree "${LIVOX_BUILD_SOURCE_ROOT}" \
  "${RUN_TMP}/livox-build-input-closure-before.tsv"
LIVOX_BUILD_INPUT_CLOSURE_SHA256="$(sha256sum -- \
  "${RUN_TMP}/livox-build-input-closure-before.tsv" | cut -d' ' -f1)"

PHASE=build-livox
env -i HOME="${BUILD_HOME}" USER=nvidia LOGNAME=nvidia LANG=C LC_ALL=C \
  PATH=/opt/ros/foxy/bin:/usr/local/bin:/usr/bin:/bin \
  FOXY_PREFIX="${FOXY_PREFIX}" LIVOX_BUILD_SOURCE_ROOT="${LIVOX_BUILD_SOURCE_ROOT}" \
  LIVOX_BUILD_ROOT="${LIVOX_BUILD_ROOT}" LIVOX_INSTALL_ROOT="${LIVOX_INSTALL_ROOT}" \
  LIVOX_LOG_ROOT="${LIVOX_LOG_ROOT}" LIVOX_SDK_LIBRARY="${LIVOX_SDK_LIBRARY}" \
  LIVOX_SDK_INCLUDE="${LIVOX_SDK_INCLUDE}" RUN_TMP="${RUN_TMP}" \
  bash --noprofile --norc -c '
    set -euo pipefail
    for name in AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH PYTHONPATH; do
      test -z "${!name+x}"
    done
    set +u
    source "${FOXY_PREFIX}/setup.bash"
    set -u
    test "${AMENT_PREFIX_PATH}" = "${FOXY_PREFIX}"
    env | LC_ALL=C sort > "${RUN_TMP}/livox-build-environment.txt"
    colcon --log-base "${LIVOX_LOG_ROOT}" build \
      --base-paths "${LIVOX_BUILD_SOURCE_ROOT}" --build-base "${LIVOX_BUILD_ROOT}" \
      --install-base "${LIVOX_INSTALL_ROOT}" --packages-select livox_ros_driver2 \
      --event-handlers console_direct+ \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
      -DROS_EDITION=ROS2 -DDISTRO_ROS= \
      -DLIVOX_LIDAR_SDK_LIBRARY=${LIVOX_SDK_LIBRARY} \
      -DLIVOX_LIDAR_SDK_INCLUDE_DIR=${LIVOX_SDK_INCLUDE} \
      -DCMAKE_FIND_USE_PACKAGE_REGISTRY=FALSE \
      -DCMAKE_FIND_PACKAGE_NO_PACKAGE_REGISTRY=TRUE \
      -DCMAKE_EXPORT_NO_PACKAGE_REGISTRY=TRUE
  ' 2>&1 | tee "${RUN_TMP}/livox-build-output.txt"
test -f "${LIVOX_PREFIX}/local_setup.bash"
LIVOX_BINARY_PATH="${LIVOX_AMENT_PREFIX}/lib/livox_ros_driver2/livox_ros_driver2_node"
test -x "${LIVOX_BINARY_PATH}"
resolve_livox_component
LIVOX_COMPONENT_RESOURCE_MANIFEST_PATH="${LIVOX_COMPONENT_RESOURCE_PATH#${RUN_TMP}}"
LIVOX_COMPONENT_RESOURCE_SHA256="$(sha256sum -- \
  "${LIVOX_COMPONENT_RESOURCE_PATH}" | cut -d' ' -f1)"
LIVOX_COMPONENT_MANIFEST_PATH="${LIVOX_COMPONENT_PATH#${RUN_TMP}}"
LIVOX_COMPONENT_SHA256="$(sha256sum -- "${LIVOX_COMPONENT_PATH}" | cut -d' ' -f1)"
readelf -d "${LIVOX_COMPONENT_PATH}" | awk '/\(NEEDED\)/ {print $NF}' \
  | LC_ALL=C sort > "${RUN_TMP}/livox-component-needed-before.txt"
chmod 600 "${RUN_TMP}/livox-component-needed-before.txt"
LIVOX_COMPONENT_NEEDED_SHA256="$(sha256sum -- \
  "${RUN_TMP}/livox-component-needed-before.txt" | cut -d' ' -f1)"
env -i HOME="${BUILD_HOME}" USER=nvidia LOGNAME=nvidia LANG=C LC_ALL=C \
  PATH=/opt/ros/foxy/bin:/usr/bin:/bin FOXY_PREFIX="${FOXY_PREFIX}" \
  LIVOX_PREFIX="${LIVOX_PREFIX}" LIVOX_BINARY_PATH="${LIVOX_BINARY_PATH}" \
  LIVOX_COMPONENT_PATH="${LIVOX_COMPONENT_PATH}" RUN_TMP="${RUN_TMP}" \
  bash --noprofile --norc -c '
    set -euo pipefail
    set +u
    source "${FOXY_PREFIX}/setup.bash"
    source "${LIVOX_PREFIX}/local_setup.bash"
    set -u
    ldd "${LIVOX_BINARY_PATH}"
    ldd "${LIVOX_COMPONENT_PATH}" > "${RUN_TMP}/livox-component-ldd.txt"
  ' > "${RUN_TMP}/livox-binary-ldd.txt"
snapshot_binary_runtime "${RUN_TMP}/livox-binary-ldd.txt" \
  "${RUN_TMP}/livox-node-runtime-closure.tsv"
snapshot_binary_runtime "${RUN_TMP}/livox-component-ldd.txt" \
  "${RUN_TMP}/livox-component-runtime-closure.tsv"
verify_livox_runtime_linkage "${RUN_TMP}/livox-binary-ldd.txt" \
  "${RUN_TMP}/livox-node-runtime-closure.tsv" \
  "${RUN_TMP}/livox-component-ldd.txt" \
  "${RUN_TMP}/livox-component-runtime-closure.tsv" \
  "${RUN_TMP}/livox-component-needed-before.txt"
snapshot_livox_closure "${RUN_TMP}/livox-install-closure-before.tsv"
LIVOX_INSTALL_CLOSURE_SHA256="$(sha256sum -- \
  "${RUN_TMP}/livox-install-closure-before.tsv" | cut -d' ' -f1)"
LIVOX_RUNTIME_CLOSURE_SHA256="$(sha256sum -- \
  "${RUN_TMP}/livox-component-runtime-closure.tsv" | cut -d' ' -f1)"

PHASE=clone-and-patch
mkdir --mode=700 -p "${RUN_TMP}/src"
clean_git clone --recurse-submodules "${UPSTREAM_URL}" "${SOURCE_ROOT}" 2>> "${GIT_STDERR_LOG}"
clean_git -C "${SOURCE_ROOT}" checkout --detach "${UPSTREAM_COMMIT}" 2>> "${GIT_STDERR_LOG}"
clean_git -C "${SOURCE_ROOT}" submodule update --init --recursive 2>> "${GIT_STDERR_LOG}"
test "$(clean_git -C "${SOURCE_ROOT}" rev-parse HEAD 2>> "${GIT_STDERR_LOG}")" = "${UPSTREAM_COMMIT}"
test -z "$(clean_git -C "${SOURCE_ROOT}" status --porcelain --ignore-submodules=none 2>> "${GIT_STDERR_LOG}")"
FAST_COMMIT_EPOCH="$(clean_git -C "${SOURCE_ROOT}" show -s --format=%ct \
  "${UPSTREAM_COMMIT}" 2>> "${GIT_STDERR_LOG}")"
for index in "${!PATCH_FILES[@]}"; do
  patch_file="${PATCH_FILES[index]}"
  clean_git -C "${SOURCE_ROOT}" apply --check --ignore-space-change "${patch_file}" 2>> "${GIT_STDERR_LOG}"
  clean_git -C "${SOURCE_ROOT}" apply --index --ignore-space-change "${patch_file}" 2>> "${GIT_STDERR_LOG}"
  STAGING_GIT_DATE="@${FAST_COMMIT_EPOCH}" clean_git -C "${SOURCE_ROOT}" \
    -c user.name='Codex staging builder' \
    -c user.email='staging@localhost' commit --quiet \
    -m "Apply $(basename -- "${patch_file}")" 2>> "${GIT_STDERR_LOG}"
done
clean_git -C "${SOURCE_ROOT}" merge-base --is-ancestor "${UPSTREAM_COMMIT}" HEAD 2>> "${GIT_STDERR_LOG}"
test -z "$(clean_git -C "${SOURCE_ROOT}" status --porcelain --ignore-submodules=none 2>> "${GIT_STDERR_LOG}")"
clean_git -C "${SOURCE_ROOT}" diff --check "${UPSTREAM_COMMIT}..HEAD" 2>> "${GIT_STDERR_LOG}"
PATCHED_COMMIT="$(clean_git -C "${SOURCE_ROOT}" rev-parse HEAD 2>> "${GIT_STDERR_LOG}")"
SOURCE_STATUS=clean
grep -Fq 'runtime_pos_log_enable: false' "${SOURCE_ROOT}/config/mid360.yaml"
grep -Fq 'path_en: false' "${SOURCE_ROOT}/config/mid360.yaml"
grep -Fq 'effect_map_en: false' "${SOURCE_ROOT}/config/mid360.yaml"
grep -Fq 'map_en: false' "${SOURCE_ROOT}/config/mid360.yaml"
grep -Fq 'pcd_save_en: false' "${SOURCE_ROOT}/config/mid360.yaml"
for forced_value in runtime_pos_log pcd_save_en map_pub_en path_en effect_pub_en; do
  grep -Fq "${forced_value} = false;" "${SOURCE_ROOT}/src/laserMapping.cpp"
done

PHASE=build
env -i HOME="${BUILD_HOME}" USER=nvidia LOGNAME=nvidia LANG=C LC_ALL=C \
  PATH=/opt/ros/foxy/bin:/usr/local/cuda/bin:/usr/bin:/bin \
  FOXY_PREFIX="${FOXY_PREFIX}" LIVOX_PREFIX="${LIVOX_PREFIX}" \
  LIVOX_AMENT_PREFIX="${LIVOX_AMENT_PREFIX}" SOURCE_ROOT="${SOURCE_ROOT}" \
  BUILD_ROOT="${BUILD_ROOT}" INSTALL_ROOT="${INSTALL_ROOT}" LOG_ROOT="${LOG_ROOT}" \
  RUN_TMP="${RUN_TMP}" bash --noprofile --norc -c '
    set -euo pipefail
    for name in AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH PYTHONPATH; do
      test -z "${!name+x}"
    done
    set +u
    source "${FOXY_PREFIX}/setup.bash"
    source "${LIVOX_PREFIX}/local_setup.bash"
    set -u
    test "${AMENT_PREFIX_PATH}" = "${LIVOX_AMENT_PREFIX}:${FOXY_PREFIX}"
    env | LC_ALL=C sort > "${RUN_TMP}/build-environment.txt"
    colcon --log-base "${LOG_ROOT}" build \
      --base-paths "${SOURCE_ROOT}" --build-base "${BUILD_ROOT}" \
      --install-base "${INSTALL_ROOT}" --packages-select fast_lio \
      --event-handlers console_direct+ \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
      -DCMAKE_FIND_USE_PACKAGE_REGISTRY=FALSE \
      -DCMAKE_FIND_PACKAGE_NO_PACKAGE_REGISTRY=TRUE \
      -DCMAKE_EXPORT_NO_PACKAGE_REGISTRY=TRUE
  ' 2>&1 | tee "${RUN_TMP}/build-output.partial"
mv -T -- "${RUN_TMP}/build-output.partial" "${RUN_TMP}/build-output.txt"

PHASE=verify
test -z "$(clean_git -C "${SOURCE_ROOT}" status --porcelain --ignore-submodules=none 2>> "${GIT_STDERR_LOG}")"
SOURCE_STATUS=clean
test -z "$(clean_git -C "${LIVOX_SOURCE_ROOT}" status --porcelain \
  --untracked-files=all 2>> "${GIT_STDERR_LOG}")"
LIVOX_SOURCE_STATUS=clean
BINARY_PATH="${INSTALL_ROOT}/fast_lio/lib/fast_lio/fastlio_mapping"
test -x "${BINARY_PATH}"
env -i HOME="${BUILD_HOME}" USER=nvidia LOGNAME=nvidia LANG=C LC_ALL=C \
  PATH=/opt/ros/foxy/bin:/usr/bin:/bin FOXY_PREFIX="${FOXY_PREFIX}" \
  LIVOX_PREFIX="${LIVOX_PREFIX}" BINARY_PATH="${BINARY_PATH}" \
  bash --noprofile --norc -c '
    set -euo pipefail
    set +u
    source "${FOXY_PREFIX}/setup.bash"
    source "${LIVOX_PREFIX}/local_setup.bash"
    set -u
    ldd "${BINARY_PATH}"
  ' > "${RUN_TMP}/binary-ldd.partial"
! grep -Fq 'not found' "${RUN_TMP}/binary-ldd.partial"
mv -T -- "${RUN_TMP}/binary-ldd.partial" "${RUN_TMP}/binary-ldd.txt"
snapshot_binary_runtime "${RUN_TMP}/binary-ldd.txt" "${RUN_TMP}/binary-runtime-closure.tsv"
grep -Eq "${LIVOX_AMENT_PREFIX}|${LIVOX_BUILD_ROOT}" "${RUN_TMP}/binary-runtime-closure.tsv"
snapshot_livox_source "${RUN_TMP}/livox-source-closure-after.tsv"
snapshot_regular_tree "${LIVOX_BUILD_SOURCE_ROOT}" \
  "${RUN_TMP}/livox-build-input-closure-after.tsv"
snapshot_livox_closure "${RUN_TMP}/livox-install-closure-after.tsv"
snapshot_livox_sdk "${RUN_TMP}/livox-sdk-closure-after.tsv"
LIVOX_COMPONENT_PATH_BEFORE="${LIVOX_COMPONENT_PATH}"
LIVOX_COMPONENT_CLASS_BEFORE="${LIVOX_COMPONENT_CLASS}"
LIVOX_COMPONENT_RELATIVE_PATH_BEFORE="${LIVOX_COMPONENT_RELATIVE_PATH}"
resolve_livox_component
test "${LIVOX_COMPONENT_PATH}" = "${LIVOX_COMPONENT_PATH_BEFORE}"
test "${LIVOX_COMPONENT_CLASS}" = "${LIVOX_COMPONENT_CLASS_BEFORE}"
test "${LIVOX_COMPONENT_RELATIVE_PATH}" = "${LIVOX_COMPONENT_RELATIVE_PATH_BEFORE}"
test "$(sha256sum -- "${LIVOX_COMPONENT_RESOURCE_PATH}" | cut -d' ' -f1)" \
  = "${LIVOX_COMPONENT_RESOURCE_SHA256}"
test "$(sha256sum -- "${LIVOX_COMPONENT_PATH}" | cut -d' ' -f1)" \
  = "${LIVOX_COMPONENT_SHA256}"
readelf -d "${LIVOX_COMPONENT_PATH}" | awk '/\(NEEDED\)/ {print $NF}' \
  | LC_ALL=C sort > "${RUN_TMP}/livox-component-needed-after.txt"
chmod 600 "${RUN_TMP}/livox-component-needed-after.txt"
cmp -s "${RUN_TMP}/livox-component-needed-before.txt" \
  "${RUN_TMP}/livox-component-needed-after.txt"
test "$(sha256sum -- "${RUN_TMP}/livox-component-needed-after.txt" | cut -d' ' -f1)" \
  = "${LIVOX_COMPONENT_NEEDED_SHA256}"
cmp -s "${RUN_TMP}/livox-source-closure-before.tsv" \
  "${RUN_TMP}/livox-source-closure-after.tsv"
cmp -s "${RUN_TMP}/livox-build-input-closure-before.tsv" \
  "${RUN_TMP}/livox-build-input-closure-after.tsv"
cmp -s "${RUN_TMP}/livox-install-closure-before.tsv" \
  "${RUN_TMP}/livox-install-closure-after.tsv"
cmp -s "${RUN_TMP}/livox-sdk-closure-before.tsv" \
  "${RUN_TMP}/livox-sdk-closure-after.tsv"
test "$(sha256sum -- "${RUN_TMP}/livox-source-closure-after.tsv" | cut -d' ' -f1)" \
  = "${LIVOX_SOURCE_CLOSURE_SHA256}"
test "$(sha256sum -- "${RUN_TMP}/livox-build-input-closure-after.tsv" | cut -d' ' -f1)" \
  = "${LIVOX_BUILD_INPUT_CLOSURE_SHA256}"
test "$(sha256sum -- "${RUN_TMP}/livox-install-closure-after.tsv" | cut -d' ' -f1)" \
  = "${LIVOX_INSTALL_CLOSURE_SHA256}"
test "$(sha256sum -- "${RUN_TMP}/livox-sdk-closure-after.tsv" | cut -d' ' -f1)" \
  = "${LIVOX_SDK_CLOSURE_SHA256}"
test "$(sha256sum -- "${SCRIPT_LOGICAL}" | cut -d' ' -f1)" = "${BUILDER_SHA256}"
test "$(sha256sum -- "${SOURCE_SIDECAR}" | cut -d' ' -f1)" = "${SOURCE_SIDECAR_SHA256}"
test "$(sha256sum -- "${PROVENANCE_HELPER}" | cut -d' ' -f1)" = "${PROVENANCE_HELPER_SHA256}"
for index in "${!PATCH_FILES[@]}"; do
  test "$(sha256sum -- "${PATCH_FILES[index]}" | cut -d' ' -f1)" \
    = "${PATCH_OBSERVED_SHA256[index]}"
done
test "$(sha256sum -- "${LIVOX_PATCH_FILE}" | cut -d' ' -f1)" \
  = "${LIVOX_PATCH_OBSERVED_SHA256}"
verify_artifact_parent_identity
RUN_STATUS=success
PHASE=complete
