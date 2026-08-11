#!/usr/bin/env bash
set -Eeuo pipefail
umask 077
export LANG=C LC_ALL=C
export PATH=/usr/local/cuda/bin:/usr/bin:/bin

die()
{
  printf '%s\n' "$*" >&2
  exit 2
}

reject_git_environment()
{
  local name
  for name in GIT_DIR GIT_WORK_TREE GIT_INDEX_FILE GIT_OBJECT_DIRECTORY \
    GIT_ALTERNATE_OBJECT_DIRECTORIES; do
    test -z "${!name+x}" || die "Inherited Git environment refused: ${name}"
  done
  while IFS='=' read -r name _; do
    case "${name}" in GIT_CONFIG_*) die "Inherited Git environment refused: ${name}";; esac
  done < <(env)
}

reject_symlink_chain()
{
  local path="$1" component current=""
  case "${path}" in /*) ;; *) die "Path is not absolute: ${path}";; esac
  IFS='/' read -r -a components <<< "${path#/}"
  for component in "${components[@]}"; do
    test -n "${component}" || continue
    current="${current}/${component}"
    test ! -L "${current}" || die "Symlink path component refused: ${current}"
  done
}

clean_git()
{
  env -i HOME="${PRIVATE_HOME}" USER=nvidia LOGNAME=nvidia LANG=C LC_ALL=C \
    GIT_CONFIG_NOSYSTEM=1 PATH=/usr/bin:/bin git "$@"
}

snapshot_source()
{
  local output="$1" relative absolute size digest
  {
    printf 'relative_path\tsize_bytes\tsha256\n'
    clean_git -C "${SOURCE_ROOT}" ls-files -z | sort -z \
      | while IFS= read -r -d '' relative; do
        absolute="$(realpath -e -- "${SOURCE_ROOT}/${relative}")"
        case "${absolute}" in "${SOURCE_ROOT}"/*) ;; *) die "Source escaped clone";; esac
        test -f "${absolute}" && test ! -L "${absolute}" || die "Invalid source file"
        size="$(stat -Lc '%s' -- "${absolute}")"
        digest="$(sha256sum -- "${absolute}" | cut -d' ' -f1)"
        printf '%s\t%s\t%s\n' "${relative}" "${size}" "${digest}"
      done
  } > "${output}.partial"
  chmod 600 -- "${output}.partial"
  mv -T -- "${output}.partial" "${output}"
}

reject_unresolved_ldd()
{
  local file="$1" rc
  if grep -Fq 'not found' "${file}"; then
    return 1
  else
    rc=$?
  fi
  test "${rc}" = 1
}

require_exact_ldd_target()
{
  local file="$1" expected="$2"
  awk -v expected="${expected}" \
    '$2 == "=>" && $3 == expected {found = 1} END {exit found ? 0 : 1}' "${file}"
}

validate_fixed_runtime_directory()
{
  local candidate="$1" expected="$2" expected_uid="$3"
  local canonical permissions
  test "${candidate}" = "${expected}" || return 1
  test -d "${candidate}" && test ! -L "${candidate}" || return 1
  canonical="$(realpath -e -- "${candidate}")" || return 1
  test "${canonical}" = "${expected}" || return 1
  test "$(stat -Lc '%u' -- "${candidate}")" = "${expected_uid}" || return 1
  permissions="$(stat -Lc '%a' -- "${candidate}")" || return 1
  [[ "${permissions}" =~ ^[0-7]{3,4}$ ]] || return 1
  test "$((8#${permissions} & 0022))" = 0
}

validate_fixed_runtime_file()
{
  local candidate="$1" expected="$2" expected_uid="$3" expected_sha256="$4"
  local canonical permissions observed_sha256
  test "${candidate}" = "${expected}" || return 1
  test -f "${candidate}" && test ! -L "${candidate}" || return 1
  canonical="$(realpath -e -- "${candidate}")" || return 1
  test "${canonical}" = "${expected}" || return 1
  test "$(stat -Lc '%u' -- "${candidate}")" = "${expected_uid}" || return 1
  permissions="$(stat -Lc '%a' -- "${candidate}")" || return 1
  [[ "${permissions}" =~ ^[0-7]{3,4}$ ]] || return 1
  test "$((8#${permissions} & 0022))" = 0 || return 1
  observed_sha256="$(sha256sum -- "${candidate}" | cut -d' ' -f1)" || return 1
  test "${observed_sha256}" = "${expected_sha256}"
}

published_path()
{
  local value="$1" destination="$2"
  case "${value}" in
    "${RUN_TMP}"/*) printf '%s/%s' "${destination}" "${value#${RUN_TMP}/}";;
    *) printf '%s' "${value}";;
  esac
}

write_manifest()
{
  local target="$1" final_status="$2" final_reason="$3" destination="$4"
  {
    printf 'status=%s\n' "${final_status}"
    printf 'phase=%s\n' "${PHASE}"
    printf 'reason=%s\n' "${final_reason}"
    printf 'workspace_commit=%s\n' "${WORKSPACE_COMMIT}"
    printf 'source_sidecar_sha256=%s\n' "${SOURCE_SIDECAR_SHA256}"
    printf 'source_archive_path=%s\n' "${SOURCE_ARCHIVE_PATH}"
    printf 'source_archive_size=%s\n' "${SOURCE_ARCHIVE_SIZE}"
    printf 'source_archive_sha256=%s\n' "${SOURCE_ARCHIVE_SHA256}"
    printf 'source_archive_prefix=%s\n' "${SOURCE_ARCHIVE_PREFIX}"
    printf 'source_dependencies_sha256=%s\n' "${SOURCE_DEPENDENCIES_SHA256}"
    printf 'source_critical_files_sha256=%s\n' "${SOURCE_CRITICAL_FILES_SHA256}"
    printf 'builder_sha256=%s\n' "${BUILDER_SHA256}"
    printf 'upstream_url=%s\n' "${UPSTREAM_URL}"
    printf 'upstream_tag=%s\n' "${UPSTREAM_TAG}"
    printf 'upstream_commit=%s\n' "${UPSTREAM_COMMIT}"
    printf 'patch_sha256=%s\n' "${PATCH_OBSERVED_SHA256}"
    printf 'patched_commit=%s\n' "${PATCHED_COMMIT}"
    printf 'source_closure_sha256=%s\n' "${SOURCE_CLOSURE_SHA256}"
    printf 'build_environment_sha256=%s\n' "${BUILD_ENVIRONMENT_SHA256}"
    printf 'build_log_sha256=%s\n' "${BUILD_LOG_SHA256}"
    printf 'foxy_arch_library_dir=%s\n' "${FOXY_ARCH_LIBRARY_DIR}"
    printf 'foxy_arch_library_dir_identity=%s\n' "${FOXY_ARCH_LIBRARY_DIR_IDENTITY}"
    printf 'foxy_console_bridge_library=%s\n' "${FOXY_CONSOLE_BRIDGE_LIBRARY}"
    printf 'foxy_console_bridge_library_sha256=%s\n' \
      "${FOXY_CONSOLE_BRIDGE_LIBRARY_SHA256}"
    printf 'transport_library=%s\n' "$(published_path "${TRANSPORT_LIBRARY}" "${destination}")"
    printf 'transport_library_sha256=%s\n' "${TRANSPORT_LIBRARY_SHA256}"
    printf 'python_extension=%s\n' "$(published_path "${PYTHON_EXTENSION}" "${destination}")"
    printf 'python_extension_sha256=%s\n' "${PYTHON_EXTENSION_SHA256}"
    printf 'transport_ldd_sha256=%s\n' "${TRANSPORT_LDD_SHA256}"
    printf 'python_extension_ldd_sha256=%s\n' "${PYTHON_EXTENSION_LDD_SHA256}"
    printf 'runtime_module_path=%s\n' "$(published_path "${RUNTIME_MODULE_PATH}" "${destination}")"
    printf 'runtime_prefix=%s\n' "$(published_path "${RUNTIME_PREFIX}" "${destination}")"
    printf 'install_setup=%s\n' "$(published_path "${INSTALL_SETUP}" "${destination}")"
    printf 'install_setup_sha256=%s\n' "${INSTALL_SETUP_SHA256}"
  } > "${target}.partial" && chmod 600 -- "${target}.partial" \
    && mv -T -- "${target}.partial" "${target}"
}

publish_run_directory()
{
  local destination="$1"
  test -f "${RUN_TMP}/manifest.txt" && test ! -L "${RUN_TMP}/manifest.txt" \
    && test -s "${RUN_TMP}/manifest.txt" || return 1
  test "$(stat -Lc '%u:%a:%d:%i' -- "${ARTIFACT_PARENT}")" \
    = "${ARTIFACT_PARENT_ID}" || return 1
  test ! -e "${destination}" && test ! -L "${destination}" || return 1
  mv -T --no-clobber -- "${RUN_TMP}" "${destination}" || return 1
  test ! -e "${RUN_TMP}" && test ! -L "${RUN_TMP}" \
    && test -d "${destination}" && test ! -L "${destination}"
}

cleanup_private_run()
{
  test -n "${RUN_TMP}" && test -d "${RUN_TMP}" && test ! -L "${RUN_TMP}" \
    || return 0
  test "$(dirname -- "${RUN_TMP}")" = "${ARTIFACT_PARENT}" || return 1
  case "$(basename -- "${RUN_TMP}")" in .rosbag2-capture.*) ;; *) return 1;; esac
  test "$(stat -Lc '%u:%a:%d:%i' -- "${ARTIFACT_PARENT}")" \
    = "${ARTIFACT_PARENT_ID}" || return 1
  rm -rf --one-file-system -- "${RUN_TMP}" || return 1
  RUN_TMP=""
}

finalize()
{
  local original_rc=$? final_rc final_status final_reason destination ready_to_publish=true
  trap - EXIT HUP INT TERM ERR
  final_rc="${original_rc}"
  final_status=failure
  final_reason="${REASON}"
  if test "${original_rc}" = 0 && test "${PHASE}" = complete; then
    final_status=success
    final_reason=complete
    destination="${SUCCESS_ROOT}"
  else
    test "${final_reason}" != running || final_reason="command-failed:${PHASE}:${original_rc}"
    destination="${FAILURE_ROOT}"
    test "${final_rc}" != 0 || final_rc=1
  fi
  set +e
  if test -n "${RUN_TMP}" && test -d "${RUN_TMP}" && test ! -L "${RUN_TMP}"; then
    if ! write_manifest "${RUN_TMP}/manifest.txt" "${final_status}" "${final_reason}" \
      "${destination}"; then
      final_rc=3
      ready_to_publish=false
    elif test "$(stat -Lc '%u:%a:%d:%i' -- "${ARTIFACT_PARENT}")" \
      != "${ARTIFACT_PARENT_ID}"; then
      final_rc=3
      ready_to_publish=false
    elif test -e "${destination}" || test -L "${destination}"; then
      final_rc=3
      ready_to_publish=false
    fi
  fi
  if test "${LOCK_HELD}" = true; then
    if ! rmdir -- "${LOCK_DIR}"; then
      final_rc=3
      ready_to_publish=false
    fi
    LOCK_HELD=false
  fi
  if test "${ready_to_publish}" = true; then
    if publish_run_directory "${destination}"; then
      RUN_TMP=""
      printf '%s\n' "${destination}"
    else
      final_rc=3
    fi
  fi
  if test -n "${RUN_TMP}" && ! cleanup_private_run; then final_rc=3; fi
  exit "${final_rc}"
}

reject_git_environment
SCRIPT_DIR="$(cd -P -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
SCRIPT_PATH="${SCRIPT_DIR}/$(basename -- "${BASH_SOURCE[0]}")"
reject_symlink_chain "${SCRIPT_PATH}"
test "$(realpath -e -- "${SCRIPT_PATH}")" = "${SCRIPT_PATH}" || die "Script must be canonical"
WORKSPACE_ROOT="$(cd -P -- "${SCRIPT_DIR}/../.." && pwd -P)"
reject_symlink_chain "${WORKSPACE_ROOT}"
EXPECTED_PARENT="/home/nvidia/Go2_Nav_ws_staging"
test "$(dirname -- "${WORKSPACE_ROOT}")" = "${EXPECTED_PARENT}" \
  || die "Refusing rosbag2 build outside staging parent"
case "$(basename -- "${WORKSPACE_ROOT}")" in
  3d-nav-feasibility-*) ;;
  *) die "Invalid staging name";;
esac

if test "${1:-}" = --source-provenance && test -n "${2:-}" && test "$#" = 2; then
  SOURCE_SIDECAR="$2"
else
  die "Usage: $0 --source-provenance FILE"
fi
reject_symlink_chain "${SOURCE_SIDECAR}"
SOURCE_SIDECAR="$(realpath -e -- "${SOURCE_SIDECAR}")"
test -f "${SOURCE_SIDECAR}" && test ! -L "${SOURCE_SIDECAR}" \
  || die "Source provenance must be a regular file"

UPSTREAM_URL="https://github.com/ros2/rosbag2.git"
UPSTREAM_TAG="0.3.11"
UPSTREAM_COMMIT="77f5a51b4d5cd70ea6a78d53cffe964e3b9afaf7"
PATCH_FILE="${WORKSPACE_ROOT}/compat/foxy/rosbag2/0001-wait-for-publisher-qos.patch"
PATCH_SHA256="561807cf455c71b45e8ed03fcb6d41be65a0186f8a9306cdda079f9ff82d5bcc"
PROVENANCE_HELPER="${WORKSPACE_ROOT}/scripts/3d_nav/feasibility_provenance.py"
FOXY_SETUP="/opt/ros/foxy/setup.bash"
FOXY_ARCH_LIBRARY_DIR="/opt/ros/foxy/lib/aarch64-linux-gnu"
FOXY_CONSOLE_BRIDGE_SHA256="0332014ed469b0504c2a2dd5cec26e56498f2d6f08e25ea3260ac8609eb1632d"

ARTIFACT_PARENT="${WORKSPACE_ROOT}/artifacts/3d_nav_feasibility/rosbag2_capture"
reject_symlink_chain "${ARTIFACT_PARENT}"
mkdir --mode=700 -p -- "${ARTIFACT_PARENT}"
reject_symlink_chain "${ARTIFACT_PARENT}"
test "$(stat -Lc '%u' -- "${ARTIFACT_PARENT}")" = "$(id -u)" || die "Artifact owner mismatch"
test "$(stat -Lc '%a' -- "${ARTIFACT_PARENT}")" = 700 || die "Artifact mode must be 0700"
ARTIFACT_PARENT_ID="$(stat -Lc '%u:%a:%d:%i' -- "${ARTIFACT_PARENT}")"
LOCK_DIR="${ARTIFACT_PARENT}/.build.lock"
mkdir --mode=700 -- "${LOCK_DIR}" 2>/dev/null || die "rosbag2 staging is locked"
LOCK_HELD=true
RUN_TMP=""
PHASE=initialize
REASON=running
WORKSPACE_COMMIT=unknown
SOURCE_SIDECAR_SHA256=unknown
SOURCE_ARCHIVE_PATH=unknown
SOURCE_ARCHIVE_SIZE=unknown
SOURCE_ARCHIVE_SHA256=unknown
SOURCE_ARCHIVE_PREFIX=unknown
SOURCE_DEPENDENCIES_SHA256=unknown
SOURCE_CRITICAL_FILES_SHA256=unknown
BUILDER_SHA256=unknown
PATCH_OBSERVED_SHA256=unknown
PATCHED_COMMIT=unknown
SOURCE_CLOSURE_SHA256=unknown
BUILD_ENVIRONMENT_SHA256=not-recorded
BUILD_LOG_SHA256=not-recorded
FOXY_ARCH_LIBRARY_DIR_IDENTITY=not-recorded
FOXY_CONSOLE_BRIDGE_LIBRARY=not-recorded
FOXY_CONSOLE_BRIDGE_LIBRARY_SHA256=not-recorded
TRANSPORT_LIBRARY=not-recorded
TRANSPORT_LIBRARY_SHA256=not-recorded
PYTHON_EXTENSION=not-recorded
PYTHON_EXTENSION_SHA256=not-recorded
TRANSPORT_LDD_SHA256=not-recorded
PYTHON_EXTENSION_LDD_SHA256=not-recorded
RUNTIME_MODULE_PATH=not-recorded
RUNTIME_PREFIX=not-recorded
INSTALL_SETUP=not-recorded
INSTALL_SETUP_SHA256=not-recorded
trap finalize EXIT
trap 'exit 129' HUP
trap 'exit 130' INT
trap 'exit 143' TERM

RUN_TMP="$(mktemp -d --tmpdir="${ARTIFACT_PARENT}" ".rosbag2-capture.$(date -u +%Y%m%dT%H%M%SZ)-$$.XXXXXX")"
chmod 700 -- "${RUN_TMP}"
TOKEN="${RUN_TMP##*/.rosbag2-capture.}"
SUCCESS_ROOT="${ARTIFACT_PARENT}/${TOKEN}"
FAILURE_ROOT="${ARTIFACT_PARENT}/failure-${TOKEN}"
PRIVATE_HOME="${RUN_TMP}/home"
SOURCE_ROOT="${RUN_TMP}/src/rosbag2"
BUILD_ROOT="${RUN_TMP}/build"
INSTALL_ROOT="${RUN_TMP}/install"
LOG_ROOT="${RUN_TMP}/log"
mkdir --mode=700 -- "${PRIVATE_HOME}"

PHASE=source-provenance
test ! -e "${WORKSPACE_ROOT}/.git" && test ! -L "${WORKSPACE_ROOT}/.git" \
  || die "Builder requires an exported source archive"
test -f "${PROVENANCE_HELPER}" && test ! -L "${PROVENANCE_HELPER}" || die "Missing provenance helper"
BUILDER_SHA256="$(sha256sum -- "${SCRIPT_PATH}" | cut -d' ' -f1)"
SOURCE_SIDECAR_SHA256="$(sha256sum -- "${SOURCE_SIDECAR}" | cut -d' ' -f1)"
env -i HOME="${PRIVATE_HOME}" PATH=/usr/bin:/bin LANG=C LC_ALL=C \
  PYTHONDONTWRITEBYTECODE=1 python3 "${PROVENANCE_HELPER}" validate-source \
  --source-root "${WORKSPACE_ROOT}" --source-provenance "${SOURCE_SIDECAR}" \
  > "${RUN_TMP}/source-provenance.stdout.txt" \
  2> "${RUN_TMP}/source-provenance.stderr.txt"
WORKSPACE_COMMIT="$(env -i PATH=/usr/bin:/bin python3 - "${SOURCE_SIDECAR}" <<'PY'
import json, sys
print(json.load(open(sys.argv[1], encoding="utf-8"))["workspace_commit"])
PY
)"
mapfile -t source_provenance_values < <(env -i PATH=/usr/bin:/bin python3 - "${SOURCE_SIDECAR}" <<'PY'
import hashlib, json, sys
value = json.load(open(sys.argv[1], encoding="utf-8"))
archive = value["source_archive"]
canonical = lambda item: json.dumps(item, sort_keys=True, separators=(",", ":")).encode()
print(archive["path"])
print(archive["size"])
print(archive["sha256"])
print(value["archive_prefix"])
print(hashlib.sha256(canonical(value["dependencies"])).hexdigest())
print(hashlib.sha256(canonical(value["files"])).hexdigest())
PY
)
test "${#source_provenance_values[@]}" = 6 || die "Invalid source provenance values"
SOURCE_ARCHIVE_PATH="${source_provenance_values[0]}"
SOURCE_ARCHIVE_SIZE="${source_provenance_values[1]}"
SOURCE_ARCHIVE_SHA256="${source_provenance_values[2]}"
SOURCE_ARCHIVE_PREFIX="${source_provenance_values[3]}"
SOURCE_DEPENDENCIES_SHA256="${source_provenance_values[4]}"
SOURCE_CRITICAL_FILES_SHA256="${source_provenance_values[5]}"

PHASE=validate-inputs
test -f "${FOXY_SETUP}" && test ! -L "${FOXY_SETUP}" || die "Missing Foxy setup"
validate_fixed_runtime_directory "${FOXY_ARCH_LIBRARY_DIR}" \
  "/opt/ros/foxy/lib/aarch64-linux-gnu" 0 \
  || die "Invalid Foxy architecture library directory"
FOXY_ARCH_LIBRARY_DIR_IDENTITY="$(stat -Lc '%u:%g:%a:%d:%i' -- \
  "${FOXY_ARCH_LIBRARY_DIR}")"
FOXY_CONSOLE_BRIDGE_LIBRARY="${FOXY_ARCH_LIBRARY_DIR}/libconsole_bridge.so.1.0"
validate_fixed_runtime_file "${FOXY_CONSOLE_BRIDGE_LIBRARY}" \
  "/opt/ros/foxy/lib/aarch64-linux-gnu/libconsole_bridge.so.1.0" 0 \
  "${FOXY_CONSOLE_BRIDGE_SHA256}" \
  || die "Invalid Foxy console_bridge runtime library"
FOXY_CONSOLE_BRIDGE_LIBRARY_SHA256="$(sha256sum -- \
  "${FOXY_CONSOLE_BRIDGE_LIBRARY}" | cut -d' ' -f1)"
test -f "${PATCH_FILE}" && test ! -L "${PATCH_FILE}" || die "Missing rosbag2 patch"
PATCH_OBSERVED_SHA256="$(sha256sum -- "${PATCH_FILE}" | cut -d' ' -f1)"
test "${PATCH_OBSERVED_SHA256}" = "${PATCH_SHA256}" || die "rosbag2 patch hash mismatch"

PHASE=clone-and-patch
mkdir --mode=700 -p -- "$(dirname -- "${SOURCE_ROOT}")"
clean_git clone --no-checkout --branch "${UPSTREAM_TAG}" --single-branch \
  "${UPSTREAM_URL}" "${SOURCE_ROOT}" > "${RUN_TMP}/clone.stdout.txt" \
  2> "${RUN_TMP}/clone.stderr.txt"
clean_git -C "${SOURCE_ROOT}" checkout --detach "${UPSTREAM_COMMIT}" \
  >> "${RUN_TMP}/clone.stdout.txt" 2>> "${RUN_TMP}/clone.stderr.txt"
test "$(clean_git -C "${SOURCE_ROOT}" rev-parse HEAD)" = "${UPSTREAM_COMMIT}"
test "$(clean_git -C "${SOURCE_ROOT}" rev-parse "refs/tags/${UPSTREAM_TAG}^{commit}")" = "${UPSTREAM_COMMIT}"
test -z "$(clean_git -C "${SOURCE_ROOT}" status --porcelain --untracked-files=all)"
clean_git -C "${SOURCE_ROOT}" apply --check "${PATCH_FILE}" \
  2> "${RUN_TMP}/patch.stderr.txt"
clean_git -C "${SOURCE_ROOT}" apply --index "${PATCH_FILE}" \
  2>> "${RUN_TMP}/patch.stderr.txt"
UPSTREAM_EPOCH="$(clean_git -C "${SOURCE_ROOT}" show -s --format=%ct "${UPSTREAM_COMMIT}")"
env -i HOME="${PRIVATE_HOME}" USER=nvidia LOGNAME=nvidia LANG=C LC_ALL=C \
  GIT_CONFIG_NOSYSTEM=1 GIT_AUTHOR_DATE="@${UPSTREAM_EPOCH}" \
  GIT_COMMITTER_DATE="@${UPSTREAM_EPOCH}" PATH=/usr/bin:/bin \
  git -C "${SOURCE_ROOT}" -c user.name='Codex staging builder' \
  -c user.email='staging@localhost' commit --quiet -m 'Apply publisher QoS discovery gate' \
  2>> "${RUN_TMP}/patch.stderr.txt"
PATCHED_COMMIT="$(clean_git -C "${SOURCE_ROOT}" rev-parse HEAD)"
clean_git -C "${SOURCE_ROOT}" diff --check "${UPSTREAM_COMMIT}..HEAD"
test -z "$(clean_git -C "${SOURCE_ROOT}" status --porcelain --untracked-files=all)"
snapshot_source "${RUN_TMP}/source-closure-before.tsv"
SOURCE_CLOSURE_SHA256="$(sha256sum -- "${RUN_TMP}/source-closure-before.tsv" | cut -d' ' -f1)"

PHASE=build
env -i HOME="${PRIVATE_HOME}" USER=nvidia LOGNAME=nvidia LANG=C LC_ALL=C \
  PATH=/usr/local/cuda/bin:/usr/bin:/bin PYTHONDONTWRITEBYTECODE=1 \
  CMAKE_FIND_USE_PACKAGE_REGISTRY=FALSE CMAKE_FIND_PACKAGE_NO_PACKAGE_REGISTRY=TRUE \
  FOXY_SETUP="${FOXY_SETUP}" SOURCE_ROOT="${SOURCE_ROOT}" BUILD_ROOT="${BUILD_ROOT}" \
  INSTALL_ROOT="${INSTALL_ROOT}" LOG_ROOT="${LOG_ROOT}" \
  /bin/bash --noprofile --norc -c \
  'set -eo pipefail; set +u; source "${FOXY_SETUP}"; set -u; /usr/bin/env | LC_ALL=C sort' \
  > "${RUN_TMP}/build-environment.txt"
BUILD_ENVIRONMENT_SHA256="$(sha256sum -- "${RUN_TMP}/build-environment.txt" | cut -d' ' -f1)"
build_rc=0
if env -i HOME="${PRIVATE_HOME}" USER=nvidia LOGNAME=nvidia LANG=C LC_ALL=C \
  PATH=/usr/local/cuda/bin:/usr/bin:/bin PYTHONDONTWRITEBYTECODE=1 \
  CMAKE_FIND_USE_PACKAGE_REGISTRY=FALSE CMAKE_FIND_PACKAGE_NO_PACKAGE_REGISTRY=TRUE \
  FOXY_SETUP="${FOXY_SETUP}" SOURCE_ROOT="${SOURCE_ROOT}" BUILD_ROOT="${BUILD_ROOT}" \
  INSTALL_ROOT="${INSTALL_ROOT}" LOG_ROOT="${LOG_ROOT}" \
  /bin/bash --noprofile --norc -c 'set -eo pipefail; set +u; source "${FOXY_SETUP}"; set -u; colcon --log-base "${LOG_ROOT}" build --merge-install --base-paths "${SOURCE_ROOT}" --build-base "${BUILD_ROOT}" --install-base "${INSTALL_ROOT}" --packages-select rosbag2_transport --packages-ignore rosbag2_test_common --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release -DCMAKE_FIND_USE_PACKAGE_REGISTRY=FALSE -DCMAKE_FIND_PACKAGE_NO_PACKAGE_REGISTRY=TRUE' \
  > "${RUN_TMP}/build.stdout-stderr.txt" 2>&1; then
  build_rc=0
else
  build_rc=$?
fi
if BUILD_LOG_SHA256="$(sha256sum -- "${RUN_TMP}/build.stdout-stderr.txt" | cut -d' ' -f1)" \
  && [[ "${BUILD_LOG_SHA256}" =~ ^[0-9a-f]{64}$ ]]; then
  :
else
  BUILD_LOG_SHA256=unavailable-sha256-failed
  REASON=build-log-hash-failed
  exit 1
fi
if test "${build_rc}" != 0; then
  REASON=colcon-build-failed
  exit "${build_rc}"
fi
snapshot_source "${RUN_TMP}/source-closure-after.tsv"
cmp -- "${RUN_TMP}/source-closure-before.tsv" "${RUN_TMP}/source-closure-after.tsv"
clean_git -C "${SOURCE_ROOT}" status --porcelain --untracked-files=all \
  > "${RUN_TMP}/source-status-after-build.txt"
test ! -s "${RUN_TMP}/source-status-after-build.txt"

PHASE=runtime-closure
INSTALL_SETUP="${INSTALL_ROOT}/local_setup.bash"
TRANSPORT_LIBRARY="${INSTALL_ROOT}/lib/librosbag2_transport.so"
test -f "${INSTALL_SETUP}" && test ! -L "${INSTALL_SETUP}"
test -f "${TRANSPORT_LIBRARY}" && test ! -L "${TRANSPORT_LIBRARY}"
INSTALL_SETUP_SHA256="$(sha256sum -- "${INSTALL_SETUP}" | cut -d' ' -f1)"
mapfile -t python_extensions < <(find "${INSTALL_ROOT}" -type f -name '_rosbag2_transport_py*.so' -print)
test "${#python_extensions[@]}" = 1 || die "Expected one private rosbag2 Python extension"
PYTHON_EXTENSION="${python_extensions[0]}"
TRANSPORT_LIBRARY_SHA256="$(sha256sum -- "${TRANSPORT_LIBRARY}" | cut -d' ' -f1)"
PYTHON_EXTENSION_SHA256="$(sha256sum -- "${PYTHON_EXTENSION}" | cut -d' ' -f1)"
RUNTIME_LD_LIBRARY_PATH="${INSTALL_ROOT}/lib:${FOXY_ARCH_LIBRARY_DIR}:/opt/ros/foxy/lib"
LD_LIBRARY_PATH="${RUNTIME_LD_LIBRARY_PATH}" /usr/bin/ldd "${TRANSPORT_LIBRARY}" \
  > "${RUN_TMP}/transport-library.ldd.txt"
LD_LIBRARY_PATH="${RUNTIME_LD_LIBRARY_PATH}" /usr/bin/ldd "${PYTHON_EXTENSION}" \
  > "${RUN_TMP}/python-extension.ldd.txt"
reject_unresolved_ldd "${RUN_TMP}/transport-library.ldd.txt"
reject_unresolved_ldd "${RUN_TMP}/python-extension.ldd.txt"
require_exact_ldd_target "${RUN_TMP}/python-extension.ldd.txt" "${TRANSPORT_LIBRARY}"
require_exact_ldd_target "${RUN_TMP}/transport-library.ldd.txt" \
  "${FOXY_CONSOLE_BRIDGE_LIBRARY}"
require_exact_ldd_target "${RUN_TMP}/python-extension.ldd.txt" \
  "${FOXY_CONSOLE_BRIDGE_LIBRARY}"
TRANSPORT_LDD_SHA256="$(sha256sum -- "${RUN_TMP}/transport-library.ldd.txt" | cut -d' ' -f1)"
PYTHON_EXTENSION_LDD_SHA256="$(sha256sum -- "${RUN_TMP}/python-extension.ldd.txt" | cut -d' ' -f1)"

env -i HOME="${PRIVATE_HOME}" USER=nvidia LOGNAME=nvidia LANG=C LC_ALL=C \
  PATH=/usr/bin:/bin PYTHONDONTWRITEBYTECODE=1 FOXY_SETUP="${FOXY_SETUP}" \
  ROSBAG_SETUP="${INSTALL_SETUP}" /bin/bash --noprofile --norc -c \
  'set -eo pipefail; set +u; source "${FOXY_SETUP}"; source "${ROSBAG_SETUP}"; set -u; python3 -c '\''from pathlib import Path; from rosbag2_transport import _rosbag2_transport_py as module; print(Path(module.__file__).resolve())'\''; ros2 pkg prefix rosbag2_transport' \
  > "${RUN_TMP}/runtime-paths.txt" 2> "${RUN_TMP}/runtime-paths.stderr.txt"
mapfile -t runtime_paths < "${RUN_TMP}/runtime-paths.txt"
test "${#runtime_paths[@]}" = 2 || die "Unexpected private rosbag runtime evidence"
RUNTIME_MODULE_PATH="${runtime_paths[0]}"
RUNTIME_PREFIX="${runtime_paths[1]}"
test "${RUNTIME_MODULE_PATH}" = "$(realpath -e -- "${PYTHON_EXTENSION}")"
test "${RUNTIME_PREFIX}" = "${INSTALL_ROOT}"

PHASE=complete
REASON=complete
exit 0
