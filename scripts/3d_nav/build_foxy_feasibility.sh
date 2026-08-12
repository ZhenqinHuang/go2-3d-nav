#!/usr/bin/env bash
set -euo pipefail
umask 077
export PYTHONDONTWRITEBYTECODE=1

WORKSPACE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd -P)"
SCRIPT_DIR="${WORKSPACE_ROOT}/scripts/3d_nav"
SOURCE_PROVENANCE=""
if [[ "${1:-}" == "--source-provenance" && -n "${2:-}" && $# == 2 ]]; then
  [[ ! -L "$2" ]] || { printf '%s\n' "source provenance symlink refused" >&2; exit 2; }
  SOURCE_PROVENANCE="$(realpath -e -- "$2")"
else
  printf '%s\n' "Usage: $0 --source-provenance FILE" >&2
  exit 2
fi
[[ -f "$SOURCE_PROVENANCE" && ! -L "$SOURCE_PROVENANCE" ]] || {
  printf '%s\n' "source provenance must be a regular non-symlink file" >&2
  exit 2
}
SCAN_COMMIT="103bce48bd9de783511d20e286c5e6299b79e47a"
KISS_COMMIT="669fe866b1c612daa3702292571c25dc1bc61c86"
RUN_ID="$(date -u +%Y%m%dT%H%M%SZ)"
RUN_PARENT="${WORKSPACE_ROOT}/artifacts/3d_nav_feasibility/build"
RUN_ROOT=""
INSTALL_ROOT=""
LOCK_DIR=""
LOCK_HELD=0
LOCK_INODE=""
declare -a PRIVATE_PATHS=()
declare -a PRIVATE_INODES=()

private_identity() {
  local path="$1" resolved owner mode
  [[ -d "$path" && ! -L "$path" ]] || return 1
  resolved="$(realpath -e -- "$path")" || return 1
  case "$resolved" in
    "$WORKSPACE_ROOT"/artifacts|"$WORKSPACE_ROOT"/artifacts/*) ;;
    *) return 1 ;;
  esac
  owner="$(stat -c '%u' -- "$path")"
  mode="$(stat -c '%a' -- "$path")"
  [[ "$owner" == "$(id -u)" && "$mode" == "700" ]] || return 1
  stat -c '%d:%i' -- "$path"
}

register_private_directory() {
  local path="$1" identity
  if [[ ! -e "$path" && ! -L "$path" ]]; then
    mkdir --mode=700 -- "$path"
  fi
  identity="$(private_identity "$path")" || {
    printf 'private build directory is unsafe: %s\n' "$path" >&2
    return 1
  }
  PRIVATE_PATHS+=("$(realpath -e -- "$path")")
  PRIVATE_INODES+=("$identity")
}

verify_private_layout() {
  local index identity
  for index in "${!PRIVATE_PATHS[@]}"; do
    identity="$(private_identity "${PRIVATE_PATHS[$index]}")" || return 1
    [[ "$identity" == "${PRIVATE_INODES[$index]}" ]] || return 1
  done
}

release_lock() {
  if [[ "$LOCK_HELD" == "1" ]]; then
    if [[ "$(private_identity "$LOCK_DIR" 2>/dev/null || true)" != "$LOCK_INODE" ]] \
        || ! rmdir -- "$LOCK_DIR"; then
      printf 'build lock missing, replaced, or nonempty: %s\n' "$LOCK_DIR" >&2
      return 1
    fi
    LOCK_HELD=0
  fi
}

on_exit() {
  local status=$?
  trap - EXIT
  if ! release_lock; then status=1; fi
  exit "$status"
}
trap on_exit EXIT
trap 'exit 129' HUP
trap 'exit 130' INT
trap 'exit 143' TERM

case "${WORKSPACE_ROOT}" in
  /home/nvidia/Go2_Nav_ws_staging/3d-nav-feasibility-*) ;;
  *)
    printf 'Refusing to build outside the 3D navigation staging tree: %s\n' "${WORKSPACE_ROOT}" >&2
    exit 2
    ;;
esac

python3 "${SCRIPT_DIR}/feasibility_provenance.py" validate-source \
  --source-root "${WORKSPACE_ROOT}" --source-provenance "${SOURCE_PROVENANCE}"

register_private_directory "${WORKSPACE_ROOT}/artifacts"
register_private_directory "${WORKSPACE_ROOT}/artifacts/3d_nav_feasibility"
register_private_directory "${RUN_PARENT}"
RUN_PARENT="$(realpath -e -- "${RUN_PARENT}")"
LOCK_DIR="${RUN_PARENT}/.build.lock"
mkdir --mode=700 "${LOCK_DIR}" 2>/dev/null || {
  printf '%s\n' 'Foxy feasibility build is already locked' >&2
  exit 1
}
LOCK_HELD=1
LOCK_INODE="$(private_identity "$LOCK_DIR")" || {
  printf '%s\n' 'build lock identity is unsafe' >&2
  exit 1
}
RUN_ROOT="$(mktemp -d "${RUN_PARENT}/${RUN_ID}.XXXXXX")"
chmod 700 "${RUN_ROOT}"
register_private_directory "${RUN_ROOT}"
INSTALL_ROOT="${RUN_ROOT}/install"
mkdir --mode=700 "${RUN_ROOT}/source"
register_private_directory "${RUN_ROOT}/source"
BUILD_SOURCE_ROOT="$(python3 "${SCRIPT_DIR}/feasibility_provenance.py" extract \
  --source-provenance "${SOURCE_PROVENANCE}" \
  --output-parent "${RUN_ROOT}/source")"
SCAN_REPO="${BUILD_SOURCE_ROOT}/src/vendor/scan_planner"
KISS_REPO="${BUILD_SOURCE_ROOT}/src/vendor/kiss_matcher"
PATCH_FILES=(
  "${BUILD_SOURCE_ROOT}/compat/foxy/scan_planner/0001-foxy-api.patch"
  "${BUILD_SOURCE_ROOT}/compat/foxy/scan_planner/0002-foxy-plan-env-callbacks.patch"
  "${BUILD_SOURCE_ROOT}/compat/foxy/scan_planner/0003-export-pcl-dependency.patch"
  "${BUILD_SOURCE_ROOT}/compat/foxy/scan_planner/0004-production-freeze-gate.patch"
)

set +u
source /opt/ros/foxy/setup.bash
set -u

test -d "${SCAN_REPO}"
test -d "${KISS_REPO}"
for patch_file in "${PATCH_FILES[@]}"; do
  test -f "${patch_file}"
done

for patch_file in "${PATCH_FILES[@]}"; do
  if (cd "${SCAN_REPO}" && git apply --check --ignore-space-change "${patch_file}"); then
    (cd "${SCAN_REPO}" && git apply --ignore-space-change "${patch_file}")
  elif (cd "${SCAN_REPO}" && git apply --reverse --check --ignore-space-change "${patch_file}"); then
    printf 'SCAN Foxy patch already applied: %s\n' "$(basename "${patch_file}")" >&2
  else
    printf 'SCAN Foxy patch does not apply cleanly: %s\n' "${patch_file}" >&2
    exit 3
  fi
done

python3 "${SCRIPT_DIR}/feasibility_provenance.py" snapshot-patched \
  --patched-source-root "${BUILD_SOURCE_ROOT}" \
  --output "${RUN_ROOT}/patched-source-before.json"

printf '%s\n' \
  "ros_distro=foxy" \
  "scan_commit=${SCAN_COMMIT}" \
  "kiss_matcher_commit=${KISS_COMMIT}" \
  >"${RUN_ROOT}/inputs.txt"
for patch_file in "${PATCH_FILES[@]}"; do
  printf 'patch_sha256[%s]=%s\n' "$(basename "${patch_file}")" \
    "$(sha256sum "${patch_file}" | cut -d' ' -f1)" >>"${RUN_ROOT}/inputs.txt"
done

env | LC_ALL=C sort >"${RUN_ROOT}/build-environment.txt"
{
  printf '%q ' cmake -S "${KISS_REPO}/cpp/kiss_matcher" \
    -B "${RUN_ROOT}/kiss-build" -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="${RUN_ROOT}/kiss-install" -DUSE_SYSTEM_TBB=ON \
    -DUSE_SYSTEM_ROBIN=OFF -DCMAKE_FIND_USE_PACKAGE_REGISTRY=OFF \
    -DCMAKE_EXPORT_NO_PACKAGE_REGISTRY=ON -DBUILD_TESTS=OFF
  printf '\n'
  printf '%q ' cmake --build "${RUN_ROOT}/kiss-build" --parallel
  printf '\n'
  printf '%q ' cmake --install "${RUN_ROOT}/kiss-build"
  printf '\n'
  printf '%q ' colcon --log-base "${RUN_ROOT}/log" build \
    --base-paths "${BUILD_SOURCE_ROOT}/src" \
    --build-base "${RUN_ROOT}/build" --install-base "${INSTALL_ROOT}" \
    --symlink-install --packages-up-to scan_planner small_gicp go2_3d_nav_bringup \
    --event-handlers console_direct+ --cmake-args -DCMAKE_BUILD_TYPE=Release \
    -DBUILD_TESTING=ON
  printf '\n'
} >"${RUN_ROOT}/build-command.txt"

cmake -S "${KISS_REPO}/cpp/kiss_matcher" \
  -B "${RUN_ROOT}/kiss-build" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="${RUN_ROOT}/kiss-install" \
  -DUSE_SYSTEM_TBB=ON \
  -DUSE_SYSTEM_ROBIN=OFF \
  -DCMAKE_FIND_USE_PACKAGE_REGISTRY=OFF \
  -DCMAKE_EXPORT_NO_PACKAGE_REGISTRY=ON \
  -DBUILD_TESTS=OFF \
  2>&1 | tee "${RUN_ROOT}/kiss-configure-output.txt" >&2
cmake --build "${RUN_ROOT}/kiss-build" --parallel \
  2>&1 | tee "${RUN_ROOT}/kiss-build-output.txt" >&2
cmake --install "${RUN_ROOT}/kiss-build" \
  2>&1 | tee "${RUN_ROOT}/kiss-install-output.txt" >&2

colcon --log-base "${RUN_ROOT}/log" build \
  --base-paths "${BUILD_SOURCE_ROOT}/src" \
  --build-base "${RUN_ROOT}/build" \
  --install-base "${INSTALL_ROOT}" \
  --symlink-install \
  --packages-up-to scan_planner small_gicp go2_3d_nav_bringup \
  --event-handlers console_direct+ \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
  2>&1 | tee "${RUN_ROOT}/build-output.txt" >&2

test -f "${INSTALL_ROOT}/setup.bash"
test -f "${INSTALL_ROOT}/go2_3d_nav_bringup/share/go2_3d_nav_bringup/launch/scan_shadow.launch.py"
test -f "${INSTALL_ROOT}/go2_3d_nav_bringup/share/go2_3d_nav_bringup/config/scan_shadow.yaml"
python3 "${SCRIPT_DIR}/feasibility_provenance.py" build \
  --source-root "${WORKSPACE_ROOT}" --source-provenance "${SOURCE_PROVENANCE}" \
  --patched-source-root "${BUILD_SOURCE_ROOT}" --build-root "${RUN_ROOT}" \
  --patched-source-before "${RUN_ROOT}/patched-source-before.json" \
  --install-prefix "${INSTALL_ROOT}" \
  --build-environment "${RUN_ROOT}/build-environment.txt" \
  --build-command-file "${RUN_ROOT}/build-command.txt" \
  --output "${RUN_ROOT}/build_manifest.json"

verify_private_layout || { printf '%s\n' 'private build layout changed' >&2; exit 1; }
release_lock || exit 1
trap - EXIT HUP INT TERM
printf '%s\n' "${RUN_ROOT}"
