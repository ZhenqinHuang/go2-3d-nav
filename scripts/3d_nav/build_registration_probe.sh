#!/usr/bin/env bash
set -euo pipefail

WORKSPACE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
KISS_REPO="${WORKSPACE_ROOT}/src/vendor/kiss_matcher"
SMALL_GICP_REPO="${WORKSPACE_ROOT}/src/vendor/small_gicp"
RUN_ID="$(date -u +%Y%m%dT%H%M%SZ)"
RUN_ROOT="${WORKSPACE_ROOT}/artifacts/3d_nav_feasibility/registration_build/${RUN_ID}"

case "${WORKSPACE_ROOT}" in
  /home/nvidia/Go2_Nav_ws_staging/3d-nav-feasibility-*) ;;
  *)
    printf 'Refusing to build outside the 3D navigation staging tree: %s\n' \
      "${WORKSPACE_ROOT}" >&2
    exit 2
    ;;
esac

set +u
source /opt/ros/foxy/setup.bash
set -u

test -d "${KISS_REPO}/.git"
test -d "${SMALL_GICP_REPO}/.git"
test "$(git -C "${KISS_REPO}" rev-parse HEAD)" = \
  "669fe866b1c612daa3702292571c25dc1bc61c86"
test "$(git -C "${SMALL_GICP_REPO}" rev-parse HEAD)" = \
  "8a2d3734f699c042db74ae61d295b0b928163526"
if test -n "$(git -C "${KISS_REPO}" status --porcelain --untracked-files=all)"; then
  printf 'Refusing dirty or untracked pinned dependency: %s\n' "${KISS_REPO}" >&2
  exit 2
fi
if test -n "$(git -C "${SMALL_GICP_REPO}" status --porcelain --untracked-files=all)"; then
  printf 'Refusing dirty or untracked pinned dependency: %s\n' "${SMALL_GICP_REPO}" >&2
  exit 2
fi

mkdir -p "${RUN_ROOT}"
printf '%s\n' \
  "transform_direction=T_target_source(source_to_target)" \
  "kiss_matcher_commit=$(git -C "${KISS_REPO}" rev-parse HEAD)" \
  "small_gicp_commit=$(git -C "${SMALL_GICP_REPO}" rev-parse HEAD)" \
  >"${RUN_ROOT}/inputs.txt"

colcon --log-base "${RUN_ROOT}/log" build \
  --build-base "${RUN_ROOT}/build" \
  --install-base "${RUN_ROOT}/install" \
  --symlink-install \
  --packages-select go2_registration_probe \
  --event-handlers console_direct+ \
  --cmake-args \
    -DCMAKE_BUILD_TYPE=Release \
    -DBUILD_TESTING=ON \
    -DCMAKE_FIND_USE_PACKAGE_REGISTRY=OFF \
    -DCMAKE_EXPORT_NO_PACKAGE_REGISTRY=ON \
    -DKISS_MATCHER_SOURCE_DIR="${KISS_REPO}" \
    -DSMALL_GICP_SOURCE_DIR="${SMALL_GICP_REPO}" \
  2>&1 | tee "${RUN_ROOT}/build-output.txt"

test -x "${RUN_ROOT}/install/go2_registration_probe/lib/go2_registration_probe/registration_probe"
printf '%s\n' "${RUN_ROOT}"
