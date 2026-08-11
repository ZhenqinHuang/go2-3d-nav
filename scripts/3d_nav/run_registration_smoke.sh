#!/usr/bin/env bash
set -euo pipefail

WORKSPACE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PROBE=""
while (($#)); do
  case "$1" in
    --probe)
      PROBE="$2"
      shift 2
      ;;
    *)
      printf 'Unknown argument: %s\n' "$1" >&2
      exit 2
      ;;
  esac
done

case "${WORKSPACE_ROOT}" in
  /home/nvidia/Go2_Nav_ws_staging/3d-nav-feasibility-*) ;;
  *)
    printf 'Refusing to run outside the 3D navigation staging tree: %s\n' \
      "${WORKSPACE_ROOT}" >&2
    exit 2
    ;;
esac
test -n "${PROBE}"
PROBE="$(realpath "${PROBE}")"
case "${PROBE}" in
  "${WORKSPACE_ROOT}"/artifacts/3d_nav_feasibility/registration_build/*/install/* | \
  "${WORKSPACE_ROOT}"/artifacts/3d_nav_feasibility/registration_build/*/build/*) ;;
  *)
    printf 'Probe must come from a staging registration build: %s\n' "${PROBE}" >&2
    exit 2
    ;;
esac
test -x "${PROBE}"

RUN_ID="$(date -u +%Y%m%dT%H%M%SZ)"
RUN_ROOT="${WORKSPACE_ROOT}/artifacts/3d_nav_feasibility/registration/smoke/${RUN_ID}"
python3 "${WORKSPACE_ROOT}/scripts/3d_nav/generate_registration_smoke.py" \
  --output-dir "${RUN_ROOT}"
"${PROBE}" \
  --source "${RUN_ROOT}/source.pcd" \
  --target "${RUN_ROOT}/target.pcd" \
  --coarse-voxel-size 0.15 \
  --fine-downsampling-resolution 0.08 \
  --max-correspondence-distance 0.5 \
  --min-coarse-inliers 3 \
  --min-coarse-inlier-ratio 0.01 \
  --min-fine-inliers 20 \
  --min-fine-inlier-ratio 0.10 \
  --num-threads 1 \
  --max-iterations 40 | tee "${RUN_ROOT}/result.json"
python3 "${WORKSPACE_ROOT}/scripts/3d_nav/verify_registration_smoke.py" \
  --expected "${RUN_ROOT}/expected.json" \
  --result "${RUN_ROOT}/result.json" | tee "${RUN_ROOT}/verification.json"
printf '%s\n' "${RUN_ROOT}"
