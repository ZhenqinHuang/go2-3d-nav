#!/usr/bin/env bash
set -Eeuo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=go2_env.sh
source "${SCRIPT_DIR}/go2_env.sh"
go2_load_environment

FASTLIO_CONFIG="${FASTLIO_CONFIG:-${FASTLIO_WORKSPACE}/src/FAST_LIO_ROS2/config/mid360.yaml}"
LOG_DIR="${LOG_DIR:-${HOME}/.local/state/go2-navigation/navigation}"
MAPS_ROOT="${GO2_WORKSPACE}/maps"
ACTIVE_POINTER="${MAPS_ROOT}/active.json"
PCT_ROUTE_TOOL="${GO2_WORKSPACE}/scripts/3d_nav/pct_plan_route.py"
mkdir -p "${LOG_DIR}"

[[ -f "${ACTIVE_POINTER}" ]] || { echo "[navigation] active.json is missing" >&2; exit 10; }
ACTIVE_JSON="$(python3 "${GO2_WORKSPACE}/scripts/map_bundle.py" validate-active-3d "${MAPS_ROOT}")"
IFS=$'\t' read -r BUNDLE_ID BUNDLE_SHA < <(
  python3 -c 'import json,sys; p=json.load(sys.stdin); print(p["active_bundle"], p["bundle_manifest_sha256"], sep="\t")' \
    <<<"${ACTIVE_JSON}"
)
BUNDLE_ROOT="${MAPS_ROOT}/bundles/${BUNDLE_ID}"
MAP_PCD="${BUNDLE_ROOT}/MID360.pcd"
[[ -f "${MAP_PCD}" && -f "${BUNDLE_ROOT}/bundle_manifest.json" ]] || {
  echo "[navigation] active 3D bundle is incomplete" >&2
  exit 10
}
python3 "${PCT_ROUTE_TOOL}" --check-runtime \
  --bundle "${BUNDLE_ROOT}" --bundle-sha256 "${BUNDLE_SHA}" >/dev/null

set +e
"${SCRIPT_DIR}/check_system.sh" --stage preflight
preflight_status=$?
set -e
if (( preflight_status != 0 && preflight_status != 20 )); then
  exit "${preflight_status}"
fi
if (( preflight_status == 20 )); then
  echo "[navigation] control network unavailable; SCAN will remain frozen" >&2
fi
if systemctl is-active --quiet go2-motion-sender.service; then
  echo "[navigation] UDP motion sender is active"
else
  echo "[navigation] go2-motion-sender.service is offline; SCAN will remain motion-blocked" >&2
fi

declare -a PIDS=()
cleanup() {
  trap - INT TERM EXIT
  for pid in "${PIDS[@]:-}"; do
    [[ -z "${pid}" ]] || kill -TERM "-${pid}" 2>/dev/null || true
  done
}
trap cleanup INT TERM EXIT

start_group() {
  local name="$1"
  shift
  setsid "$@" >"${LOG_DIR}/${name}.log" 2>&1 &
  PIDS+=("$!")
}

wait_graph() {
  local kind="$1" name="$2" timeout_sec="${3:-30}"
  timeout "${timeout_sec}" bash -c \
    'until ros2 "$1" list 2>/dev/null | grep -Fxq -- "$2"; do sleep 0.25; done' \
    _ "${kind}" "${name}"
}

wait_tf() {
  local parent="$1" child="$2" timeout_sec="${3:-20}"
  timeout "${timeout_sec}" bash -c \
    'until timeout 2 ros2 run tf2_ros tf2_echo "$1" "$2" 2>/dev/null | grep -qi translation; do sleep 0.25; done' \
    _ "${parent}" "${child}"
}

if ! ros2 topic list 2>/dev/null | grep -Fxq /livox/lidar; then
  start_group livox_ros_driver2 ros2 launch livox_ros_driver2 msg_MID360s_launch.py
  wait_graph topic /livox/lidar 30
fi

start_group fast_lio \
  ros2 launch fast_lio mapping.launch.py \
  "config_path:=$(dirname "${FASTLIO_CONFIG}")" \
  "config_file:=$(basename "${FASTLIO_CONFIG}")" rviz:=false
wait_graph topic /Odometry 30
wait_graph topic /cloud_registered 30

start_group odom_tf_bridge ros2 launch odom_tf_bridge odom_bridge.launch.py base_frame:=base_link
wait_graph topic /odom 20

start_group fast_lio_localization_ros2 \
  ros2 launch fast_lio_localization_ros2 localize_go2.launch.py "map:=${MAP_PCD}" rviz:=false
wait_graph topic /map_to_odom 40
wait_tf map base_link 20

start_group go2_3d_nav_bringup \
  ros2 launch go2_3d_nav_bringup scan_navigation.launch.py \
  production_mode:=true start_frozen:=true
wait_graph node /scan_planner 30
wait_graph node /closed_loop_controller 30

echo "[navigation] active bundle ${BUNDLE_ID} (${BUNDLE_SHA})"
echo "[navigation] PCT + SCAN ready in frozen state; confirm an exact preview in the Web console before motion"
wait
