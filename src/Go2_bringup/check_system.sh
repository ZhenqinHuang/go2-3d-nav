#!/usr/bin/env bash
set -Eeuo pipefail

EXIT_BASE=10
EXIT_CONTROL=20
EXIT_PERCEPTION=30
EXIT_LOCALIZATION=40
EXIT_SCAN=50

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=go2_env.sh
source "${SCRIPT_DIR}/go2_env.sh"
go2_load_environment

STAGE="all"
if [[ "${1:-}" == "--stage" ]]; then
  STAGE="${2:-all}"
fi

ok() { printf '[ OK ] %s\n' "$*"; }
bad() { printf '[FAIL] %s\n' "$*" >&2; }

has_address() {
  ip -o -4 addr show dev "$1" 2>/dev/null | grep -Fq " $2/"
}

route_uses() {
  ip route get "$1" 2>/dev/null | grep -Eq " dev $2( |$)"
}

check_host() {
  local failed=0 synchronized
  synchronized="$(timedatectl show -p NTPSynchronized --value 2>/dev/null || true)"
  [[ "${synchronized}" == "yes" ]] || {
    bad "host time is not NTP-synchronized (NTPSynchronized=${synchronized:-unknown})"
    failed=1
  }
  has_address wlan0 192.168.0.101 || { bad "wlan0 must own 192.168.0.101"; failed=1; }
  has_address eth1 192.168.1.5 || { bad "eth1 must own 192.168.1.5"; failed=1; }
  route_uses 192.168.1.158 eth1 || { bad "MID360S route must use eth1"; failed=1; }
  route_uses 1.1.1.1 wlan0 || { bad "default route must use wlan0"; failed=1; }
  (( failed == 0 )) || return "${EXIT_BASE}"
  ok "time and management/radar network"
}

check_bundle() {
  local active bundle_id manifest_sha bundle_root
  active="$(python3 "${GO2_WORKSPACE}/scripts/map_bundle.py" validate-active-3d "${GO2_WORKSPACE}/maps")" || return "${EXIT_BASE}"
  IFS=$'\t' read -r bundle_id manifest_sha < <(
    python3 -c 'import json,sys; p=json.load(sys.stdin); print(p["active_bundle"], p["bundle_manifest_sha256"], sep="\t")' \
      <<<"${active}"
  )
  bundle_root="${GO2_WORKSPACE}/maps/bundles/${bundle_id}"
  [[ -f "${bundle_root}/bundle_manifest.json" && -f "${bundle_root}/pct_native_manifest.json" ]] || {
    bad "active PCT bundle payload is incomplete"
    return "${EXIT_BASE}"
  }
  [[ "$(sha256sum "${bundle_root}/bundle_manifest.json" | cut -d' ' -f1)" == "${manifest_sha}" ]] || {
    bad "active bundle hash changed after validation"
    return "${EXIT_BASE}"
  }
  python3 "${GO2_WORKSPACE}/scripts/3d_nav/pct_plan_route.py" --check-runtime \
    --bundle "${bundle_root}" --bundle-sha256 "${manifest_sha}" >/dev/null || {
    bad "PCT route runtime is unavailable"
    return "${EXIT_BASE}"
  }
  ok "active bundle ${bundle_id} hash ${manifest_sha} and PCT runtime"
}

check_control() {
  local failed=0 gateway_status
  has_address eth0 192.168.123.5 || { bad "eth0 must own 192.168.123.5"; failed=1; }
  route_uses 192.168.123.18 eth0 || { bad "internal gateway route must use eth0"; failed=1; }
  route_uses 192.168.123.161 eth0 || { bad "Go2 route must use eth0"; failed=1; }
  systemctl is-active --quiet go2-motion-sender.service || {
    bad "go2-motion-sender.service is inactive"
    failed=1
  }
  gateway_status="$(timeout 4 ros2 topic echo --once /go2_cmd_vel_gateway/status 2>/dev/null || true)"
  grep -q '"gateway_link"[[:space:]]*:[[:space:]]*"online"' <<<"${gateway_status}" || {
    bad "gateway ACK link is not online"
    failed=1
  }
  grep -q '"estop_latched"[[:space:]]*:[[:space:]]*false' <<<"${gateway_status}" || {
    bad "estop_latched is true or gateway status is stale"
    failed=1
  }
  grep -q '"navigation_authorized"[[:space:]]*:[[:space:]]*false' <<<"${gateway_status}" || {
    bad "navigation authorization must be revoked during preflight"
    failed=1
  }
  (( failed == 0 )) || return "${EXIT_CONTROL}"
  ok "control route, sender/gateway ACK, e-stop, and revoked authorization"
}

topic_fresh() {
  timeout 5 ros2 topic hz "$1" 2>/dev/null | grep -q "average rate"
}

tf_available() {
  timeout 6 bash -c \
    'until timeout 2 ros2 run tf2_ros tf2_echo "$1" "$2" 2>/dev/null | grep -qi translation; do sleep 0.25; done' \
    _ "$1" "$2"
}

check_perception() {
  local failed=0 topic
  for topic in /Odometry /cloud_registered /odom; do
    topic_fresh "${topic}" || { bad "topic is missing or stale: ${topic}"; failed=1; }
  done
  (( failed == 0 )) || return "${EXIT_PERCEPTION}"
  ok "Livox, FAST-LIO2, and odometry topics"
}

check_localization() {
  topic_fresh /map_to_odom || {
    bad "/map_to_odom is missing or stale"
    return "${EXIT_LOCALIZATION}"
  }
  tf_available map base_link || {
    bad "TF check failed: tf2_echo map base_link"
    return "${EXIT_LOCALIZATION}"
  }
  ok "localization and map -> odom -> base_link TF"
}

check_scan() {
  local frozen
  ros2 node list 2>/dev/null | grep -Fxq /scan_planner || {
    bad "SCAN planner node is missing: /scan_planner"
    return "${EXIT_SCAN}"
  }
  ros2 node list 2>/dev/null | grep -Fxq /closed_loop_controller || {
    bad "SCAN controller node is missing: /closed_loop_controller"
    return "${EXIT_SCAN}"
  }
  frozen="$(timeout 4 ros2 topic echo --once \
    --qos-reliability reliable --qos-durability transient_local \
    /go2_3d_nav/execution_frozen 2>/dev/null || true)"
  grep -Eq 'data:[[:space:]]*true' <<<"${frozen}" || {
    bad "SCAN execution is not frozen"
    return "${EXIT_SCAN}"
  }
  ros2 topic info /cmd_vel 2>/dev/null | grep -Eq 'Publisher count:[[:space:]]*1$' || {
    bad "/cmd_vel must have exactly one SCAN publisher"
    return "${EXIT_SCAN}"
  }
  ok "SCAN nodes, frozen state, and unique /cmd_vel publisher"
}

case "${STAGE}" in
  mapping) check_host ;;
  base) check_host && check_bundle ;;
  preflight) check_host && check_bundle && check_control ;;
  perception) check_perception ;;
  localization) check_localization ;;
  scan) check_scan ;;
  runtime) check_perception && check_localization && check_scan && check_control ;;
  all) check_host && check_bundle && check_control && check_perception && check_localization && check_scan ;;
  *) bad "unknown stage: ${STAGE}"; exit 2 ;;
esac
