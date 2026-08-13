#!/usr/bin/env bash
set -Eeuo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=go2_env.sh
source "${SCRIPT_DIR}/go2_env.sh"
go2_load_environment

# Freeze SCAN and revoke the sender lease before touching process groups.
ros2 topic pub --once /go2_3d_nav/execution_frozen std_msgs/msg/Bool \
  '{data: true}' >/dev/null 2>&1 || true
ros2 topic pub --once /go2_3d_nav/navigation_authorization std_msgs/msg/String \
  '{data: "{\"action\":\"revoke\"}"}' >/dev/null 2>&1 || true
ros2 topic pub --once /go2/manual_cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}' \
  >/dev/null 2>&1 || true
ros2 topic info /cmd_vel 2>/dev/null || true

sudo systemctl stop go2-navigation.service go2-mapping.service 2>/dev/null || true

for pattern in \
  '/closed_loop_controller' '/scan_planner' '/global_localization' \
  '/transform_fusion' '/odom_tf_bridge_node' '/fastlio_mapping'; do
  pkill -TERM -f -- "${pattern}" 2>/dev/null || true
done

echo "[stop] PCT/SCAN navigation and mapping processes requested to stop"
echo "[stop] Web, sender, gateway and time services were preserved for diagnostics"
