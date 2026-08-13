#!/usr/bin/env bash
set -Eeuo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PACKAGE_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
WORKSPACE_DIR="$(cd "${PACKAGE_DIR}/../.." && pwd)"

set +u
source /opt/ros/foxy/setup.bash
set -u

cd "${WORKSPACE_DIR}"
colcon build --packages-select go2_control_gateway

sudo install -m 0644 \
  "${PACKAGE_DIR}/systemd/go2-motion-sender.service" \
  /etc/systemd/system/go2-motion-sender.service
sudo systemctl daemon-reload

echo "[gateway] installed external UDP sender unit; no service was enabled or started"
echo "[gateway] follow docs/deployment.md for staged cutover and rollback"
echo "[gateway] Web console is managed by src/Go2_web_console/scripts/install_web_console.sh"
