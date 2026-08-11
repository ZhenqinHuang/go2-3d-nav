#!/usr/bin/env bash
set -euo pipefail

WORKSPACE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
OUTPUT_ROOT="${WORKSPACE_ROOT}/artifacts/3d_nav_feasibility/baseline"
RUN_ID="$(date -u +%Y%m%dT%H%M%SZ)"
RUN_DIR="${OUTPUT_ROOT}/${RUN_ID}"

mkdir -p "${RUN_DIR}"

capture_shell() {
  local output_name="$1"
  local command="$2"
  bash -lc "${command}" >"${RUN_DIR}/${output_name}" 2>&1 || true
}

capture_shell system.txt '
  printf "timestamp="; date --iso-8601=seconds
  printf "hostname="; hostname
  printf "user="; whoami
  uname -a
  if [ -r /etc/os-release ]; then cat /etc/os-release; fi
  dpkg-query -W nvidia-l4t-core 2>/dev/null || true
  nvcc --version 2>/dev/null || true
  df -h / /home
'

capture_shell ros_doctor.txt '
  source /opt/ros/foxy/setup.bash
  ros2 doctor --report
'

capture_shell ros_topics.txt '
  source /opt/ros/foxy/setup.bash
  ros2 topic list -t
'

capture_shell ros_packages.txt '
  source /opt/ros/foxy/setup.bash
  ros2 pkg list
'

capture_shell ros_tf_topics.txt '
  source /opt/ros/foxy/setup.bash
  ros2 topic info --verbose /tf
  ros2 topic info --verbose /tf_static
  ros2 topic info --verbose /map_to_odom
  ros2 topic info --verbose /odom
'

capture_shell network.txt '
  ip -br link
  ip -br addr
  ip route
  ip route get 192.168.123.18
  ip route get 192.168.123.161
  ip route get 192.168.1.158
  ip route get 1.1.1.1
  ss -lunp | grep -E "15000|15001" || true
'

capture_shell services.txt '
  systemctl --no-pager --full status go2-motion-sender.service go2-console.service
  journalctl -u go2-motion-sender.service -n 100 --no-pager
'

capture_shell git_status.txt '
  for repo in \
    /home/nvidia/Go2_Nav_ws \
    /home/nvidia/PCT_planner \
    /home/nvidia/scan_planner_ros2_ws/src/SCAN-Planner-Ros2
  do
    printf "===== %s =====\n" "${repo}"
    if git -C "${repo}" rev-parse --is-inside-work-tree >/dev/null 2>&1; then
      git -C "${repo}" rev-parse HEAD
      (cd "${repo}" && git status --short)
    else
      printf "not-a-git-worktree\n"
    fi
  done
'

if command -v tegrastats >/dev/null 2>&1; then
  timeout 10s tegrastats --interval 1000 >"${RUN_DIR}/tegrastats.txt" 2>&1 || true
else
  printf "tegrastats unavailable\n" >"${RUN_DIR}/tegrastats.txt"
fi

find "${RUN_DIR}" -maxdepth 1 -type f ! -name "empty_files.txt" -size 0 -print >"${RUN_DIR}/empty_files.txt"
printf '%s\n' "${RUN_DIR}"
