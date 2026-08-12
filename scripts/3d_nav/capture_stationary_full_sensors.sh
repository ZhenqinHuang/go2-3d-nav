#!/usr/bin/env bash
set -Eeuo pipefail
umask 077
export LANG=C LC_ALL=C
export PATH=/usr/local/cuda/bin:/usr/bin:/bin
export PYTHONDONTWRITEBYTECODE=1

usage()
{
  cat >&2 <<'EOF'
Usage: capture_stationary_full_sensors.sh \
  --foxy-setup FILE --livox-setup FILE --fast-setup FILE \
  --rosbag-setup FILE \
  --fast-binary FILE --fast-params FILE \
  --realsense-setup FILE --librealsense-lib-dir DIR --rs-enumerate-devices FILE \
  --realsense-source-root DIR \
  --unitree-setup FILE \
  --d435-sdk-serial VALUE --d435-vid VALUE --d435-pid VALUE \
  --d435-asic-serial VALUE --d435-firmware VALUE --d435-usb-path VALUE \
  --d435-depth-profile 424,240,15 --d435-color-profile 424,240,15 \
  --d435-global-time-enabled true|false \
  --max-linear-speed VALUE --max-angular-speed VALUE \
  --max-position-drift VALUE --max-yaw-drift VALUE \
  --fast-reliability reliable|best_effort \
  --rate-observe-seconds SECONDS --livox-lidar-min-rate HZ \
  --livox-imu-min-rate HZ --fast-min-rate HZ --d435-min-rate HZ \
  --d435-tf-parent FRAME --d435-tf-child FRAME \
  --output-root DIR --duration SECONDS --validator FILE --contract FILE \
  [--control-observe-seconds SECONDS] [--preflight-init-only] \
  [--manual-handeye --unitree-cyclonedds-setup FILE \
    --unitree-interface IFACE --unitree-peer IPV4 \
    --unitree-bridge FILE --unitree-observer FILE --bridge-setup FILE]
EOF
}

die()
{
  printf '%s\n' "$*" >&2
  exit 2
}

reject_symlink_chain()
{
  local path="$1" current="" component
  case "${path}" in /*) ;; *) die "Path is not absolute: ${path}" ;; esac
  IFS='/' read -r -a components <<< "${path#/}"
  for component in "${components[@]}"; do
    test -n "${component}" || continue
    current="${current}/${component}"
    test ! -L "${current}" || die "Symlink path component refused: ${current}"
  done
}

canonical_file()
{
  local input="$1" variable="$2" resolved
  reject_symlink_chain "${input}"
  resolved="$(realpath -e -- "${input}")" || die "Missing file: ${input}"
  test -f "${resolved}" && test ! -L "${resolved}" || die "Unsafe file: ${input}"
  printf -v "${variable}" '%s' "${resolved}"
}

canonical_directory()
{
  local input="$1" variable="$2" resolved
  reject_symlink_chain "${input}"
  resolved="$(realpath -e -- "${input}")" || die "Missing directory: ${input}"
  test -d "${resolved}" && test ! -L "${resolved}" || die "Unsafe directory: ${input}"
  printf -v "${variable}" '%s' "${resolved}"
}

verify_output_parent_identity()
{
  test -d "${OUTPUT_ROOT}" && test ! -L "${OUTPUT_ROOT}" \
    && test "$(stat -Lc '%u' -- "${OUTPUT_ROOT}")" = "${OUTPUT_ROOT_UID}" \
    && test "$(stat -Lc '%a' -- "${OUTPUT_ROOT}")" = 700 \
    && test "$(stat -Lc '%d:%i' -- "${OUTPUT_ROOT}")" = "${OUTPUT_ROOT_DEVICE_INODE}"
}

release_lock()
{
  test "${LOCK_HELD}" = true || return 0
  verify_output_parent_identity || return 1
  test -d "${LOCK_DIR}" && test ! -L "${LOCK_DIR}" || return 1
  rmdir -- "${LOCK_DIR}" || return 1
  LOCK_HELD=false
}

record_phase()
{
  local state="$1" exit_code="$2" reason="$3"
  /usr/bin/python3 "${NODE_GATE}" phase \
    --output "${RUN_TMP}/phase-status.jsonl" --phase "${PHASE}" \
    --state "${state}" --exit-code "${exit_code}" --reason "${reason}"
}

controlled_source_preflight()
{
  local output="$1" source_script trace
  trace="${SOURCE_TRACE:-${PRIVATE_HOME}/source-trace.txt}"
  source_script="$(printf '%s\n' \
    'set -eo pipefail' \
    'set +u' \
    'source "${FOXY_SETUP}"' \
    'source "${LIVOX_SETUP}"' \
    'source "${FAST_SETUP}"' \
    'source "${REALSENSE_SETUP}"' \
    'source "${UNITREE_SETUP}"' \
    'test -z "${BRIDGE_SETUP:-}" || source "${BRIDGE_SETUP}"' \
    'set -u' \
    'env | LC_ALL=C sort')"
  /usr/bin/env -i HOME="${PRIVATE_HOME}" USER="$(id -un)" LOGNAME="$(id -un)" \
    LANG=C LC_ALL=C PATH=/usr/bin:/bin PYTHONDONTWRITEBYTECODE=1 \
    CAPTURE_ASSIGNED=1 SOURCE_TRACE="${trace}" \
    FOXY_SETUP="${FOXY_SETUP}" LIVOX_SETUP="${LIVOX_SETUP}" \
    FAST_SETUP="${FAST_SETUP}" REALSENSE_SETUP="${REALSENSE_SETUP}" \
    UNITREE_SETUP="${UNITREE_SETUP}" BRIDGE_SETUP="${BRIDGE_SETUP:-}" \
    /bin/bash --noprofile --norc -c "${source_script}" > "${output}"
}

start_process()
{
  local name="$1" pid pgid
  shift
  printf '%q ' "$@" > "${RUN_TMP}/evidence/command-${name}.txt" || return 1
  printf '\n' >> "${RUN_TMP}/evidence/command-${name}.txt" || return 1
  setsid "$@" > "${RUN_TMP}/logs/${name}.stdout-stderr.txt" 2>&1 &
  pid=$!
  pgid="${pid}"
  PROCESS_PID["${name}"]="${pid}"
  PROCESS_PGID["${name}"]="${pgid}"
  printf 'pid=%s\npgid=%s\n' "${pid}" "${pgid}" \
    > "${RUN_TMP}/evidence/process-${name}.txt" || return 1
  sleep 1 || return 1
  if ! kill -0 -- "-${pgid}" 2>/dev/null; then
    wait "${pid}" 2>/dev/null || true
    unset 'PROCESS_PID['"${name}"']' 'PROCESS_PGID['"${name}"']'
    return 1
  fi
  if ! kill -0 "${pid}" 2>/dev/null; then
    return 1
  fi
  if test "$(ps -o pgid= -p "${pid}" | tr -d ' ')" != "${pgid}"; then
    return 1
  fi
}

wait_for_exit()
{
  local pid="$1" attempt
  for attempt in $(seq 1 15); do
    kill -0 "${pid}" 2>/dev/null || return 0
    sleep 1
  done
  return 1
}

wait_for_group_exit()
{
  local pgid="$1" attempt
  for attempt in $(seq 1 15); do
    kill -0 -- "-${pgid}" 2>/dev/null || return 0
    sleep 1
  done
  return 1
}

stop_process()
{
  local name pid pgid stopped=true
  name="$1"
  pid="${PROCESS_PID[${name}]:-}"
  pgid="${PROCESS_PGID[${name}]:-}"
  test -n "${pid}" || return 0
  if kill -0 -- "-${pgid}" 2>/dev/null; then
    kill -INT -- "-${pgid}" 2>/dev/null || true
    if ! wait_for_group_exit "${pgid}"; then
      kill -TERM -- "-${pgid}" 2>/dev/null || true
      if ! wait_for_group_exit "${pgid}"; then
        kill -KILL -- "-${pgid}" 2>/dev/null || true
        wait_for_group_exit "${pgid}" || stopped=false
      fi
    fi
  fi
  wait "${pid}" 2>/dev/null || true
  unset 'PROCESS_PID['"${name}"']' 'PROCESS_PGID['"${name}"']'
  printf '%s\t%s\n' "${name}" "$(date -u +%Y-%m-%dT%H:%M:%SZ)" \
    >> "${RUN_TMP}/evidence/stop-order.tsv" || stopped=false
  test "${stopped}" = true
}

collect_process_result()
{
  local name pid process_rc
  name="$1"
  pid="${PROCESS_PID[${name}]:-}"
  test -n "${pid}" || return 1
  wait_for_exit "${pid}" || return 1
  set +e
  wait "${pid}"
  process_rc=$?
  set -e
  unset 'PROCESS_PID['"${name}"']' 'PROCESS_PGID['"${name}"']'
  test "${process_rc}" = 0
}

remember_first_error()
{
  local phase="$1" reason="$2"
  if test -z "${FIRST_ERROR_PHASE}"; then
    FIRST_ERROR_PHASE="${phase}"
    FIRST_ERROR_REASON="${reason}"
  fi
}

begin_phase()
{
  PHASE="$1"
  record_phase start 0 started
}

pass_phase()
{
  record_phase pass 0 passed
}

fail_runtime()
{
  local reason="$1"
  remember_first_error "${PHASE}" "${reason}"
  REASON="${reason}"
  record_phase fail 1 "${reason}" || true
  exit 1
}

on_runtime_error()
{
  local exit_code=$? failed_command="${BASH_COMMAND}"
  remember_first_error "${PHASE}" "command-failed:${failed_command}"
  REASON="command-failed:${failed_command}"
  return "${exit_code}"
}

cleanup_processes()
{
  local failed=false
  stop_process "bag" || failed=true
  if test "${BAG_STARTED}" = true && test "${BAG_INTEGRITY_DONE}" = false \
    && test -d "${BAG_PATH}"; then
    if ! /usr/bin/python3 "${NODE_GATE}" bag-integrity --bag "${BAG_PATH}" \
      > "${RUN_TMP}/evidence/bag-integrity.json"; then
      remember_first_error bag-flush bag-integrity-failed
      failed=true
    else
      BAG_INTEGRITY_DONE=true
    fi
  fi
  stop_process "livox_rate_bag" || failed=true
  if test "${LIVOX_RATE_BAG_STARTED}" = true \
    && test "${LIVOX_RATE_BAG_INTEGRITY_DONE}" = false \
    && test -d "${LIVOX_RATE_BAG_PATH}"; then
    if ! /usr/bin/python3 "${NODE_GATE}" bag-integrity --bag "${LIVOX_RATE_BAG_PATH}" \
      > "${RUN_TMP}/evidence/livox-raw-bag-integrity.json"; then
      remember_first_error livox-raw-bag-flush bag-integrity-failed
      failed=true
    else
      LIVOX_RATE_BAG_INTEGRITY_DONE=true
    fi
  fi
  stop_process "stationary_monitor" || failed=true
  stop_process "manual_observer" || failed=true
  stop_process "unitree_bridge" || failed=true
  stop_process "tf_static_watchdog" || failed=true
  stop_process "tf_dynamic_watchdog" || failed=true
  stop_process "d435" || failed=true
  stop_process "fast" || failed=true
  stop_process "livox" || failed=true
  stop_process "safety_supervisor" || failed=true
  stop_process "control_cmd" || failed=true
  stop_process "control_manual" || failed=true
  stop_process "control_api" || failed=true
  test "${failed}" = false
}

assert_process_alive()
{
  local name pid
  name="$1"
  pid="${PROCESS_PID[${name}]:-}"
  test -n "${pid}" && kill -0 "${pid}" 2>/dev/null
}

wait_ready_file()
{
  local process_name="$1" ready_file="$2" timeout_seconds="$3" attempt
  for attempt in $(seq 1 "${timeout_seconds}"); do
    if test -s "${ready_file}" && test ! -L "${ready_file}" \
      && assert_process_alive "${process_name}"; then
      return 0
    fi
    assert_process_alive "${process_name}" || return 1
    sleep 1
  done
  return 1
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

manifest_value()
{
  local file="$1" key="$2"
  awk -v key="${key}" '
    index($0, key "=") == 1 {count += 1; value = substr($0, length(key) + 2)}
    END {if (count != 1) exit 1; print value}
  ' "${file}"
}

verify_rosbag_builder_manifest()
{
  local manifest="$1" setup="$2" module="$3" prefix="$4" builder transport
  builder="${SCRIPT_DIR}/build_rosbag2_capture_staging.sh"
  transport="${prefix}/lib/librosbag2_transport.so"
  test "$(basename -- "${prefix}")" = install || return 1
  test "${manifest}" = "$(dirname -- "${prefix}")/manifest.txt" || return 1
  for file in "${manifest}" "${setup}" "${module}" "${builder}" "${transport}"; do
    test -f "${file}" && test ! -L "${file}" || return 1
  done
  test "$(manifest_value "${manifest}" status)" = success || return 1
  test "$(manifest_value "${manifest}" upstream_commit)" \
    = 77f5a51b4d5cd70ea6a78d53cffe964e3b9afaf7 || return 1
  test "$(manifest_value "${manifest}" patch_sha256)" = "${ROSBAG_PATCH_SHA256}" \
    || return 1
  test "$(manifest_value "${manifest}" builder_sha256)" \
    = "$(/usr/bin/sha256sum -- "${builder}" | cut -d' ' -f1)" || return 1
  test "$(manifest_value "${manifest}" install_setup)" = "${setup}" || return 1
  test "$(manifest_value "${manifest}" install_setup_sha256)" \
    = "$(/usr/bin/sha256sum -- "${setup}" | cut -d' ' -f1)" || return 1
  test "$(manifest_value "${manifest}" transport_library)" = "${transport}" || return 1
  test "$(manifest_value "${manifest}" transport_library_sha256)" \
    = "$(/usr/bin/sha256sum -- "${transport}" | cut -d' ' -f1)" || return 1
  test "$(manifest_value "${manifest}" python_extension)" = "${module}" || return 1
  test "$(manifest_value "${manifest}" python_extension_sha256)" \
    = "$(/usr/bin/sha256sum -- "${module}" | cut -d' ' -f1)" || return 1
}

verify_private_rosbag()
{
  local expected_prefix script module_path prefix manifest
  expected_prefix="$(dirname -- "${ROSBAG_SETUP}")"
  script="$(environment_script bag)" || return 1
  controlled_environment /bin/bash --noprofile --norc -c "${script}" _ \
    /usr/bin/python3 -c 'from pathlib import Path; from rosbag2_transport import _rosbag2_transport_py as module; print(Path(module.__file__).resolve())' \
    > "${RUN_TMP}/evidence/rosbag-runtime-module-path.txt" || return 1
  controlled_environment /bin/bash --noprofile --norc -c "${script}" _ \
    ros2 pkg prefix rosbag2_transport \
    > "${RUN_TMP}/evidence/rosbag-runtime-prefix.txt" || return 1
  module_path="$(tr -d '\r\n' < "${RUN_TMP}/evidence/rosbag-runtime-module-path.txt")"
  prefix="$(tr -d '\r\n' < "${RUN_TMP}/evidence/rosbag-runtime-prefix.txt")"
  case "${module_path}" in "${expected_prefix}"/*) ;; *) return 1;; esac
  test "${prefix}" = "${expected_prefix}" || return 1
  grep -Fq '<version>0.3.11</version>' \
    "${expected_prefix}/share/rosbag2_transport/package.xml" || return 1
  controlled_environment /bin/bash --noprofile --norc -c "${script}" _ \
    ldd "${module_path}" > "${RUN_TMP}/evidence/rosbag-runtime-module.ldd.txt" \
    || return 1
  reject_unresolved_ldd "${RUN_TMP}/evidence/rosbag-runtime-module.ldd.txt" || return 1
  require_exact_ldd_target "${RUN_TMP}/evidence/rosbag-runtime-module.ldd.txt" \
    "${expected_prefix}/lib/librosbag2_transport.so" || return 1
  manifest="$(dirname -- "${expected_prefix}")/manifest.txt"
  verify_rosbag_builder_manifest "${manifest}" "${ROSBAG_SETUP}" \
    "${module_path}" "${prefix}" || return 1
  ROSBAG_RUNTIME_MODULE="${module_path}"
  ROSBAG_RUNTIME_PREFIX="${prefix}"
  ROSBAG_RUNTIME_MANIFEST="${manifest}"
  ROSBAG_RUNTIME_MANIFEST_SHA256="$(/usr/bin/sha256sum -- "${manifest}" | cut -d' ' -f1)"
}

wait_for_rosbag_subscriptions()
{
  local process_name="$1" attempt log marker_rc expected observed
  shift
  test "$#" -gt 0 || return 1
  log="${RUN_TMP}/logs/${process_name}.stdout-stderr.txt"
  expected="${RUN_TMP}/evidence/${process_name}-subscriptions-expected.txt"
  observed="${RUN_TMP}/evidence/${process_name}-subscriptions.txt"
  printf '%s\n' "$@" | LC_ALL=C sort -u > "${expected}" || return 1
  test "$(wc -l < "${expected}")" = "$#" || return 1
  for attempt in $(seq 1 15); do
    assert_process_alive "${process_name}" || return 1
    if grep -Fq 'All requested topics are subscribed. Stopping discovery...' "${log}"; then
      sed -n "s/.*Subscribed to topic '\([^']*\)'.*/\1/p" "${log}" \
        | LC_ALL=C sort -u > "${observed}" || return 1
      cmp -- "${expected}" "${observed}" || return 1
      assert_process_alive "${process_name}"
      return
    else
      marker_rc=$?
      test "${marker_rc}" = 1 || return 1
    fi
    test "${attempt}" -lt 15 || return 1
    sleep 1 || return 1
  done
  return 1
}

require_fresh_file()
{
  local path="$1" maximum_age="$2" now modified
  test -f "${path}" && test ! -L "${path}" || return 1
  now="$(date +%s)" || return 1
  modified="$(stat -Lc '%Y' -- "${path}")" || return 1
  test "$((now - modified))" -le "${maximum_age}"
}

environment_script()
{
  case "$1" in
    livox) printf '%s\n' 'set -eo pipefail; set +u; source "${FOXY_SETUP}"; source "${LIVOX_SETUP}"; set -u; exec "$@"';;
    fast) printf '%s\n' 'set -eo pipefail; set +u; source "${FOXY_SETUP}"; source "${LIVOX_SETUP}"; source "${FAST_SETUP}"; set -u; exec "$@"';;
    realsense) printf '%s\n' 'set -eo pipefail; set +u; source "${FOXY_SETUP}"; source "${REALSENSE_SETUP}"; set -u; export LD_LIBRARY_PATH="${LIBREALSENSE_LIB_DIR}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"; exec "$@"';;
    bag) printf '%s\n' 'set -eo pipefail; set +u; source "${FOXY_SETUP}"; source "${LIVOX_SETUP}"; source "${FAST_SETUP}"; source "${REALSENSE_SETUP}"; source "${UNITREE_SETUP}"; test -z "${BRIDGE_SETUP:-}" || source "${BRIDGE_SETUP}"; source "${ROSBAG_SETUP}"; set -u; export LD_LIBRARY_PATH="${LIBREALSENSE_LIB_DIR}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"; exec "$@"';;
    all) printf '%s\n' 'set -eo pipefail; set +u; source "${FOXY_SETUP}"; source "${LIVOX_SETUP}"; source "${FAST_SETUP}"; source "${REALSENSE_SETUP}"; source "${UNITREE_SETUP}"; test -z "${BRIDGE_SETUP:-}" || source "${BRIDGE_SETUP}"; set -u; export LD_LIBRARY_PATH="${LIBREALSENSE_LIB_DIR}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"; exec "$@"';;
    unitree) printf '%s\n' 'set -eo pipefail; set +u; source "${FOXY_SETUP}"; source "${UNITREE_CYCLONEDDS_SETUP}"; source "${BRIDGE_SETUP}"; set -u; export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp UNITREE_INTERFACE UNITREE_PEER CYCLONEDDS_URI="${UNITREE_CYCLONEDDS_URI}"; exec "$@"';;
    *) return 1;;
  esac
}

controlled_environment()
{
  /usr/bin/env -i HOME="${PRIVATE_HOME}" USER="$(id -un)" LOGNAME="$(id -un)" \
    LANG=C LC_ALL=C PATH=/usr/local/cuda/bin:/usr/bin:/bin \
    PYTHONDONTWRITEBYTECODE=1 \
    ROS_DOMAIN_ID=0 ROS2CLI_DISABLE_DAEMON=1 \
    ROS_HOME="${PRIVATE_HOME}/.ros" ROS_LOG_DIR="${RUN_TMP}/logs/ros" \
    FOXY_SETUP="${FOXY_SETUP}" LIVOX_SETUP="${LIVOX_SETUP}" \
    FAST_SETUP="${FAST_SETUP}" REALSENSE_SETUP="${REALSENSE_SETUP}" \
    UNITREE_SETUP="${UNITREE_SETUP}" BRIDGE_SETUP="${BRIDGE_SETUP:-}" ROSBAG_SETUP="${ROSBAG_SETUP}" \
    UNITREE_CYCLONEDDS_SETUP="${UNITREE_CYCLONEDDS_SETUP:-}" \
    UNITREE_INTERFACE="${UNITREE_INTERFACE:-}" UNITREE_PEER="${UNITREE_PEER:-}" \
    UNITREE_CYCLONEDDS_URI="${UNITREE_CYCLONEDDS_URI:-}" \
    LIBREALSENSE_LIB_DIR="${LIBREALSENSE_LIB_DIR}" \
    "$@"
}

run_ros_cli()
{
  local script
  script="$(environment_script all)" || return 1
  controlled_environment /bin/bash --noprofile --norc -c "${script}" _ "$@"
}

start_ros_process()
{
  local name="$1" mode="$2" script
  shift 2
  script="$(environment_script "${mode}")" || return 1
  start_process "${name}" /usr/bin/env -i HOME="${PRIVATE_HOME}" \
    USER="$(id -un)" LOGNAME="$(id -un)" LANG=C LC_ALL=C \
    PATH=/usr/local/cuda/bin:/usr/bin:/bin PYTHONDONTWRITEBYTECODE=1 ROS_DOMAIN_ID=0 \
    ROS2CLI_DISABLE_DAEMON=1 ROS_HOME="${PRIVATE_HOME}/.ros" \
    ROS_LOG_DIR="${RUN_TMP}/logs/ros" FOXY_SETUP="${FOXY_SETUP}" \
    LIVOX_SETUP="${LIVOX_SETUP}" FAST_SETUP="${FAST_SETUP}" \
    REALSENSE_SETUP="${REALSENSE_SETUP}" UNITREE_SETUP="${UNITREE_SETUP}" BRIDGE_SETUP="${BRIDGE_SETUP:-}" \
    UNITREE_CYCLONEDDS_SETUP="${UNITREE_CYCLONEDDS_SETUP:-}" \
    UNITREE_INTERFACE="${UNITREE_INTERFACE:-}" UNITREE_PEER="${UNITREE_PEER:-}" \
    UNITREE_CYCLONEDDS_URI="${UNITREE_CYCLONEDDS_URI:-}" \
    ROSBAG_SETUP="${ROSBAG_SETUP}" LIBREALSENSE_LIB_DIR="${LIBREALSENSE_LIB_DIR}" \
    /bin/bash --noprofile --norc -c "${script}" _ "$@"
}

wait_for_graph_discovery()
{
  local process_name="$1" timeout_seconds="$2" attempt probe_rc
  shift 2
  for attempt in $(seq 1 "${timeout_seconds}"); do
    assert_process_alive "${process_name}" || return 1
    if "$@"; then
      assert_process_alive "${process_name}" || return 1
      return 0
    else
      probe_rc=$?
    fi
    assert_process_alive "${process_name}" || return 1
    test "${probe_rc}" -eq 3 || return "${probe_rc}"
    test "${attempt}" -lt "${timeout_seconds}" || return 1
    sleep 1 || return 1
  done
  return 1
}

probe_topic_owner()
{
  local topic="$1" label="$2" node="$3" message_type="$4"
  local reliability="$5" durability="$6" info owner
  info="${RUN_TMP}/evidence/topic-${label}.txt"
  owner="${RUN_TMP}/evidence/topic-${label}-owner.json"
  if run_ros_cli ros2 topic info --verbose "${topic}" > "${info}" 2>&1; then
    /usr/bin/python3 "${NODE_GATE}" topic-owner --input "${info}" \
      --node "${node}" --type "${message_type}" \
      --reliability "${reliability}" --durability "${durability}" \
      --allow-pending > "${owner}"
    return $?
  fi
  if grep -Eqi 'unknown topic|does not appear' "${info}"; then
    return 3
  fi
  return 2
}

wait_for_topic_owner()
{
  local topic="$1" label="$2" node="$3" message_type="$4"
  local reliability="$5" durability="$6" process_name="$7"
  wait_for_graph_discovery "${process_name}" 30 probe_topic_owner \
    "${topic}" "${label}" "${node}" "${message_type}" \
    "${reliability}" "${durability}"
}

probe_fast_node_identity()
{
  local raw gate
  raw="${RUN_TMP}/evidence/fast-node-list.txt"
  gate="${RUN_TMP}/evidence/fast-node-gate.json"
  run_ros_cli ros2 node list --no-daemon > "${raw}" 2>&1 || return 2
  /usr/bin/python3 "${NODE_GATE}" unique-node --input "${raw}" \
    --allow-pending > "${gate}"
}

check_topic_owner_once()
{
  local topic="$1" label="$2" node="$3" message_type="$4"
  local reliability="$5" durability="$6" info owner
  info="${RUN_TMP}/evidence/topic-${label}.txt"
  owner="${RUN_TMP}/evidence/topic-${label}-owner.json"
  run_ros_cli ros2 topic info --verbose "${topic}" > "${info}" 2>&1 \
    && /usr/bin/python3 "${NODE_GATE}" topic-owner --input "${info}" \
      --node "${node}" --type "${message_type}" \
      --reliability "${reliability}" --durability "${durability}" > "${owner}"
}

run_rate_probe()
{
  local topic="$1" label="$2" message_type="$3" expected_frame="$4" minimum_rate="$5"
  shift 5
  run_ros_cli /usr/bin/python3 -u "${RATE_PROBE}" --topic "${topic}" \
    --type "${message_type}" --duration "${RATE_OBSERVE_SECONDS}" \
    --min-count 2 --min-rate "${minimum_rate}" --expected-frame "${expected_frame}" \
    "$@" > "${RUN_TMP}/evidence/rate-${label}.json"
}

run_tf_edge_probe()
{
  local topic="$1" label="$2" parent="$3" child="$4" minimum_count="$5"
  local minimum_rate="$6" reliability="$7" durability="$8"
  run_ros_cli /usr/bin/python3 -u "${RATE_PROBE}" --topic "${topic}" \
    --type tf2_msgs/msg/TFMessage --duration "${RATE_OBSERVE_SECONDS}" \
    --min-count "${minimum_count}" --min-rate "${minimum_rate}" \
    --reliability "${reliability}" --durability "${durability}" \
    --tf-edge-ready-timeout 10 \
    --tf-edge-parent "${parent}" --tf-edge-child "${child}" \
    > "${RUN_TMP}/evidence/tf-edge-probe-${label}.json"
}

require_false_parameter()
{
  local name="$1" safe="${1//./-}" output
  output="${RUN_TMP}/evidence/fast-param-${safe}.txt"
  run_ros_cli ros2 param get /laser_mapping "${name}" --hide-type > "${output}" 2>&1 \
    || return 1
  grep -Fxiq 'false' "${output}"
}

get_parameter_value()
{
  local node="$1" name="$2" output="$3"
  run_ros_cli ros2 param get "${node}" "${name}" --hide-type > "${output}" 2>&1 \
    || return 1
  tail -n 1 "${output}"
}

require_zero_publishers()
{
  local topic="$1" label="$2" output
  output="${RUN_TMP}/evidence/isolated-${label}-topic-info.txt"
  if ! run_ros_cli ros2 topic info --verbose "${topic}" > "${output}" 2>&1; then
    grep -Eqi 'unknown topic|does not appear' "${output}" || return 1
  fi
  /usr/bin/python3 "${NODE_GATE}" zero-publishers --input "${output}" \
    > "${RUN_TMP}/evidence/isolated-${label}-zero-publishers.json"
}

snapshot_control_publishers()
{
  local label="$1" topic safe output entries=()
  for topic in /cmd_vel /go2/manual_cmd_vel /api/sport/request; do
    safe="${topic#/}"; safe="${safe//\//-}"
    output="${RUN_TMP}/evidence/control-${label}-${safe}-topic-info.txt"
    if ! run_ros_cli ros2 topic info --verbose "${topic}" > "${output}" 2>&1; then
      grep -Eqi 'unknown topic|does not appear' "${output}" || return 1
    fi
    entries+=(--entry "${topic}=${output}")
  done
  /usr/bin/python3 "${NODE_GATE}" publisher-snapshot "${entries[@]}" \
    > "${RUN_TMP}/evidence/control-publishers-${label}.json"
}

snapshot_node_graph()
{
  local label="$1" raw
  raw="${RUN_TMP}/evidence/node-graph-${label}.txt"
  run_ros_cli ros2 node list > "${raw}" 2>&1 \
    && /usr/bin/python3 "${NODE_GATE}" node-graph --input "${raw}" \
      > "${RUN_TMP}/evidence/node-graph-${label}.json"
}

wait_for_node_graph_convergence()
{
  local attempt rc comparison processes=()
  comparison="${RUN_TMP}/evidence/node-graph-comparison.json"
  if test "${MANUAL_HANDEYE}" = true; then
    processes=(
      --process "unitree_bridge=${RUN_TMP}/evidence/process-unitree_bridge.txt"
      --process "manual_observer=${RUN_TMP}/evidence/process-manual_observer.txt"
    )
  else
    processes=(
      --process "control_cmd=${RUN_TMP}/evidence/process-control_cmd.txt"
      --process "control_manual=${RUN_TMP}/evidence/process-control_manual.txt"
      --process "control_api=${RUN_TMP}/evidence/process-control_api.txt"
      --process "stationary_monitor=${RUN_TMP}/evidence/process-stationary_monitor.txt"
    )
  fi
  processes+=(
    --process "tf_dynamic_watchdog=${RUN_TMP}/evidence/process-tf_dynamic_watchdog.txt"
    --process "tf_static_watchdog=${RUN_TMP}/evidence/process-tf_static_watchdog.txt"
  )
  for attempt in $(seq 1 30); do
    snapshot_node_graph after || return 1
    if /usr/bin/python3 "${NODE_GATE}" node-graph-convergence \
      --before "${RUN_TMP}/evidence/node-graph-before.json" \
      --after "${RUN_TMP}/evidence/node-graph-after.json" \
      "${processes[@]}" \
      > "${comparison}"; then
      return 0
    else
      rc=$?
    fi
    case "${rc}" in
      3) sleep 1;;
      *) return 1;;
    esac
  done
  return 1
}

run_silence_probe()
{
  local topic="$1" label="$2" message_type="$3"
  if test "${MANUAL_HANDEYE}" = true; then
    printf '{"manual_remote_control":true,"topic":"%s"}\n' "${topic}" \
      > "${RUN_TMP}/evidence/control-silence-${label}.json"
    return 0
  fi
  run_ros_cli /usr/bin/python3 -u "${RATE_PROBE}" --topic "${topic}" \
    --type "${message_type}" --duration "${CONTROL_OBSERVE_SECONDS}" \
    --max-count 0 > "${RUN_TMP}/evidence/control-silence-${label}.json"
}

start_control_watchdog()
{
  local name="$1" topic="$2" message_type="$3" watchdog_duration ready
  watchdog_duration=$((CAPTURE_DURATION + 300))
  if test "${MANUAL_HANDEYE}" = true; then
    watchdog_duration=$((CAPTURE_DURATION + 900))
    start_process "${name}" /usr/bin/sleep "${watchdog_duration}"
    return
  fi
  ready="${RUN_TMP}/evidence/control-watchdog-ready-${name}.json"
  start_ros_process "${name}" all /usr/bin/python3 -u "${RATE_PROBE}" \
    --topic "${topic}" --type "${message_type}" --duration "${watchdog_duration}" \
    --max-count 0 --fail-on-first-message --ready-file "${ready}" \
    || return 1
  wait_ready_file "${name}" "${ready}" 30 \
    && grep -Fq '"subscription_created":true' "${ready}" \
    && grep -Fq '"topic":"'"${topic}"'"' "${ready}"
}

start_tf_owner_watchdog()
{
  local name="$1" topic="$2" node="$3" reliability="$4" durability="$5"
  local expected_owner="$6" watchdog_duration ready evidence
  watchdog_duration=$((CAPTURE_DURATION + 300))
  ready="${RUN_TMP}/evidence/${name}-ready.json"
  evidence="${RUN_TMP}/evidence/${name}-owner.json"
  start_ros_process "${name}" all /usr/bin/python3 -u "${NODE_GATE}" \
    topic-owner-watch --topic "${topic}" --node "${node}" \
    --type tf2_msgs/msg/TFMessage --reliability "${reliability}" \
    --durability "${durability}" --expected-owner "${expected_owner}" \
    --evidence "${evidence}" \
    --ready-file "${ready}" --duration "${watchdog_duration}" \
    --poll-seconds 1.0 || return 1
  wait_ready_file "${name}" "${ready}" 30
}

start_safety_supervisor()
{
  local name="$1" ready script parent_pid
  parent_pid="$$"
  ready="${RUN_TMP}/evidence/safety-supervisor-ready.txt"
  script='set -euo pipefail
parent_pid="$1"; evidence_dir="$2"; ready="$3"; shift 3
self_pgid="$(ps -o pgid= -p "$$" | tr -d " ")"
printf "parent_pid=%s\n" "${parent_pid}" > "${ready}"
while :; do
  for watched_pid in "$@"; do
    if ! kill -0 "${watched_pid}" 2>/dev/null; then
      printf "watchdog_pid=%s\ntimestamp=%s\n" "${watched_pid}" \
        "$(date -u +%Y-%m-%dT%H:%M:%SZ)" \
        > "${evidence_dir}/safety-supervisor-trigger.txt"
      for process_file in "${evidence_dir}"/process-*.txt; do
        test -f "${process_file}" || continue
        observed_pgid="$(sed -nE "s/^pgid=([0-9]+)$/\\1/p" "${process_file}")"
        case "${observed_pgid}" in
          ""|*[!0-9]*) continue;;
        esac
        if test "${observed_pgid}" != "${self_pgid}"; then
          kill -TERM -- "-${observed_pgid}" 2>/dev/null || true
        fi
      done
      kill -TERM "${parent_pid}" 2>/dev/null || true
      exit 1
    fi
  done
  sleep 0.2
done'
  start_process "${name}" /bin/bash --noprofile --norc -c "${script}" _ \
    "${parent_pid}" "${RUN_TMP}/evidence" "${ready}" \
    "${PROCESS_PID[control_cmd]}" "${PROCESS_PID[control_manual]}" \
    "${PROCESS_PID[control_api]}" || return 1
  wait_ready_file "${name}" "${ready}" 30
}

write_realsense_provenance()
{
  local partial="${RUN_TMP}/evidence/realsense-provenance.partial"
  /usr/bin/python3 - "${partial}" "${REALSENSE_SOURCE_ROOT}" \
    "${REALSENSE_SOURCE_HEAD}" "${REALSENSE_SOURCE_TAG}" \
    "${REALSENSE_PACKAGE_VERSION}" "${REALSENSE_BUILD_BANNER}" \
    "${REALSENSE_ALIGN_ENABLED}" "${REALSENSE_RUNTIME_STARTED}" <<'PY' || return 1
import json, os, sys
(
    path, source_root, head, tag, package_version, build_banner,
    align_enabled, runtime_started,
) = sys.argv[1:]
if runtime_started not in {"true", "false"}:
    raise SystemExit(1)
if build_banner:
    status = "source-and-runtime-observed"
elif runtime_started == "true":
    status = "source-observed-runtime-banner-unavailable"
else:
    status = "source-observed-runtime-not-started"
payload = {
    "status": status,
    "source_root": source_root,
    "source_head": head,
    "source_tag": tag or None,
    "package_version": package_version,
    "build_banner": build_banner or None,
    "banner_equals_package_version": (
        build_banner == package_version if build_banner and package_version else None
    ),
    "align_parameter":"align.enable",
    "align_enabled": (align_enabled == "true" if align_enabled else None),
}
with open(path, "x", encoding="utf-8") as output:
    json.dump(payload, output, sort_keys=True, separators=(",", ":"))
    output.write("\n")
os.chmod(path, 0o600)
PY
  mv -T -- "${partial}" "${RUN_TMP}/evidence/realsense-provenance.json" || return 1
}

capture_realsense_source_provenance()
{
  local git_env=(/usr/bin/env -i HOME="${PRIVATE_HOME}" USER="$(id -un)" \
    LOGNAME="$(id -un)" LANG=C LC_ALL=C PATH=/usr/bin:/bin \
    GIT_OPTIONAL_LOCKS=0 GIT_CONFIG_NOSYSTEM=1)
  "${git_env[@]}" /usr/bin/git -C "${REALSENSE_SOURCE_ROOT}" \
    rev-parse --show-toplevel \
    > "${RUN_TMP}/evidence/realsense-source-toplevel.txt" 2>&1 || return 1
  test "$(tr -d '\r\n' \
    < "${RUN_TMP}/evidence/realsense-source-toplevel.txt")" = "${REALSENSE_SOURCE_ROOT}" \
    || return 1
  "${git_env[@]}" /usr/bin/git -C "${REALSENSE_SOURCE_ROOT}" rev-parse --verify HEAD \
    > "${RUN_TMP}/evidence/realsense-source-head.txt" 2>&1 || return 1
  REALSENSE_SOURCE_HEAD="$(tr -d '\r\n' < "${RUN_TMP}/evidence/realsense-source-head.txt")"
  [[ "${REALSENSE_SOURCE_HEAD}" =~ ^[0-9a-f]{40}$ ]] || return 1
  "${git_env[@]}" /usr/bin/git -C "${REALSENSE_SOURCE_ROOT}" status --short \
    > "${RUN_TMP}/evidence/realsense-source-status.txt" 2>&1 || return 1
  test ! -s "${RUN_TMP}/evidence/realsense-source-status.txt" \
    || fail_runtime realsense-source-dirty
  if "${git_env[@]}" /usr/bin/git -C "${REALSENSE_SOURCE_ROOT}" \
      describe --tags --exact-match HEAD \
      > "${RUN_TMP}/evidence/realsense-source-tag.txt" 2>/dev/null; then
    REALSENSE_SOURCE_TAG="$(tr -d '\r\n' < "${RUN_TMP}/evidence/realsense-source-tag.txt")"
  else
    REALSENSE_SOURCE_TAG=
    : > "${RUN_TMP}/evidence/realsense-source-tag.txt"
  fi
  /usr/bin/python3 - "${REALSENSE_SOURCE_ROOT}/realsense2_camera/package.xml" \
    "${RUN_TMP}/evidence/realsense-package-version.txt" <<'PY' || return 1
import os, re, sys
import xml.etree.ElementTree as ET
source, output = sys.argv[1:]
version = (ET.parse(source).getroot().findtext("version") or "").strip()
if not re.fullmatch(r"[0-9A-Za-z][0-9A-Za-z.+_-]*", version):
    raise SystemExit(1)
with open(output, "x", encoding="utf-8") as stream:
    stream.write(version + "\n")
os.chmod(output, 0o600)
PY
  REALSENSE_PACKAGE_VERSION="$(tr -d '\r\n' \
    < "${RUN_TMP}/evidence/realsense-package-version.txt")"
  write_realsense_provenance
}

capture_realsense_runtime_banner()
{
  /usr/bin/python3 - "${RUN_TMP}/logs/d435.stdout-stderr.txt" \
    "${RUN_TMP}/evidence/realsense-build-banner.txt" <<'PY' || return 1
import os, re, sys
source, output = sys.argv[1:]
text = open(source, encoding="utf-8", errors="replace").read()
versions = sorted(set(re.findall(r"RealSense ROS v([0-9A-Za-z][0-9A-Za-z.+_-]*)", text)))
if len(versions) != 1:
    raise SystemExit(1)
with open(output, "x", encoding="utf-8") as stream:
    stream.write(versions[0] + "\n")
os.chmod(output, 0o600)
PY
  REALSENSE_BUILD_BANNER="$(tr -d '\r\n' \
    < "${RUN_TMP}/evidence/realsense-build-banner.txt")"
  write_realsense_provenance
}

write_final_manifest()
{
  local exit_code="$1" partial="${RUN_TMP}/manifest.partial"
  /usr/bin/python3 - "${partial}" "${RUN_STATUS}" "${exit_code}" "${PHASE}" \
    "${REASON}" "${PREFLIGHT_ONLY}" "${RAW_SUCCESS}" "${FUSION_COMPLETE}" \
    "${VALIDATOR_VALID}" "${FAILED_EDGE_GROUPS_JSON}" "${FIRST_ERROR_PHASE}" \
    "${FIRST_ERROR_REASON}" "${FAST_RELIABILITY}" \
    "${RUN_TMP}/evidence/realsense-provenance.json" \
    "${D435_DEPTH_PROFILE}" "${D435_COLOR_PROFILE}" \
    "${RUN_TMP}/evidence/d435-params.json" "${ROSBAG_SETUP}" \
    "${ROSBAG_RUNTIME_MODULE}" "${ROSBAG_RUNTIME_PREFIX}" \
    "${ROSBAG_RUNTIME_MANIFEST}" "${ROSBAG_RUNTIME_MANIFEST_SHA256}" <<'PY'
import json, os, sys
(
    path, status, exit_code, phase, reason, preflight, raw_success,
    fusion_complete, validator_valid, failed_edges, first_phase, first_reason,
    fast_reliability, realsense_provenance_path, requested_depth,
    requested_color, d435_params_path, rosbag_setup, rosbag_module,
    rosbag_prefix, rosbag_manifest, rosbag_manifest_sha256,
) = sys.argv[1:]
try:
    with open(realsense_provenance_path, encoding="utf-8") as source:
        realsense_provenance = json.load(source)
except (OSError, json.JSONDecodeError):
    realsense_provenance = {"status": "unavailable"}
try:
    with open(d435_params_path, encoding="utf-8") as source:
        observed = json.load(source)
    observed_profiles = {
        "depth": observed["depth_profile"],
        "color": observed["color_profile"],
    }
except (OSError, KeyError, json.JSONDecodeError):
    observed_profiles = None
payload = {
    "status": status,
    "exit_code": int(exit_code),
    "phase": phase,
    "reason": reason,
    "preflight_only": preflight == "true",
    "raw_success": raw_success == "true",
    "fusion_complete": fusion_complete == "true",
    "validator_valid": validator_valid == "true",
    "fast_reliability": fast_reliability,
    "d435_profiles": {
        "requested": {"depth": requested_depth, "color": requested_color},
        "observed": observed_profiles,
    },
    "realsense_provenance": realsense_provenance,
    "rosbag2_provenance": {
        "setup": rosbag_setup,
        "runtime_module": rosbag_module,
        "runtime_prefix": rosbag_prefix,
        "builder_manifest": rosbag_manifest,
        "builder_manifest_sha256": rosbag_manifest_sha256,
        "package_version": "0.3.11",
    },
    "failed_edge_groups": json.loads(failed_edges),
    "first_error": {"phase": first_phase, "reason": first_reason} if first_phase else None,
}
with open(path, "x", encoding="utf-8") as output:
    json.dump(payload, output, sort_keys=True, separators=(",", ":"))
    output.write("\n")
os.chmod(path, 0o600)
PY
  test "$?" = 0 || return 1
  mv -T -- "${partial}" "${RUN_TMP}/manifest.json" || return 1
}

write_emergency_manifest()
{
  case "${FAST_RELIABILITY}" in
    reliable|best_effort) ;;
    *) return 1;;
  esac
  printf '%s\n' \
    '{"d435_profiles":{"observed":null,"requested":{"color":"424,240,15","depth":"424,240,15"}},"exit_code":3,"failed_edge_groups":[],"fast_reliability":"'"${FAST_RELIABILITY}"'","first_error":{"phase":"finalize-manifest","reason":"manifest-write-failed"},"fusion_complete":false,"phase":"finalize-manifest","preflight_only":false,"raw_success":false,"reason":"manifest-write-failed","realsense_provenance":{"status":"unavailable"},"rosbag2_provenance":{"builder_manifest":null,"builder_manifest_sha256":null,"package_version":"0.3.11","runtime_module":null,"runtime_prefix":null,"setup":null},"status":"failure","validator_valid":false}' \
    > "${RUN_TMP}/manifest.json" || return 1
  chmod 600 -- "${RUN_TMP}/manifest.json" || return 1
}

rewrite_promotion_failure_manifest()
{
  /usr/bin/python3 - "${RUN_TMP}/manifest.json" "${FIRST_ERROR_PHASE}" \
    "${FIRST_ERROR_REASON}" <<'PY'
import json, os, sys
path, first_phase, first_reason = sys.argv[1:]
with open(path, encoding="utf-8") as source:
    payload = json.load(source)
payload.update({
    "status": "failure", "exit_code": 3, "phase": "finalize-promotion",
    "reason": "promotion-failed", "raw_success": False,
    "fusion_complete": False,
    "first_error": {"phase": first_phase, "reason": first_reason},
})
partial = path + ".partial"
with open(partial, "x", encoding="utf-8") as output:
    json.dump(payload, output, sort_keys=True, separators=(",", ":"))
    output.write("\n")
os.chmod(partial, 0o600)
os.replace(partial, path)
PY
}

publish_run_directory()
{
  test ! -e "${RUN_ROOT}" && test ! -L "${RUN_ROOT}" || return 1
  mv -T --no-clobber "${RUN_TMP}" "${RUN_ROOT}"
}

finalize()
{
  local original_rc=$? final_rc target_status
  trap - EXIT HUP INT TERM
  final_rc="${original_rc}"
  if test -s "${RUN_TMP}/evidence/safety-supervisor-trigger.txt"; then
    PHASE=control-safety
    REASON=control-safety-watchdog-triggered
    remember_first_error "${PHASE}" "${REASON}"
    test "${final_rc}" -ne 0 || final_rc=1
  elif test "${final_rc}" -ne 0 && test -z "${FIRST_ERROR_PHASE}"; then
    PHASE=unhandled-exit
    REASON="signal-or-unhandled-exit:${final_rc}"
    remember_first_error "${PHASE}" "${REASON}"
  fi
  if ! cleanup_processes; then
    final_rc=3
    remember_first_error finalize-cleanup process-cleanup-failed
  fi
  if test "${final_rc}" = 0 && test "${RUN_STATUS}" = running; then
    final_rc=1
    REASON="command-returned-without-final-status"
    remember_first_error finalize-status "${REASON}"
  fi
  if ! verify_output_parent_identity; then
    final_rc=3; PHASE=finalize-parent; REASON=output-parent-identity-changed
    remember_first_error "${PHASE}" "${REASON}"
  fi
  if ! release_lock; then
    final_rc=3; PHASE=finalize-lock; REASON=lock-release-failed
    remember_first_error "${PHASE}" "${REASON}"
  fi
  if ! verify_output_parent_identity; then
    final_rc=3; PHASE=finalize-promotion; REASON=output-parent-identity-changed
    remember_first_error "${PHASE}" "${REASON}"
  fi
  if test "${final_rc}" = 0; then target_status=success; else target_status=failure; fi
  RUN_ROOT="${OUTPUT_ROOT}/stationary-capture-${RUN_TOKEN}-${target_status}"
  if test "${final_rc}" = 0; then RUN_STATUS="${target_status}"; else RUN_STATUS=failure; fi
  if ! write_final_manifest "${final_rc}"; then
    final_rc=3
    RUN_STATUS=failure
    PHASE=finalize-manifest
    REASON=manifest-write-failed
    remember_first_error "${PHASE}" "${REASON}"
    target_status=failure
    RUN_ROOT="${OUTPUT_ROOT}/stationary-capture-${RUN_TOKEN}-${target_status}"
    rm -f -- "${RUN_TMP}/manifest.partial" "${RUN_TMP}/manifest.json"
    write_emergency_manifest || exit 3
  fi
  if ! publish_run_directory; then
    final_rc=3
    RUN_STATUS=failure
    PHASE=finalize-promotion
    REASON=promotion-failed
    remember_first_error "${PHASE}" "${REASON}"
    if ! rewrite_promotion_failure_manifest; then
      rm -f -- "${RUN_TMP}/manifest.partial" "${RUN_TMP}/manifest.json"
      write_emergency_manifest || true
    fi
    printf '%s\n' "promotion-failed; evidence remains at ${RUN_TMP}" >&2
    exit 3
  fi
  printf '%s\n' "${RUN_ROOT}"
  exit "${final_rc}"
}

cleanup_bootstrap_failure()
{
  local original_rc=$? final_rc target
  trap - EXIT HUP INT TERM
  final_rc="${original_rc}"
  test "${final_rc}" -ne 0 || final_rc=3
  if test -n "${RUN_TMP:-}" && test -d "${RUN_TMP}" && test ! -L "${RUN_TMP}"; then
    mkdir -p -- "${RUN_TMP}/evidence" || true
    printf 'status=failure\nphase=bootstrap\nexit_code=%s\n' "${final_rc}" \
      > "${RUN_TMP}/evidence/bootstrap-failure.txt" || true
    chmod 700 -- "${RUN_TMP}" || true
    RUN_TOKEN="${RUN_TMP##*/.stationary-capture.}"
    target="${OUTPUT_ROOT}/stationary-capture-${RUN_TOKEN}-failure"
  else
    target=
  fi
  release_lock || final_rc=3
  if test -n "${target}"; then
    if verify_output_parent_identity && test ! -e "${target}" && test ! -L "${target}" \
      && mv -T --no-clobber "${RUN_TMP}" "${target}"; then
      printf '%s\n' "${target}" >&2
    else
      printf '%s\n' "bootstrap evidence remains at ${RUN_TMP}" >&2
      final_rc=3
    fi
  fi
  exit "${final_rc}"
}

test "$#" -gt 0 || { usage; exit 2; }

FOXY_SETUP= LIVOX_SETUP= FAST_SETUP= ROSBAG_SETUP= FAST_BINARY= FAST_PARAMS=
ROSBAG_RUNTIME_MODULE= ROSBAG_RUNTIME_PREFIX=
ROSBAG_RUNTIME_MANIFEST= ROSBAG_RUNTIME_MANIFEST_SHA256=
REALSENSE_SETUP= LIBREALSENSE_LIB_DIR= RS_ENUMERATE= REALSENSE_SOURCE_ROOT= UNITREE_SETUP=
UNITREE_CYCLONEDDS_SETUP=
BRIDGE_SETUP= UNITREE_BRIDGE= UNITREE_OBSERVER= MANUAL_HANDEYE=false
UNITREE_INTERFACE= UNITREE_PEER= UNITREE_CYCLONEDDS_URI=
REALSENSE_SOURCE_HEAD= REALSENSE_SOURCE_TAG= REALSENSE_PACKAGE_VERSION= REALSENSE_BUILD_BANNER=
REALSENSE_ALIGN_ENABLED= REALSENSE_RUNTIME_STARTED=false
D435_SDK_SERIAL= D435_VID= D435_PID= D435_ASIC_SERIAL= D435_FIRMWARE=
D435_USB_PATH= D435_DEPTH_PROFILE= D435_COLOR_PROFILE= D435_GLOBAL_TIME_ENABLED=
D435_CAPTURE_PROFILE="424,240,15"
MAX_LINEAR_SPEED= MAX_ANGULAR_SPEED= MAX_POSITION_DRIFT= MAX_YAW_DRIFT=
FAST_RELIABILITY=
OUTPUT_ROOT= CAPTURE_DURATION= VALIDATOR= CONTRACT=
CONTROL_OBSERVE_SECONDS=5 PREFLIGHT_ONLY=false
RATE_OBSERVE_SECONDS=5 LIVOX_LIDAR_MIN_RATE= LIVOX_IMU_MIN_RATE=
FAST_MIN_RATE= D435_MIN_RATE= D435_TF_PARENT= D435_TF_CHILD=
declare -A PROCESS_PID=() PROCESS_PGID=()
FIRST_ERROR_PHASE= FIRST_ERROR_REASON= BAG_STARTED=false BAG_INTEGRITY_DONE=false BAG_PATH=
LIVOX_RATE_BAG_STARTED=false LIVOX_RATE_BAG_INTEGRITY_DONE=false LIVOX_RATE_BAG_PATH=
LIVOX_RATE_SPEC= LIVOX_RATE_WINDOW_START_NS= LIVOX_RATE_WINDOW_END_NS=
BAG_RATE_WINDOW_START_NS= BAG_RATE_WINDOW_END_NS=
RAW_SUCCESS=false FUSION_COMPLETE=false VALIDATOR_VALID=false
FAILED_EDGE_GROUPS_JSON='[]'

while test "$#" -gt 0; do
  case "$1" in
    --foxy-setup) FOXY_SETUP="${2:-}"; shift 2;;
    --livox-setup) LIVOX_SETUP="${2:-}"; shift 2;;
    --fast-setup) FAST_SETUP="${2:-}"; shift 2;;
    --rosbag-setup) ROSBAG_SETUP="${2:-}"; shift 2;;
    --fast-binary) FAST_BINARY="${2:-}"; shift 2;;
    --fast-params) FAST_PARAMS="${2:-}"; shift 2;;
    --realsense-setup) REALSENSE_SETUP="${2:-}"; shift 2;;
    --librealsense-lib-dir) LIBREALSENSE_LIB_DIR="${2:-}"; shift 2;;
    --rs-enumerate-devices) RS_ENUMERATE="${2:-}"; shift 2;;
    --realsense-source-root) REALSENSE_SOURCE_ROOT="${2:-}"; shift 2;;
    --unitree-setup) UNITREE_SETUP="${2:-}"; shift 2;;
    --unitree-cyclonedds-setup) UNITREE_CYCLONEDDS_SETUP="${2:-}"; shift 2;;
    --unitree-interface) UNITREE_INTERFACE="${2:-}"; shift 2;;
    --unitree-peer) UNITREE_PEER="${2:-}"; shift 2;;
    --bridge-setup) BRIDGE_SETUP="${2:-}"; shift 2;;
    --unitree-bridge) UNITREE_BRIDGE="${2:-}"; shift 2;;
    --unitree-observer) UNITREE_OBSERVER="${2:-}"; shift 2;;
    --manual-handeye) MANUAL_HANDEYE=true; shift;;
    --d435-sdk-serial) D435_SDK_SERIAL="${2:-}"; shift 2;;
    --d435-vid) D435_VID="${2:-}"; shift 2;;
    --d435-pid) D435_PID="${2:-}"; shift 2;;
    --d435-asic-serial) D435_ASIC_SERIAL="${2:-}"; shift 2;;
    --d435-firmware) D435_FIRMWARE="${2:-}"; shift 2;;
    --d435-usb-path) D435_USB_PATH="${2:-}"; shift 2;;
    --d435-depth-profile) D435_DEPTH_PROFILE="${2:-}"; shift 2;;
    --d435-color-profile) D435_COLOR_PROFILE="${2:-}"; shift 2;;
    --d435-global-time-enabled) D435_GLOBAL_TIME_ENABLED="${2:-}"; shift 2;;
    --max-linear-speed) MAX_LINEAR_SPEED="${2:-}"; shift 2;;
    --max-angular-speed) MAX_ANGULAR_SPEED="${2:-}"; shift 2;;
    --max-position-drift) MAX_POSITION_DRIFT="${2:-}"; shift 2;;
    --max-yaw-drift) MAX_YAW_DRIFT="${2:-}"; shift 2;;
    --fast-reliability) FAST_RELIABILITY="${2:-}"; shift 2;;
    --output-root) OUTPUT_ROOT="${2:-}"; shift 2;;
    --duration) CAPTURE_DURATION="${2:-}"; shift 2;;
    --validator) VALIDATOR="${2:-}"; shift 2;;
    --contract) CONTRACT="${2:-}"; shift 2;;
    --control-observe-seconds) CONTROL_OBSERVE_SECONDS="${2:-}"; shift 2;;
    --rate-observe-seconds) RATE_OBSERVE_SECONDS="${2:-}"; shift 2;;
    --livox-lidar-min-rate) LIVOX_LIDAR_MIN_RATE="${2:-}"; shift 2;;
    --livox-imu-min-rate) LIVOX_IMU_MIN_RATE="${2:-}"; shift 2;;
    --fast-min-rate) FAST_MIN_RATE="${2:-}"; shift 2;;
    --d435-min-rate) D435_MIN_RATE="${2:-}"; shift 2;;
    --d435-tf-parent) D435_TF_PARENT="${2:-}"; shift 2;;
    --d435-tf-child) D435_TF_CHILD="${2:-}"; shift 2;;
    --preflight-init-only) PREFLIGHT_ONLY=true; shift;;
    *) usage; die "Unknown argument: $1";;
  esac
done

for variable in FOXY_SETUP LIVOX_SETUP FAST_SETUP ROSBAG_SETUP FAST_BINARY FAST_PARAMS \
  REALSENSE_SETUP LIBREALSENSE_LIB_DIR RS_ENUMERATE REALSENSE_SOURCE_ROOT UNITREE_SETUP D435_SDK_SERIAL D435_VID \
  D435_PID D435_ASIC_SERIAL D435_FIRMWARE D435_USB_PATH D435_DEPTH_PROFILE \
  D435_COLOR_PROFILE D435_GLOBAL_TIME_ENABLED MAX_LINEAR_SPEED MAX_ANGULAR_SPEED \
  MAX_POSITION_DRIFT MAX_YAW_DRIFT FAST_RELIABILITY OUTPUT_ROOT CAPTURE_DURATION \
  VALIDATOR CONTRACT; do
  test -n "${!variable}" || die "Required argument is empty: ${variable}"
done
for variable in LIVOX_LIDAR_MIN_RATE LIVOX_IMU_MIN_RATE FAST_MIN_RATE D435_MIN_RATE \
  D435_TF_PARENT D435_TF_CHILD; do
  test -n "${!variable}" || die "Required argument is empty: ${variable}"
done
case "${D435_GLOBAL_TIME_ENABLED}" in true|false) ;; *) die "Invalid D435 global-time value";; esac
case "${FAST_RELIABILITY}" in reliable|best_effort) ;; *) die "Invalid FAST reliability";; esac
if test "${D435_DEPTH_PROFILE}" != "${D435_CAPTURE_PROFILE}" \
    || test "${D435_COLOR_PROFILE}" != "${D435_CAPTURE_PROFILE}"; then
  die "D435 capture profiles must both be ${D435_CAPTURE_PROFILE}"
fi
/usr/bin/python3 - "${CAPTURE_DURATION}" "${CONTROL_OBSERVE_SECONDS}" \
  "${RATE_OBSERVE_SECONDS}" "${LIVOX_LIDAR_MIN_RATE}" "${LIVOX_IMU_MIN_RATE}" \
  "${FAST_MIN_RATE}" "${D435_MIN_RATE}" "${MAX_LINEAR_SPEED}" \
  "${MAX_ANGULAR_SPEED}" "${MAX_POSITION_DRIFT}" "${MAX_YAW_DRIFT}" <<'PY' \
  || die "Duration, rate, and stationary thresholds must be finite positive values"
import math
import sys
values = [float(value) for value in sys.argv[1:]]
if any(not math.isfinite(value) or value <= 0 for value in values):
    raise SystemExit(1)
if any(float(value) != int(float(value)) for value in sys.argv[1:4]):
    raise SystemExit(1)
duration = int(float(sys.argv[1]))
if not 20 <= duration <= 30:
    raise SystemExit("capture duration must satisfy 20 <= duration <= 30")
PY
test "$(basename -- "${LIVOX_SETUP}")" = local_setup.bash || die "Livox setup must be local_setup.bash"
test "$(basename -- "${FAST_SETUP}")" = local_setup.bash || die "FAST setup must be local_setup.bash"
test "$(basename -- "${ROSBAG_SETUP}")" = local_setup.bash || die "rosbag2 setup must be local_setup.bash"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
ROSBAG_PATCH_SHA256="561807cf455c71b45e8ed03fcb6d41be65a0186f8a9306cdda079f9ff82d5bcc"
NODE_GATE="${SCRIPT_DIR}/capture_node_gate.py"
RATE_PROBE="${SCRIPT_DIR}/topic_rate_probe.py"
canonical_file "${FOXY_SETUP}" FOXY_SETUP
canonical_file "${LIVOX_SETUP}" LIVOX_SETUP
canonical_file "${FAST_SETUP}" FAST_SETUP
canonical_file "${ROSBAG_SETUP}" ROSBAG_SETUP
canonical_file "${FAST_BINARY}" FAST_BINARY
canonical_file "${FAST_PARAMS}" FAST_PARAMS
canonical_file "${REALSENSE_SETUP}" REALSENSE_SETUP
canonical_directory "${LIBREALSENSE_LIB_DIR}" LIBREALSENSE_LIB_DIR
canonical_file "${RS_ENUMERATE}" RS_ENUMERATE
canonical_directory "${REALSENSE_SOURCE_ROOT}" REALSENSE_SOURCE_ROOT
canonical_file "${UNITREE_SETUP}" UNITREE_SETUP
if test "${MANUAL_HANDEYE}" = true; then
  for variable in UNITREE_CYCLONEDDS_SETUP UNITREE_INTERFACE UNITREE_PEER \
    BRIDGE_SETUP UNITREE_BRIDGE UNITREE_OBSERVER; do
    test -n "${!variable}" || die "Manual hand-eye argument is empty: ${variable}"
  done
  case "${UNITREE_INTERFACE}" in
    *[!A-Za-z0-9_.-]*) die "Invalid Unitree interface";;
  esac
  /usr/bin/python3 - "${UNITREE_PEER}" <<'PY' \
    || die "Unitree peer must be a canonical IPv4 address"
import ipaddress
import sys

address = ipaddress.ip_address(sys.argv[1])
if address.version != 4 or str(address) != sys.argv[1]:
    raise SystemExit(1)
PY
  UNITREE_CYCLONEDDS_URI="<CycloneDDS><Domain id=\"any\"><General><Interfaces><NetworkInterface name=\"${UNITREE_INTERFACE}\" priority=\"default\" multicast=\"default\"/></Interfaces><AllowMulticast>spdp</AllowMulticast></General><Discovery><Peers><Peer Address=\"${UNITREE_PEER}\"/></Peers></Discovery></Domain></CycloneDDS>"
  canonical_file "${UNITREE_CYCLONEDDS_SETUP}" UNITREE_CYCLONEDDS_SETUP
  canonical_file "${BRIDGE_SETUP}" BRIDGE_SETUP
  canonical_file "${UNITREE_BRIDGE}" UNITREE_BRIDGE
  canonical_file "${UNITREE_OBSERVER}" UNITREE_OBSERVER
fi
canonical_file "${VALIDATOR}" VALIDATOR
canonical_file "${CONTRACT}" CONTRACT
canonical_file "${NODE_GATE}" NODE_GATE
canonical_file "${RATE_PROBE}" RATE_PROBE
canonical_directory "${OUTPUT_ROOT}" OUTPUT_ROOT
test "$(stat -Lc '%u' -- "${OUTPUT_ROOT}")" = "$(id -u)" || die "Output root owner mismatch"
test "$(stat -Lc '%a' -- "${OUTPUT_ROOT}")" = 700 || die "Output root mode must be 0700"
OUTPUT_ROOT_UID="$(stat -Lc '%u' -- "${OUTPUT_ROOT}")"
OUTPUT_ROOT_DEVICE_INODE="$(stat -Lc '%d:%i' -- "${OUTPUT_ROOT}")"
LOCK_DIR="${OUTPUT_ROOT}/.stationary-capture.lock"
mkdir --mode=700 -- "${LOCK_DIR}" || die "Capture lock is busy"
LOCK_HELD=true
RUN_TMP=
trap cleanup_bootstrap_failure EXIT HUP INT TERM
RUN_TMP="$(mktemp -d --tmpdir="${OUTPUT_ROOT}" ".stationary-capture.$(date -u +%Y%m%dT%H%M%SZ)-$$.XXXXXX")"
chmod 700 -- "${RUN_TMP}"
RUN_TOKEN="${RUN_TMP##*/.stationary-capture.}"
PRIVATE_HOME="${RUN_TMP}/home"
mkdir --mode=700 -- "${PRIVATE_HOME}" "${RUN_TMP}/logs" "${RUN_TMP}/evidence"
PHASE=initialization REASON=started RUN_STATUS=running RUN_ROOT=
trap finalize EXIT HUP INT TERM
trap on_runtime_error ERR
record_phase start 0 started
/usr/bin/sha256sum -- "${BASH_SOURCE[0]}" "${NODE_GATE}" "${RATE_PROBE}" \
  "${FOXY_SETUP}" "${LIVOX_SETUP}" "${FAST_SETUP}" "${FAST_BINARY}" \
  "${ROSBAG_SETUP}" "${FAST_PARAMS}" "${REALSENSE_SETUP}" "${RS_ENUMERATE}" \
  "${REALSENSE_SOURCE_ROOT}/realsense2_camera/package.xml" \
  "${REALSENSE_SOURCE_ROOT}/realsense2_camera/include/constants.h" \
  "${REALSENSE_SOURCE_ROOT}/realsense2_camera/src/ros_utils.cpp" \
  "${UNITREE_SETUP}" "${VALIDATOR}" "${CONTRACT}" \
  | LC_ALL=C sort -k2 > "${RUN_TMP}/evidence/input-sha256.tsv" \
  || fail_runtime input-hash-evidence-failed
if test "${MANUAL_HANDEYE}" = true; then
  /usr/bin/sha256sum -- "${UNITREE_CYCLONEDDS_SETUP}" "${BRIDGE_SETUP}" \
    "${UNITREE_BRIDGE}" "${UNITREE_OBSERVER}" \
    >> "${RUN_TMP}/evidence/input-sha256.tsv" \
    || fail_runtime manual-input-hash-evidence-failed
  LC_ALL=C sort -k2 -o "${RUN_TMP}/evidence/input-sha256.tsv" \
    "${RUN_TMP}/evidence/input-sha256.tsv" \
    || fail_runtime manual-input-hash-sort-failed
fi
capture_realsense_source_provenance \
  || fail_runtime realsense-source-provenance-failed
controlled_source_preflight "${RUN_TMP}/evidence/source-environment.txt" \
  || fail_runtime source-environment-invalid
verify_private_rosbag || fail_runtime private-rosbag-runtime-invalid
record_phase pass 0 source-environment-valid

if test "${PREFLIGHT_ONLY}" = true; then
  PHASE=preflight-complete
  REASON=preflight-complete
  RUN_STATUS=preflight_success
  record_phase pass 0 preflight-complete
  exit 0
fi

begin_phase prelaunch-safety
if ! snapshot_control_publishers before; then
  fail_runtime control-publisher-snapshot-failed
fi
if ! snapshot_node_graph before; then
  fail_runtime node-graph-snapshot-failed
fi
printf '%s\n' isolated-capture > "${RUN_TMP}/evidence/tf-ownership-contract.txt"
start_control_watchdog control_cmd /cmd_vel geometry_msgs/msg/Twist \
  || fail_runtime control-watchdog-start-failed:/cmd_vel
start_control_watchdog control_manual /go2/manual_cmd_vel geometry_msgs/msg/Twist \
  || fail_runtime control-watchdog-start-failed:/go2/manual_cmd_vel
start_control_watchdog control_api /api/sport/request unitree_api/msg/Request \
  || fail_runtime control-watchdog-start-failed:/api/sport/request
require_zero_publishers /tf tf || fail_runtime ambient-tf-publisher-detected
require_zero_publishers /tf_static tf-static || fail_runtime ambient-tf-static-publisher-detected
run_silence_probe /cmd_vel cmd-vel geometry_msgs/msg/Twist \
  || fail_runtime control-topic-not-silent:/cmd_vel
run_silence_probe /go2/manual_cmd_vel manual-cmd-vel geometry_msgs/msg/Twist \
  || fail_runtime control-topic-not-silent:/go2/manual_cmd_vel
run_silence_probe /api/sport/request sport-request unitree_api/msg/Request \
  || fail_runtime control-topic-not-silent:/api/sport/request
for CONTROL_WATCHDOG in control_cmd control_manual control_api; do
  assert_process_alive "${CONTROL_WATCHDOG}" \
    || fail_runtime "control-watchdog-exited-during-silence:${CONTROL_WATCHDOG}"
done
start_safety_supervisor "safety_supervisor" \
  || fail_runtime safety-supervisor-start-failed
if test "${MANUAL_HANDEYE}" = true; then
  printf '%s\n' manual-remote-only-no-programmatic-control \
    > "${RUN_TMP}/evidence/manual-control-contract.txt"
  start_ros_process "unitree_bridge" unitree /usr/bin/python3 "${UNITREE_BRIDGE}" --ros-args \
    -p input_topic:=/utlidar/robot_pose -p output_topic:=/unitree/odom \
    -p expected_input_frame:=odom -p output_frame:=unitree_odom \
    -p child_frame:=unitree_base_link -p publish_tf:=false \
    || fail_runtime unitree-bridge-start-failed
  wait_for_topic_owner /unitree/odom unitree-odom /unitree_pose_bridge_node \
    nav_msgs/msg/Odometry reliable volatile unitree_bridge \
    || fail_runtime unitree-odom-owner-gate-failed
  start_ros_process "manual_observer" all /usr/bin/python3 -u "${UNITREE_OBSERVER}" \
    --duration "$((CAPTURE_DURATION + 900))" \
    --output "${RUN_TMP}/evidence/manual-motion-observation.json" \
    || fail_runtime manual-observer-start-failed
  assert_process_alive manual_observer || fail_runtime manual-observer-exited
fi
if ! /usr/bin/lsusb -d "${D435_VID}:${D435_PID}" \
  > "${RUN_TMP}/evidence/d435-lsusb.txt"; then
  fail_runtime d435-usb-enumeration-failed
fi
test "$(grep -Eci "ID ${D435_VID}:${D435_PID}" "${RUN_TMP}/evidence/d435-lsusb.txt")" = 1 \
  || fail_runtime d435-usb-count-not-one
read -r D435_BUS D435_DEVICE < <(
  sed -nE 's/^Bus ([0-9]+) Device ([0-9]+):.*/\1 \2/p' \
    "${RUN_TMP}/evidence/d435-lsusb.txt"
)
test -n "${D435_BUS}" && test -n "${D435_DEVICE}" \
  || fail_runtime d435-usb-location-parse-failed
if ! /usr/bin/udevadm info --query=property \
  --name="/dev/bus/usb/${D435_BUS}/${D435_DEVICE}" \
  > "${RUN_TMP}/evidence/d435-udev.txt"; then
  fail_runtime d435-udev-query-failed
fi
if ! /usr/bin/env -i HOME="${PRIVATE_HOME}" LANG=C LC_ALL=C \
  PATH=/usr/bin:/bin LD_LIBRARY_PATH="${LIBREALSENSE_LIB_DIR}" \
  "${RS_ENUMERATE}" > "${RUN_TMP}/evidence/d435-realsense.txt" 2>&1; then
  fail_runtime d435-sdk-enumeration-failed
fi
/usr/bin/python3 - "${RUN_TMP}/evidence/d435-expected.json" \
  "${D435_VID,,}" "${D435_PID,,}" "${D435_SDK_SERIAL}" "${D435_ASIC_SERIAL}" \
  "${D435_FIRMWARE}" "${D435_USB_PATH}" "${D435_DEPTH_PROFILE}" \
  "${D435_COLOR_PROFILE}" "${D435_GLOBAL_TIME_ENABLED}" <<'PY'
import json, os, sys
path, vid, pid, sdk, asic, firmware, usb, depth, color, global_time = sys.argv[1:]
with open(path, "x", encoding="utf-8") as output:
    json.dump({"vid": vid, "pid": pid, "sdk_serial": sdk, "asic_serial": asic,
               "firmware": firmware, "usb_path": usb, "depth_profile": depth,
               "color_profile": color, "global_time_enabled": global_time == "true"},
              output, sort_keys=True, separators=(",", ":"))
    output.write("\n")
os.chmod(path, 0o600)
PY
pass_phase

begin_phase livox-start
/usr/bin/python3 - "${RUN_TMP}/evidence/livox-raw-rate-spec.json" \
  "${LIVOX_LIDAR_MIN_RATE}" "${LIVOX_IMU_MIN_RATE}" <<'PY'
import json, os, sys
path, lidar_rate, imu_rate = sys.argv[1:]
specifications = [
    {"name": "/livox/lidar", "type": "livox_ros_driver2/msg/CustomMsg",
     "frame": "livox_frame", "min_rate_hz": float(lidar_rate)},
    {"name": "/livox/imu", "type": "sensor_msgs/msg/Imu",
     "frame": "livox_frame", "min_rate_hz": float(imu_rate)},
]
with open(path, "x", encoding="utf-8") as output:
    json.dump(specifications, output, sort_keys=True, separators=(",", ":"))
    output.write("\n")
os.chmod(path, 0o600)
PY
LIVOX_RATE_SPEC="${RUN_TMP}/evidence/livox-raw-rate-spec.json"

if ! start_ros_process "livox" livox ros2 launch livox_ros_driver2 msg_MID360s_launch.py; then
  fail_runtime livox-process-start-failed
fi
if ! wait_for_topic_owner /livox/lidar livox-lidar /livox_lidar_publisher \
  livox_ros_driver2/msg/CustomMsg reliable volatile livox \
  || ! wait_for_topic_owner /livox/imu livox-imu /livox_lidar_publisher \
  sensor_msgs/msg/Imu reliable volatile livox; then
  fail_runtime livox-topic-owner-gate-failed
fi
mkdir --mode=700 -- "${RUN_TMP}/evidence/livox-raw-rate-bag"
cat > "${RUN_TMP}/evidence/livox-raw-rate-qos.yaml" <<'YAML'
/livox/lidar:
  reliability: reliable
  durability: volatile
  history: keep_last
  depth: 100
/livox/imu:
  reliability: reliable
  durability: volatile
  history: keep_last
  depth: 100
YAML
LIVOX_RATE_BAG_PATH="${RUN_TMP}/evidence/livox-raw-rate-bag/livox-raw-rate"
if ! start_ros_process "livox_rate_bag" bag ros2 bag record --storage sqlite3 \
  --output "${LIVOX_RATE_BAG_PATH}" \
  --qos-profile-overrides-path "${RUN_TMP}/evidence/livox-raw-rate-qos.yaml" \
  /livox/lidar /livox/imu; then
  fail_runtime livox-raw-bag-recorder-start-failed
fi
LIVOX_RATE_BAG_STARTED=true
if ! wait_for_rosbag_subscriptions "livox_rate_bag" /livox/lidar /livox/imu; then
  fail_runtime livox-raw-bag-subscription-timeout
fi
sleep 2
if ! assert_process_alive "livox_rate_bag" \
  || ! assert_process_alive "safety_supervisor"; then
  fail_runtime livox-raw-bag-warmup-failed
fi
LIVOX_RATE_WINDOW_START_NS="$(/usr/bin/date +%s%N)"
sleep "${RATE_OBSERVE_SECONDS}"
LIVOX_RATE_WINDOW_END_NS="$(/usr/bin/date +%s%N)"
if ! assert_process_alive "livox_rate_bag" \
  || ! assert_process_alive "safety_supervisor"; then
  fail_runtime livox-raw-bag-process-exited
fi
printf 'window_start_ns=%s\nwindow_end_ns=%s\n' \
  "${LIVOX_RATE_WINDOW_START_NS}" "${LIVOX_RATE_WINDOW_END_NS}" \
  > "${RUN_TMP}/evidence/livox-raw-rate-window.txt"
stop_process "livox_rate_bag" || fail_runtime livox-raw-bag-recorder-stop-failed
if ! /usr/bin/python3 "${NODE_GATE}" bag-integrity --bag "${LIVOX_RATE_BAG_PATH}" \
  > "${RUN_TMP}/evidence/livox-raw-bag-integrity.json"; then
  fail_runtime livox-raw-bag-integrity-failed
fi
LIVOX_RATE_BAG_INTEGRITY_DONE=true
if ! run_ros_cli /usr/bin/python3 "${NODE_GATE}" raw-bag-rates \
  --bag "${LIVOX_RATE_BAG_PATH}" --spec "${LIVOX_RATE_SPEC}" \
  --minimum-duration "${RATE_OBSERVE_SECONDS}" \
  --window-start-ns "${LIVOX_RATE_WINDOW_START_NS}" \
  --window-end-ns "${LIVOX_RATE_WINDOW_END_NS}" \
  > "${RUN_TMP}/evidence/livox-raw-rates.json"; then
  fail_runtime livox-raw-rate-gate-failed
fi
pass_phase

begin_phase fast-start
if ! start_ros_process "fast" fast "${FAST_BINARY}" --ros-args \
  --params-file "${FAST_PARAMS}"; then
  fail_runtime fast-process-start-failed
fi
if ! wait_for_graph_discovery fast 30 probe_fast_node_identity; then
  fail_runtime fast-node-identity-gate-failed
fi
for FAST_FALSE_PARAMETER in runtime_pos_log_enable publish.path_en \
  publish.effect_map_en publish.map_en pcd_save.pcd_save_en; do
  require_false_parameter "${FAST_FALSE_PARAMETER}" \
    || fail_runtime "fast-write-parameter-enabled:${FAST_FALSE_PARAMETER}"
done
if ! wait_for_topic_owner /Odometry fast-odometry /laser_mapping \
  nav_msgs/msg/Odometry "${FAST_RELIABILITY}" volatile fast \
  || ! wait_for_topic_owner /cloud_registered fast-cloud-registered /laser_mapping \
  sensor_msgs/msg/PointCloud2 "${FAST_RELIABILITY}" volatile fast \
  || ! wait_for_topic_owner /cloud_registered_body fast-cloud-body /laser_mapping \
  sensor_msgs/msg/PointCloud2 "${FAST_RELIABILITY}" volatile fast \
  || ! wait_for_topic_owner /tf fast-tf /laser_mapping \
  tf2_msgs/msg/TFMessage reliable volatile fast; then
  fail_runtime fast-topic-owner-gate-failed
fi
if test "${MANUAL_HANDEYE}" = true; then
  run_rate_probe /Odometry fast-odometry nav_msgs/msg/Odometry camera_init \
    "${FAST_MIN_RATE}" --reliability "${FAST_RELIABILITY}" --topic-ready-timeout "${TOPIC_READY_TIMEOUT:-10}" \
    || fail_runtime fast-rate-gate-failed
elif ! run_rate_probe /Odometry fast-odometry nav_msgs/msg/Odometry camera_init \
  "${FAST_MIN_RATE}" --reliability "${FAST_RELIABILITY}" --topic-ready-timeout 10 \
  --max-linear-speed "${MAX_LINEAR_SPEED}" \
  --max-angular-speed "${MAX_ANGULAR_SPEED}" \
  --max-position-drift "${MAX_POSITION_DRIFT}" --max-yaw-drift "${MAX_YAW_DRIFT}" \
  || ! run_rate_probe /cloud_registered fast-cloud-registered \
  sensor_msgs/msg/PointCloud2 camera_init "${FAST_MIN_RATE}" \
  --reliability "${FAST_RELIABILITY}" --topic-ready-timeout 10 \
  || ! run_rate_probe /cloud_registered_body fast-cloud-body \
  sensor_msgs/msg/PointCloud2 body "${FAST_MIN_RATE}" \
  --reliability "${FAST_RELIABILITY}" --topic-ready-timeout 10; then
  fail_runtime fast-rate-or-stationary-gate-failed
fi
if ! run_tf_edge_probe /tf fast camera_init body 2 "${FAST_MIN_RATE}" reliable volatile \
  || ! /usr/bin/python3 "${NODE_GATE}" tf-edge-probe \
    --probe "${RUN_TMP}/evidence/tf-edge-probe-fast.json" \
    --topic-info "${RUN_TMP}/evidence/topic-fast-tf.txt" \
    --parent camera_init --child body --node /laser_mapping \
    --reliability reliable --durability volatile \
    > "${RUN_TMP}/evidence/fast-tf-edge-owner.json"; then
  fail_runtime fast-tf-edge-owner-gate-failed
fi
pass_phase

begin_phase d435-start
D435_QOS_CONFIG="${RUN_TMP}/evidence/d435-qos.yaml"
cat > "${D435_QOS_CONFIG}" <<'YAML'
/camera/camera:
  ros__parameters:
    depth_qos: SENSOR_DATA
    color_qos: SENSOR_DATA
    depth_info_qos: DEFAULT
    color_info_qos: DEFAULT
    align.enable: true
YAML
if ! start_ros_process "d435" realsense ros2 launch realsense2_camera rs_launch.py \
  "config_file:='${D435_QOS_CONFIG}'" "serial_no:=_${D435_SDK_SERIAL}" \
  enable_depth:=true enable_color:=true \
  align_depth.enable:=true enable_gyro:=false enable_accel:=false \
  enable_infra1:=false enable_infra2:=false pointcloud.enable:=false tf_publish_rate:=0.0 \
  "depth_module.profile:=${D435_DEPTH_PROFILE}" \
  "rgb_camera.profile:=${D435_COLOR_PROFILE}" \
  "depth_module.global_time_enabled:=${D435_GLOBAL_TIME_ENABLED}" \
  "rgb_camera.global_time_enabled:=${D435_GLOBAL_TIME_ENABLED}"; then
  fail_runtime d435-process-start-failed
fi
REALSENSE_RUNTIME_STARTED=true
write_realsense_provenance || fail_runtime realsense-runtime-start-provenance-failed
if ! wait_for_topic_owner /camera/color/image_raw d435-color /camera/camera \
  sensor_msgs/msg/Image best_effort volatile d435 \
  || ! wait_for_topic_owner /camera/color/camera_info d435-color-info /camera/camera \
  sensor_msgs/msg/CameraInfo reliable volatile d435 \
  || ! wait_for_topic_owner /camera/depth/image_rect_raw d435-depth /camera/camera \
  sensor_msgs/msg/Image best_effort volatile d435 \
  || ! wait_for_topic_owner /camera/depth/camera_info d435-depth-info /camera/camera \
  sensor_msgs/msg/CameraInfo reliable volatile d435 \
  || ! wait_for_topic_owner /camera/aligned_depth_to_color/image_raw d435-aligned /camera/camera \
  sensor_msgs/msg/Image best_effort volatile d435 \
  || ! wait_for_topic_owner /tf_static d435-tf-static /camera/camera \
  tf2_msgs/msg/TFMessage reliable transient_local d435; then
  fail_runtime d435-topic-owner-gate-failed
fi
capture_realsense_runtime_banner \
  || fail_runtime realsense-build-banner-observation-failed
ALIGN_ENABLE_OBSERVED="$(get_parameter_value /camera/camera align.enable \
  "${RUN_TMP}/evidence/d435-param-align-enable.txt")" \
  || fail_runtime d435-align-filter-query-failed
test "${ALIGN_ENABLE_OBSERVED,,}" = true \
  || fail_runtime d435-align-filter-not-enabled
REALSENSE_ALIGN_ENABLED="${ALIGN_ENABLE_OBSERVED,,}"
write_realsense_provenance || fail_runtime realsense-align-provenance-failed
/usr/bin/python3 - "${RUN_TMP}/evidence/d435-align-filter.json" \
  "${REALSENSE_ALIGN_ENABLED}" <<'PY' || fail_runtime d435-align-filter-evidence-failed
import json, os, sys
path, enabled = sys.argv[1:]
if enabled not in {"true", "false"}:
    raise SystemExit(1)
with open(path, "x", encoding="utf-8") as output:
    json.dump({"parameter": "align.enable", "enabled": enabled == "true"},
              output, sort_keys=True, separators=(",", ":"))
    output.write("\n")
os.chmod(path, 0o600)
PY
DEPTH_PROFILE_OBSERVED="$(get_parameter_value /camera/camera depth_module.profile \
  "${RUN_TMP}/evidence/d435-param-depth-profile.txt")" \
  || fail_runtime d435-depth-profile-query-failed
COLOR_PROFILE_OBSERVED="$(get_parameter_value /camera/camera rgb_camera.profile \
  "${RUN_TMP}/evidence/d435-param-color-profile.txt")" \
  || fail_runtime d435-color-profile-query-failed
DEPTH_GLOBAL_OBSERVED="$(get_parameter_value /camera/camera depth_module.global_time_enabled \
  "${RUN_TMP}/evidence/d435-param-depth-global-time.txt")" \
  || fail_runtime d435-depth-global-time-query-failed
COLOR_GLOBAL_OBSERVED="$(get_parameter_value /camera/camera rgb_camera.global_time_enabled \
  "${RUN_TMP}/evidence/d435-param-color-global-time.txt")" \
  || fail_runtime d435-color-global-time-query-failed
/usr/bin/python3 - "${RUN_TMP}/evidence/d435-params.json" \
  "${DEPTH_PROFILE_OBSERVED}" "${COLOR_PROFILE_OBSERVED}" \
  "${DEPTH_GLOBAL_OBSERVED,,}" "${COLOR_GLOBAL_OBSERVED,,}" <<'PY'
import json, os, sys
path, depth, color, depth_global, color_global = sys.argv[1:]
if depth_global not in {"true", "false"} or color_global not in {"true", "false"}:
    raise SystemExit(1)
with open(path, "x", encoding="utf-8") as output:
    json.dump({"depth_profile": depth, "color_profile": color,
               "depth_global_time_enabled": depth_global == "true",
               "color_global_time_enabled": color_global == "true"},
              output, sort_keys=True, separators=(",", ":"))
    output.write("\n")
os.chmod(path, 0o600)
PY
if ! /usr/bin/python3 "${NODE_GATE}" d435-identity \
  --lsusb "${RUN_TMP}/evidence/d435-lsusb.txt" \
  --udev "${RUN_TMP}/evidence/d435-udev.txt" \
  --realsense "${RUN_TMP}/evidence/d435-realsense.txt" \
  --params "${RUN_TMP}/evidence/d435-params.json" \
  --expected "${RUN_TMP}/evidence/d435-expected.json" \
  > "${RUN_TMP}/evidence/d435-identity.json"; then
  fail_runtime d435-identity-gate-failed
fi
for D435_FALSE_PARAMETER in enable_gyro enable_accel enable_infra1 enable_infra2 \
  pointcloud.enable; do
  VALUE="$(get_parameter_value /camera/camera "${D435_FALSE_PARAMETER}" \
    "${RUN_TMP}/evidence/d435-param-${D435_FALSE_PARAMETER//./-}.txt")" \
    || fail_runtime "d435-disable-parameter-query-failed:${D435_FALSE_PARAMETER}"
  test "${VALUE,,}" = false \
    || fail_runtime "d435-forbidden-stream-enabled:${D435_FALSE_PARAMETER}"
done
TF_RATE="$(get_parameter_value /camera/camera tf_publish_rate \
  "${RUN_TMP}/evidence/d435-param-tf-rate.txt")" \
  || fail_runtime d435-tf-rate-query-failed
test "${TF_RATE}" = 0.0 || test "${TF_RATE}" = 0 \
  || fail_runtime d435-tf-rate-not-zero
if ! run_ros_cli ros2 topic list > "${RUN_TMP}/evidence/d435-topic-list.txt" 2>&1; then
  fail_runtime d435-topic-list-failed
fi
for D435_FORBIDDEN_TOPIC in /camera/gyro/sample /camera/accel/sample \
  /camera/depth/color/points /camera/infra1/image_rect_raw /camera/infra2/image_rect_raw; do
  if grep -Fxq "${D435_FORBIDDEN_TOPIC}" "${RUN_TMP}/evidence/d435-topic-list.txt"; then
    fail_runtime "d435-forbidden-topic-detected:${D435_FORBIDDEN_TOPIC}"
  fi
done
if ! run_rate_probe /camera/color/image_raw d435-color sensor_msgs/msg/Image \
  camera_color_optical_frame "${D435_MIN_RATE}" --topic-ready-timeout 10 \
  || ! run_rate_probe /camera/depth/image_rect_raw d435-depth sensor_msgs/msg/Image \
  camera_depth_optical_frame "${D435_MIN_RATE}" --topic-ready-timeout 10 \
  || ! run_rate_probe /camera/aligned_depth_to_color/image_raw d435-aligned \
  sensor_msgs/msg/Image camera_color_optical_frame "${D435_MIN_RATE}" \
  --topic-ready-timeout 10; then
  fail_runtime d435-rate-gate-failed
fi
if ! run_tf_edge_probe /tf_static d435 "${D435_TF_PARENT}" "${D435_TF_CHILD}" \
  1 0 reliable transient_local \
  || ! /usr/bin/python3 "${NODE_GATE}" tf-edge-probe \
    --probe "${RUN_TMP}/evidence/tf-edge-probe-d435.json" \
    --topic-info "${RUN_TMP}/evidence/topic-d435-tf-static.txt" \
    --parent "${D435_TF_PARENT}" --child "${D435_TF_CHILD}" --node /camera/camera \
    --reliability reliable --durability transient_local \
    > "${RUN_TMP}/evidence/d435-tf-edge-owner.json"; then
  fail_runtime d435-tf-edge-owner-gate-failed
fi
check_topic_owner_once /tf post-d435-tf /laser_mapping tf2_msgs/msg/TFMessage \
  reliable volatile || fail_runtime post-d435-tf-owner-changed
check_topic_owner_once /tf_static post-d435-tf-static /camera/camera \
  tf2_msgs/msg/TFMessage reliable transient_local \
  || fail_runtime post-d435-tf-static-owner-changed
start_tf_owner_watchdog "tf_dynamic_watchdog" /tf /laser_mapping reliable volatile \
  "${RUN_TMP}/evidence/topic-post-d435-tf-owner.json" \
  || fail_runtime tf-dynamic-watchdog-start-failed
start_tf_owner_watchdog "tf_static_watchdog" /tf_static /camera/camera \
  reliable transient_local \
  "${RUN_TMP}/evidence/topic-post-d435-tf-static-owner.json" \
  || fail_runtime tf-static-watchdog-start-failed
pass_phase

begin_phase bag-record
mkdir --mode=700 -- "${RUN_TMP}/bag"
cat > "${RUN_TMP}/evidence/bag-qos-overrides.yaml" <<'YAML'
/tf_static:
  reliability: reliable
  durability: transient_local
  history: keep_last
  depth: 100
YAML
BAG_PATH="${RUN_TMP}/bag/stationary-full-sensors"
STATIONARY_MONITOR_DURATION=$((CAPTURE_DURATION + 3))
MANUAL_BAG_TOPIC=()
MANUAL_REQUIRED_PROCESSES=()
if test "${MANUAL_HANDEYE}" = true; then
  MANUAL_BAG_TOPIC=(/unitree/odom)
  MANUAL_REQUIRED_PROCESSES=(unitree_bridge manual_observer)
  run_rate_probe /unitree/odom unitree-odom nav_msgs/msg/Odometry unitree_odom 5 --reliability reliable --topic-ready-timeout 10 \
    || fail_runtime unitree-odom-rate-gate-failed
fi
if test "${MANUAL_HANDEYE}" = false && ! start_ros_process "stationary_monitor" all /usr/bin/python3 -u "${RATE_PROBE}" \
  --topic /Odometry --type nav_msgs/msg/Odometry \
  --duration "${STATIONARY_MONITOR_DURATION}" --min-count 2 \
  --min-rate "${FAST_MIN_RATE}" --expected-frame camera_init \
  --reliability "${FAST_RELIABILITY}" \
  --max-linear-speed "${MAX_LINEAR_SPEED}" --max-angular-speed "${MAX_ANGULAR_SPEED}" \
  --max-position-drift "${MAX_POSITION_DRIFT}" --max-yaw-drift "${MAX_YAW_DRIFT}"; then
  fail_runtime stationary-monitor-start-failed
fi
if ! start_ros_process "bag" bag ros2 bag record --storage sqlite3 \
  --output "${BAG_PATH}" \
  --qos-profile-overrides-path "${RUN_TMP}/evidence/bag-qos-overrides.yaml" \
  /livox/lidar /livox/imu /Odometry /cloud_registered /cloud_registered_body \
  /tf /tf_static /camera/color/image_raw /camera/color/camera_info \
  /camera/depth/image_rect_raw /camera/depth/camera_info \
  /camera/aligned_depth_to_color/image_raw "${MANUAL_BAG_TOPIC[@]}"; then
  fail_runtime bag-recorder-start-failed
fi
BAG_STARTED=true
if ! wait_for_rosbag_subscriptions "bag" \
  /livox/lidar /livox/imu /Odometry /cloud_registered /cloud_registered_body \
  /tf /tf_static /camera/color/image_raw /camera/color/camera_info \
  /camera/depth/image_rect_raw /camera/depth/camera_info \
  /camera/aligned_depth_to_color/image_raw "${MANUAL_BAG_TOPIC[@]}"; then
  fail_runtime bag-subscription-timeout
fi
BAG_RATE_WINDOW_START_NS="$(/usr/bin/date +%s%N)"
if test "${MANUAL_HANDEYE}" = true; then
  MANUAL_OPERATOR_START_FILE="${RUN_TMP}/evidence/manual-handeye-start"
  /usr/bin/python3 - "${RUN_TMP}/evidence/manual-handeye-ready.json" \
    "${MANUAL_OPERATOR_START_FILE}" <<'PY' || fail_runtime manual-handeye-ready-evidence-failed
import json, os, sys
with open(sys.argv[1], "x", encoding="utf-8") as output:
    json.dump({"ready": True, "operator_start_file": sys.argv[2],
               "operator_timeout_seconds": 600}, output,
              sort_keys=True, separators=(",", ":"))
    output.write("\n")
    output.flush()
    os.fsync(output.fileno())
os.chmod(sys.argv[1], 0o600)
PY
  for MANUAL_WAIT_SECOND in $(seq 1 600); do
    if test -f "${MANUAL_OPERATOR_START_FILE}" && test ! -L "${MANUAL_OPERATOR_START_FILE}" \
      && grep -Fxq start "${MANUAL_OPERATOR_START_FILE}"; then
      break
    fi
    for REQUIRED_PROCESS in bag livox fast d435 tf_dynamic_watchdog tf_static_watchdog \
      unitree_bridge manual_observer; do
      assert_process_alive "${REQUIRED_PROCESS}" \
        || fail_runtime "process-exited-while-awaiting-operator:${REQUIRED_PROCESS}"
    done
    test "${MANUAL_WAIT_SECOND}" -lt 600 || fail_runtime manual-operator-start-timeout
    sleep 1
  done
  BAG_RATE_WINDOW_START_NS="$(/usr/bin/date +%s%N)"
fi
for CAPTURE_SECOND in $(seq 1 "${CAPTURE_DURATION}"); do
  sleep 1
  for REQUIRED_PROCESS in bag livox fast d435 tf_dynamic_watchdog tf_static_watchdog \
    safety_supervisor control_cmd control_manual control_api \
    "${MANUAL_REQUIRED_PROCESSES[@]}"; do
    assert_process_alive "${REQUIRED_PROCESS}" \
      || fail_runtime "process-exited-during-capture:${REQUIRED_PROCESS}"
  done
  require_fresh_file "${RUN_TMP}/evidence/tf_dynamic_watchdog-owner.json" 5 \
    || fail_runtime tf-dynamic-watchdog-stale
  require_fresh_file "${RUN_TMP}/evidence/tf_static_watchdog-owner.json" 5 \
    || fail_runtime tf-static-watchdog-stale
done
BAG_RATE_WINDOW_END_NS="$(/usr/bin/date +%s%N)"
printf 'window_start_ns=%s\nwindow_end_ns=%s\n' \
  "${BAG_RATE_WINDOW_START_NS}" "${BAG_RATE_WINDOW_END_NS}" \
  > "${RUN_TMP}/evidence/final-bag-rate-window.txt"
stop_process "bag" || fail_runtime bag-recorder-stop-failed
if ! /usr/bin/python3 "${NODE_GATE}" bag-integrity --bag "${BAG_PATH}" \
  > "${RUN_TMP}/evidence/bag-integrity.json"; then
  fail_runtime bag-integrity-failed
fi
BAG_INTEGRITY_DONE=true
if test "${MANUAL_HANDEYE}" = false; then
  if ! collect_process_result "stationary_monitor"; then
    fail_runtime stationary-monitor-rejected-capture
  fi
  cp -- "${RUN_TMP}/logs/stationary_monitor.stdout-stderr.txt" \
    "${RUN_TMP}/evidence/stationary-monitor.json"
fi
pass_phase

begin_phase shutdown-and-publisher-audit
if ! cleanup_processes; then
  fail_runtime process-cleanup-failed
fi
if ! verify_rosbag_builder_manifest "${ROSBAG_RUNTIME_MANIFEST}" "${ROSBAG_SETUP}" \
  "${ROSBAG_RUNTIME_MODULE}" "${ROSBAG_RUNTIME_PREFIX}" \
  || test "$(/usr/bin/sha256sum -- "${ROSBAG_RUNTIME_MANIFEST}" | cut -d' ' -f1)" \
    != "${ROSBAG_RUNTIME_MANIFEST_SHA256}"; then
  fail_runtime private-rosbag-runtime-changed
fi
if ! snapshot_control_publishers after \
  || ! /usr/bin/python3 "${NODE_GATE}" compare-publishers \
    --before "${RUN_TMP}/evidence/control-publishers-before.json" \
    --after "${RUN_TMP}/evidence/control-publishers-after.json" \
    > "${RUN_TMP}/evidence/control-publishers-comparison.json"; then
  fail_runtime control-publisher-set-changed
fi
if ! wait_for_node_graph_convergence; then
  fail_runtime ros-node-graph-changed
fi
pass_phase

begin_phase bag-validation
if ! run_ros_cli /usr/bin/python3 "${NODE_GATE}" raw-bag-rates \
  --bag "${BAG_PATH}" --spec "${LIVOX_RATE_SPEC}" \
  --minimum-duration "$((CAPTURE_DURATION - 1))" --allow-extra-topics \
  --window-start-ns "${BAG_RATE_WINDOW_START_NS}" \
  --window-end-ns "${BAG_RATE_WINDOW_END_NS}" \
  > "${RUN_TMP}/evidence/final-livox-raw-rates.json"; then
  fail_runtime final-livox-raw-rate-gate-failed
fi
if run_ros_cli /usr/bin/python3 "${VALIDATOR}" --config "${CONTRACT}" --bag "${BAG_PATH}" \
  > "${RUN_TMP}/evidence/bag-validation.json" \
  2> "${RUN_TMP}/logs/bag-validator.stderr.txt"; then
  VALIDATOR_EXIT=0
else
  VALIDATOR_EXIT=$?
fi
if /usr/bin/python3 "${NODE_GATE}" validator \
  --input "${RUN_TMP}/evidence/bag-validation.json" --exit-code "${VALIDATOR_EXIT}" \
  --contract "${CONTRACT}" \
  > "${RUN_TMP}/evidence/validator-classification.json"; then
  CLASSIFICATION_EXIT=0
else
  CLASSIFICATION_EXIT=$?
fi
if test "${CLASSIFICATION_EXIT}" -ne 0 && test "${CLASSIFICATION_EXIT}" -ne 1; then
  fail_runtime validator-classification-failed
fi
CLASSIFICATION_VALUES="$(/usr/bin/python3 - \
  "${RUN_TMP}/evidence/validator-classification.json" <<'PY'
import json, sys
value = json.load(open(sys.argv[1], encoding="utf-8"))
print("true" if value.get("raw_success") else "false",
      "true" if value.get("fusion_complete") else "false",
      "true" if value.get("validator_valid") else "false",
      json.dumps(value.get("failed_edge_groups", []), separators=(",", ":")))
PY
)" || fail_runtime validator-classification-parse-failed
read -r RAW_SUCCESS FUSION_COMPLETE VALIDATOR_VALID FAILED_EDGE_GROUPS_JSON \
  <<< "${CLASSIFICATION_VALUES}"
test "${RAW_SUCCESS}" = true || fail_runtime bag-validator-rejected-capture
pass_phase

PHASE=capture-complete
REASON=capture-complete
RUN_STATUS=success
record_phase pass 0 capture-complete
exit 0
