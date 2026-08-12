#!/usr/bin/env bash
set -euo pipefail
export PYTHONDONTWRITEBYTECODE=1

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
WORKSPACE_ROOT="$(cd -- "$SCRIPT_DIR/../.." && pwd -P)"
CONTRACT="$WORKSPACE_ROOT/config/3d_nav/feasibility_topics.yaml"
OUTPUT_TOPIC="/go2_3d_shadow/planning/bspline"
MIN_DURATION_S=30
WARMUP_S=5
COOLDOWN_S=5
COVERAGE_TOLERANCE_S=0.5
JOIN_MAX_SKEW_S=0.1

usage() {
  printf '%s\n' "Usage: $0 --bag DIR --run-id 1|2|3 --scan-install-prefix DIR --build-manifest FILE --source-provenance FILE [--benchmark-dir DIR] [--duration-s SECONDS]"
}

bag=""
run_id=""
benchmark_dir="$WORKSPACE_ROOT/artifacts/3d_nav_feasibility/benchmark"
duration_s=60
scan_install_prefix=""
build_manifest=""
source_provenance=""
while (($#)); do
  case "$1" in
    --bag) bag="${2:-}"; shift 2 ;;
    --run-id) run_id="${2:-}"; shift 2 ;;
    --benchmark-dir) benchmark_dir="${2:-}"; shift 2 ;;
    --duration-s) duration_s="${2:-}"; shift 2 ;;
    --scan-install-prefix) scan_install_prefix="${2:-}"; shift 2 ;;
    --build-manifest) build_manifest="${2:-}"; shift 2 ;;
    --source-provenance) source_provenance="${2:-}"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) printf 'Unknown argument: %s\n' "$1" >&2; usage >&2; exit 2 ;;
  esac
done
if [[ -z "$bag" || -z "$run_id" || -z "$scan_install_prefix" \
    || -z "$build_manifest" || -z "$source_provenance" ]]; then
  usage >&2
  exit 2
fi
if [[ "$run_id" != "1" && "$run_id" != "2" && "$run_id" != "3" ]]; then
  printf '%s\n' "--run-id must be one of 1,2,3" >&2
  exit 2
fi
if ! python3 - "$duration_s" "$MIN_DURATION_S" <<'PY'
import math
import sys

duration = float(sys.argv[1])
if not math.isfinite(duration) or duration < int(sys.argv[2]):
    raise SystemExit("duration must be finite and at least 30 seconds")
PY
then
  exit 2
fi

bag="$(realpath -- "$bag")"
benchmark_dir="$(realpath -m -- "$benchmark_dir")"
workspace_pattern='^/home/nvidia/Go2_Nav_ws_staging/3d-nav-feasibility-[^/]+$'
staging_pattern='^/home/nvidia/Go2_Nav_ws_staging/3d-nav-feasibility-[^/]+/artifacts/3d_nav_feasibility/benchmark$'
if [[ ! "$WORKSPACE_ROOT" =~ $workspace_pattern ]] \
  || [[ ! "$benchmark_dir" =~ $staging_pattern ]] \
  || [[ "$benchmark_dir" != "$WORKSPACE_ROOT/artifacts/3d_nav_feasibility/benchmark" ]]; then
  printf '%s\n' "benchmark output must be /home/nvidia/Go2_Nav_ws_staging/3d-nav-feasibility-*/artifacts/3d_nav_feasibility/benchmark" >&2
  exit 2
fi
if [[ ! -d "$bag" || ! -f "$CONTRACT" ]]; then
  printf '%s\n' "bag directory or fixed feasibility contract is missing" >&2
  exit 2
fi

# Deployment is a fresh archive without .git. All locations are explicit
# because successful builds live under artifacts/.../build/<id>/install.
for raw_preflight_path in "$source_provenance" "$build_manifest" "$scan_install_prefix"; do
  [[ ! -L "$raw_preflight_path" ]] || {
    printf 'pre-output path must not be a symlink: %s\n' "$raw_preflight_path" >&2
    exit 1
  }
done
SOURCE_SIDECAR="$(realpath -e -- "$source_provenance")"
BUILD_MANIFEST="$(realpath -e -- "$build_manifest")"
SCAN_INSTALL_PREFIX="$(realpath -e -- "$scan_install_prefix")"
PROVENANCE_HELPER="$SCRIPT_DIR/feasibility_provenance.py"
for preflight_file in "$SOURCE_SIDECAR" "$BUILD_MANIFEST" "$PROVENANCE_HELPER"; do
  [[ -f "$preflight_file" && ! -L "$preflight_file" ]] || {
    printf 'pre-output provenance file missing or symlink: %s\n' "$preflight_file" >&2
    exit 1
  }
done
[[ -d "$SCAN_INSTALL_PREFIX" && ! -L "$SCAN_INSTALL_PREFIX" \
    && "$SCAN_INSTALL_PREFIX" == "$WORKSPACE_ROOT"/artifacts/3d_nav_feasibility/build/*/install ]] || {
  printf '%s\n' 'scan install prefix is outside the staging build layout' >&2
  exit 1
}
preflight_json="$(python3 "$PROVENANCE_HELPER" preflight \
  --source-root "$WORKSPACE_ROOT" --source-provenance "$SOURCE_SIDECAR" \
  --install-prefix "$SCAN_INSTALL_PREFIX" --build-manifest "$BUILD_MANIFEST")"
python3 - "$preflight_json" <<'PY'
import json
import sys

value = json.loads(sys.argv[1])
required = {
    "bag_validator_sha256", "bag_contract_sha256", "publisher_sha256",
    "runner_sha256", "summarizer_sha256", "launch_source_sha256",
    "launch_install_sha256", "planner_config_sha256",
    "planner_config_install_sha256", "scan_install_tree_sha256",
}
if not required <= value.keys():
    raise SystemExit("shadow preflight omitted a critical artifact identity")
PY
bag_snapshot_before_json="$(python3 - "$bag" <<'PY'
import hashlib
import json
import sys
from pathlib import Path

root = Path(sys.argv[1]).resolve()
files = []
for path in sorted(root.rglob("*")):
    if path.is_symlink():
        raise SystemExit("bag snapshot refuses symlinks")
    if path.is_file():
        files.append({
            "path": path.relative_to(root).as_posix(),
            "size": path.stat().st_size,
            "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        })
print(json.dumps(files, sort_keys=True, separators=(",", ":")))
PY
)"

mkdir -p -- "$benchmark_dir"
benchmark_dir="$(realpath -- "$benchmark_dir")"
run_dir="$benchmark_dir/run-$run_id"
temporary_prefix=".run-${run_id}.tmp."
temporary_dir=""
failure_dir=""
background_pids=()
declare -A child_names=()
declare -A child_finished=()
child_status_log=""
validation_temporary=""
failure_phase="initialization"
lock_dir="$benchmark_dir/.benchmark.private-lock"
lock_owned=0

normalize_status() {
  local name="$1" raw="$2"
  if [[ "$name" == "scan_planner" \
      && ( "$raw" == "0" || "$raw" == "130" || "$raw" == "143" ) ]]; then
    printf '0'
  elif [[ "$name" == "bag_play" && ( "$raw" == "0" || "$raw" == "124" ) ]]; then
    printf '0'
  elif [[ "$name" != "scan_planner" && "$name" != "bag_play" && "$raw" == "0" ]]; then
    printf '0'
  else
    printf '1'
  fi
}

record_started() {
  local name="$1" pid="$2"
  child_names["$pid"]="$name"
  printf '%s\t%s\tstarted\t\t\n' "$name" "$pid" >>"$child_status_log"
}

record_finished() {
  local name="$1" pid="$2" raw="$3" normalized
  normalized="$(normalize_status "$name" "$raw")"
  printf '%s\t%s\tfinished\t%s\t%s\n' \
    "$name" "$pid" "$raw" "$normalized" >>"$child_status_log"
  child_finished["$pid"]=1
}

cleanup() {
  local pid
  for pid in "${background_pids[@]:-}"; do
    if [[ "${child_finished[$pid]:-0}" == "1" ]]; then
      continue
    fi
    kill -TERM "$pid" 2>/dev/null || true
    set +e
    wait "$pid" 2>/dev/null
    local raw=$?
    set -e
    if [[ -n "${child_names[$pid]:-}" ]]; then
      record_finished "${child_names[$pid]}" "$pid" "$raw"
    fi
  done
  if [[ -n "${validation_temporary:-}" && ! -L "$validation_temporary" ]]; then
    local resolved_validation
    resolved_validation="$(realpath -m -- "$validation_temporary")"
    if [[ "$(dirname -- "$resolved_validation")" == "$benchmark_dir" ]] \
      && [[ "$(basename -- "$resolved_validation")" == ".bag_validation."*".tmp" ]]; then
      find "$resolved_validation" -maxdepth 0 -delete 2>/dev/null || true
    fi
  fi
  if [[ -n "${temporary_dir:-}" && ! -L "$temporary_dir" ]]; then
    local resolved
    resolved="$(realpath -m -- "$temporary_dir")"
    if [[ -d "$resolved" ]] \
      && [[ "$(dirname -- "$resolved")" == "$benchmark_dir" ]] \
      && [[ "$(basename -- "$resolved")" == "$temporary_prefix"* ]]; then
      if [[ ! -e "$resolved/failure_manifest.json" ]]; then
        python3 - "$resolved/failure_manifest.json" "$child_status_log" \
          "$failure_phase" <<'PY' 2>/dev/null || true
import csv
import json
import sys
from pathlib import Path

statuses = {}
log = Path(sys.argv[2])
if log.is_file():
    for name, pid, state, raw, normalized in csv.reader(
        log.open(encoding="utf-8"), delimiter="\t"
    ):
        value = statuses.setdefault(name, {"pid": int(pid), "raw": None, "normalized": None})
        if state == "finished":
            value.update({"raw": int(raw), "normalized": int(normalized)})
Path(sys.argv[1]).write_text(json.dumps({
    "schema_version": 1, "phase": sys.argv[3],
    "reason": "runner terminated before normal promotion",
    "process_statuses": statuses,
}, sort_keys=True) + "\n", encoding="utf-8")
PY
      fi
      local failure_inode
      failure_inode="$(stat -c '%d:%i' "$resolved")"
      if [[ ! -e "$failure_dir" && ! -L "$failure_dir" ]]; then
        mv -T -n -- "$resolved" "$failure_dir" 2>/dev/null || true
      fi
      if [[ ! -e "$resolved" && -d "$failure_dir" && ! -L "$failure_dir" \
          && "$(stat -c '%d:%i' "$failure_dir")" == "$failure_inode" ]]; then
        temporary_dir=""
      else
        printf 'failure target occupied; evidence preserved at %s\n' "$resolved" >&2
      fi
    fi
  fi
  if [[ "${lock_owned:-0}" == "1" && -d "${lock_dir:-}" \
      && ! -L "$lock_dir" && "$(dirname -- "$lock_dir")" == "$benchmark_dir" ]]; then
    rmdir -- "$lock_dir" 2>/dev/null || true
    lock_owned=0
  fi
}

cleanup_for_signal() {
  local exit_code="$1"
  trap - EXIT HUP INT TERM
  cleanup
  exit "$exit_code"
}

trap cleanup EXIT
trap 'cleanup_for_signal 129' HUP
trap 'cleanup_for_signal 130' INT
trap 'cleanup_for_signal 143' TERM

if ! mkdir -- "$lock_dir"; then
  printf '%s\n' "benchmark is locked or lock target is occupied; inspect before recovery" >&2
  exit 1
fi
chmod 700 -- "$lock_dir"
lock_owned=1
if [[ -e "$run_dir" || -L "$run_dir" ]]; then
  printf '%s\n' "run output must be new" >&2
  exit 2
fi
temporary_dir="$(mktemp -d "$benchmark_dir/${temporary_prefix}XXXXXX")"
chmod 700 -- "$temporary_dir"
failure_dir="$benchmark_dir/.failure-run-${run_id}-$(python3 - <<'PY'
import secrets
print(secrets.token_hex(12))
PY
)"
printf '%s\n' "$bag_snapshot_before_json" >"$temporary_dir/bag_snapshot_before.json"
child_status_log="$temporary_dir/child_statuses.tsv"
: >"$child_status_log"

source /opt/ros/foxy/setup.bash
source "$SCAN_INSTALL_PREFIX/setup.bash"
export ROS_LOCALHOST_ONLY=1
domain_selected=""
for candidate in $(seq 101 232); do
  set +e
  candidate_graph="$(ROS_DOMAIN_ID="$candidate" timeout 1 ros2 node list 2>/dev/null)"
  candidate_status=$?
  set -e
  if [[ "$candidate_status" == "0" && -z "$candidate_graph" ]]; then
    domain_selected="$candidate"
    break
  fi
done
if [[ -z "$domain_selected" ]]; then
  printf '%s\n' "no unused isolated ROS domain is available" >&2
  exit 1
fi
export ROS_DOMAIN_ID="$domain_selected"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"

graph_audit() {
  local phase="$1"
  ros2 node list >"$temporary_dir/graph_${phase}_nodes.log"
  ros2 topic list -t >"$temporary_dir/graph_${phase}_topics.log"
  if [[ "$phase" == "before" || "$phase" == "after" ]]; then
    if [[ -s "$temporary_dir/graph_${phase}_nodes.log" ]]; then
      printf '%s\n' "isolated ROS domain is not empty" >&2
      return 1
    fi
  elif [[ "$phase" == "launched" || "$phase" == "steady_complete" ]] \
      && [[ "$(sort -u "$temporary_dir/graph_${phase}_nodes.log")" \
      != "/go2_3d_shadow/scan_planner" ]]; then
    printf '%s\n' "shadow graph contains an unexpected node" >&2
    return 1
  fi
  if grep -Eiq 'nav2|controller|sender|gateway|unitree' \
      "$temporary_dir/graph_${phase}_nodes.log"; then
    printf '%s\n' "ambient motion/control node detected in isolated domain" >&2
    return 1
  fi
  local control_topic
  for control_topic in /cmd_vel /go2_3d_shadow/cmd_vel; do
    ros2 topic info -v "$control_topic" \
      >"$temporary_dir/graph_${phase}_$(printf '%s' "$control_topic" | tr '/' '_').log" 2>&1 || true
    if grep -Eq 'Publisher count: [1-9]' \
        "$temporary_dir/graph_${phase}_$(printf '%s' "$control_topic" | tr '/' '_').log"; then
      printf '%s\n' "control publisher detected in isolated domain" >&2
      return 1
    fi
  done
}
graph_audit before
failure_phase="source_and_bag_validation"

launch_source="$WORKSPACE_ROOT/src/Go2_navigation/go2_3d_nav_bringup/launch/scan_shadow.launch.py"
config_source="$WORKSPACE_ROOT/src/Go2_navigation/go2_3d_nav_bringup/config/scan_shadow.yaml"
launch_install="$SCAN_INSTALL_PREFIX/go2_3d_nav_bringup/share/go2_3d_nav_bringup/launch/scan_shadow.launch.py"
config_install="$SCAN_INSTALL_PREFIX/go2_3d_nav_bringup/share/go2_3d_nav_bringup/config/scan_shadow.yaml"
for required_path in "$launch_source" "$config_source" "$launch_install" "$config_install"; do
  [[ -e "$required_path" ]] || {
    printf 'required provenance artifact missing: %s\n' "$required_path" >&2
    exit 1
  }
done
python3 - "$temporary_dir/provenance_observed.json" "$preflight_json" \
  "$ROS_DOMAIN_ID" "$RMW_IMPLEMENTATION" "$bag" "$benchmark_dir" "$duration_s" \
  "$SCAN_INSTALL_PREFIX" "$BUILD_MANIFEST" "$SOURCE_SIDECAR" <<'PY'
import json
import sys
from pathlib import Path

value = json.loads(sys.argv[2])
value.update({
    "workspace_dirty": False,
    "ros_domain_id": int(sys.argv[3]),
    "rmw_implementation": sys.argv[4],
    "command": [
        "run_shadow_benchmark.sh", "--bag", sys.argv[5],
        "--run-id", "<1|2|3>", "--benchmark-dir", sys.argv[6],
        "--duration-s", sys.argv[7],
        "--scan-install-prefix", sys.argv[8],
        "--build-manifest", sys.argv[9],
        "--source-provenance", sys.argv[10],
    ],
})
Path(sys.argv[1]).write_text(json.dumps(value, sort_keys=True) + "\n", encoding="utf-8")
PY

python3 "$SCRIPT_DIR/validate_feasibility_bag.py" \
  --config "$CONTRACT" --bag "$bag" >"$temporary_dir/bag_validation_observed.json"
python3 - "$temporary_dir/bag_validation_observed.json" <<'PY'
import json
import sys

value = json.load(open(sys.argv[1], encoding="utf-8"))
if value.get("valid") is not True or not value.get("bag_sha256"):
    raise SystemExit("bag validation did not pass")
PY

if [[ -e "$run_dir" || -L "$run_dir" ]]; then
  printf '%s\n' "run output appeared while acquiring benchmark lock" >&2
  exit 1
fi
validation_sha="$(sha256sum -- "$temporary_dir/bag_validation_observed.json" | awk '{print $1}')"
input_manifest="$benchmark_dir/input_manifest.json"
fixed_validation="$benchmark_dir/bag_validation.json"
if [[ ! -e "$input_manifest" && ! -L "$input_manifest" ]]; then
  if [[ -e "$fixed_validation" || -L "$fixed_validation" ]]; then
    printf '%s\n' "orphan bag validation evidence exists" >&2
    exit 1
  fi
  validation_temporary="$(mktemp "$benchmark_dir/.bag_validation.XXXXXX.tmp")"
  cp -- "$temporary_dir/bag_validation_observed.json" "$validation_temporary"
  validation_inode="$(stat -c '%d:%i' "$validation_temporary")"
  mv -T -n -- "$validation_temporary" "$fixed_validation"
  if [[ -e "$validation_temporary" || ! -f "$fixed_validation" \
      || -L "$fixed_validation" \
      || "$(stat -c '%d:%i' "$fixed_validation")" != "$validation_inode" ]]; then
    printf '%s\n' 'atomic no-replace bag validation establishment failed' >&2
    exit 1
  fi
  validation_temporary=""
  input_candidate="$temporary_dir/input_manifest_candidate.json"
  python3 - "$input_candidate" "$fixed_validation" "$bag" "$CONTRACT" \
    "$SCRIPT_DIR/validate_feasibility_bag.py" "$temporary_dir/provenance_observed.json" \
    "$duration_s" "$WARMUP_S" "$COOLDOWN_S" "$COVERAGE_TOLERANCE_S" \
    "$JOIN_MAX_SKEW_S" <<'PY'
import hashlib
import json
import os
import sys
from pathlib import Path

output, validation_name, bag, contract, validator, provenance_path = map(Path, sys.argv[1:7])
sha = lambda path: hashlib.sha256(path.read_bytes()).hexdigest()
validation = json.loads(validation_name.read_text(encoding="utf-8"))
required_run_ids=[1,2,3]
steady_s, warmup_s, cooldown_s, coverage_s, join_skew_s = map(float, sys.argv[7:12])
provenance = json.loads(provenance_path.read_text(encoding="utf-8"))
contract_data = json.loads(contract.read_text(encoding="utf-8"))
cloud_contract = next(item for item in contract_data["inputs"] if item["id"] == "cloud_registered")
manifest = {
    "schema_version": 2,
    "bag_path": str(bag.resolve()),
    "bag_sha256": validation["bag_sha256"],
    "bag_validation": {"file": validation_name.name, "sha256": sha(validation_name)},
    "bag_contract_sha256": sha(contract),
    "bag_validator_sha256": sha(validator),
    "required_run_ids": required_run_ids,
    "min_samples_per_run": 30,
    "max_planning_p95_ms": 200.0,
    "planning_duration_source": "structured-scan-event",
    "planning_event_schema": [
        "run_id", "cycle_id", "monotonic_elapsed_s", "window", "producer",
        "planning_duration_ms", "deadline_miss", "outcome",
    ],
    "post_plan_delivery_metric_is_gate": False,
    "window": {
        "clock": "runner_monotonic", "warmup_s": warmup_s,
        "steady_s": steady_s, "cooldown_s": cooldown_s,
        "steady_start_s": warmup_s, "steady_end_s": warmup_s + steady_s,
        "total_duration_s": warmup_s + steady_s + cooldown_s,
        "coverage_tolerance_s": coverage_s, "join_max_skew_s": join_skew_s,
    },
    "rates": {
        "bag_play_rate": 1.0, "input_min_hz": float(cloud_contract["min_hz"]),
        "input_max_gap_s": float(cloud_contract["max_gap_s"]),
        "output_min_hz": 0.1,
    },
    "provenance": provenance,
    "mode": "planner-only-shadow",
    "pct_in_steady_state": False,
}
temporary = output.with_name(f".{output.name}.{os.getpid()}.tmp")
temporary.write_text(json.dumps(manifest, sort_keys=True) + "\n", encoding="utf-8")
os.replace(temporary, output)
PY
  if [[ -e "$input_manifest" || -L "$input_manifest" ]]; then
    printf '%s\n' "input manifest appeared before atomic establishment" >&2
    exit 1
  fi
  input_candidate_inode="$(stat -c '%d:%i' "$input_candidate")"
  mv -T -n -- "$input_candidate" "$input_manifest"
  if [[ -e "$input_candidate" || ! -f "$input_manifest" \
      || -L "$input_manifest" \
      || "$(stat -c '%d:%i' "$input_manifest")" != "$input_candidate_inode" ]]; then
    printf '%s\n' 'atomic no-replace input manifest establishment failed' >&2
    exit 1
  fi
else
  if [[ -L "$input_manifest" || -L "$fixed_validation" ]]; then
    printf '%s\n' "fixed input evidence must not be symlinks" >&2
    exit 1
  fi
  if [[ "$(sha256sum -- "$fixed_validation" | awk '{print $1}')" != "$validation_sha" ]]; then
    printf '%s\n' "validated bag does not match fixed benchmark input" >&2
    exit 1
  fi
  python3 - "$input_manifest" "$temporary_dir/provenance_observed.json" <<'PY'
import json
import sys

fixed = json.load(open(sys.argv[1], encoding="utf-8"))["provenance"]
observed = json.load(open(sys.argv[2], encoding="utf-8"))
if fixed != observed:
    raise SystemExit("runtime provenance differs from fixed benchmark input")
PY
fi
input_sha_before="$(sha256sum -- "$input_manifest" | awk '{print $1}')"
failure_phase="prelaunch"
for command_name in ros2 tegrastats timeout; do
  command -v "$command_name" >/dev/null
done

run_instance_uuid="$(python3 - <<'PY'
import uuid
print(uuid.uuid4())
PY
)"
started_utc="$(date -u +%Y-%m-%dT%H:%M:%SZ)"
started_monotonic_ns="$(python3 - <<'PY'
import time
print(time.monotonic_ns())
PY
)"
total_duration_s="$(python3 - "$WARMUP_S" "$duration_s" "$COOLDOWN_S" <<'PY'
import sys
print(sum(map(float, sys.argv[1:])))
PY
)"
benchmark_origin_ns="$started_monotonic_ns"

ros2 launch go2_3d_nav_bringup scan_shadow.launch.py \
  shadow_mode:=true use_sim_time:=true \
  >"$temporary_dir/scan.log" 2>&1 &
scan_pid=$!
failure_phase="runtime"
background_pids+=("$scan_pid")
record_started scan_planner "$scan_pid"
sleep 3
scan_alive=1
kill -0 "$scan_pid" 2>/dev/null || scan_alive=0
ros2 node list | grep -Fxq "/go2_3d_shadow/scan_planner" || scan_alive=0
graph_audit launched
ros2 topic info -v "$OUTPUT_TOPIC" >"$temporary_dir/output_topic_info.log" 2>&1
grep -Eq 'Publisher count: 1$' "$temporary_dir/output_topic_info.log" || {
  printf '%s\n' "shadow trajectory must have exactly one publisher" >&2
  exit 1
}

python3 - "$benchmark_origin_ns" "$total_duration_s" "$WARMUP_S" "$duration_s" \
  "$temporary_dir/resource_samples.csv" "$temporary_dir/tegrastats_child_status.txt" \
  >"$temporary_dir/tegrastats.log" 2>&1 <<'PY' &
import csv
import re
import subprocess
import sys
import time

origin_ns = int(sys.argv[1])
total_s, warmup_s, steady_s = map(float, sys.argv[2:5])
output = sys.argv[5]
status_output = sys.argv[6]
steady_end_s = warmup_s + steady_s
process = subprocess.Popen(
    ["tegrastats", "--interval", "100"], stdout=subprocess.PIPE,
    stderr=subprocess.STDOUT, text=True,
)
with open(output, "x", newline="", encoding="utf-8") as stream:
    writer = csv.writer(stream, lineterminator="\n")
    writer.writerow([
        "monotonic_elapsed_s", "cpu_percent", "gpu_percent",
        "ram_used_mb", "temperature_c",
    ])
    while (time.monotonic_ns() - origin_ns) / 1e9 <= total_s:
        line = process.stdout.readline()
        if not line:
            break
        elapsed = (time.monotonic_ns() - origin_ns) / 1e9
        if not warmup_s <= elapsed <= steady_end_s:
            continue
        cpu_block = re.search(r"CPU \[([^]]+)\]", line)
        gpu = re.search(r"GR3D_FREQ\s+(\d+(?:\.\d+)?)%", line)
        ram = re.search(r"RAM\s+(\d+(?:\.\d+)?)/", line)
        temperatures = [float(value) for value in re.findall(
            r"(?:CPU|GPU|SOC\d*)@(\d+(?:\.\d+)?)C", line
        )]
        entries = cpu_block.group(1).split(",") if cpu_block else []
        cpu_values = []
        for entry in entries:
            match = re.search(r"(\d+(?:\.\d+)?)%@", entry)
            cpu_values.append(float(match.group(1)) if match else 0.0)
        if cpu_values and gpu and ram and temperatures:
            writer.writerow([
                elapsed, sum(cpu_values) / len(cpu_values), float(gpu.group(1)),
                float(ram.group(1)), max(temperatures),
            ])
            stream.flush()
subprocess.run(["tegrastats", "--stop"], check=True, capture_output=True, text=True)
raw = process.wait(timeout=5)
with open(status_output, "x", encoding="utf-8") as stream:
    stream.write(f"{raw}\n")
if raw != 0:
    raise SystemExit(raw or 1)
PY
tegra_pid=$!
background_pids+=("$tegra_pid")
record_started tegrastats "$tegra_pid"
python3 - "$benchmark_origin_ns" "$total_duration_s" "$WARMUP_S" "$duration_s" \
  "$temporary_dir/topic_samples.csv" "$OUTPUT_TOPIC" \
  >"$temporary_dir/topic_collector.log" 2>&1 <<'PY' &
import csv
import math
import sys
import time
from collections import deque

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from scan_planner_msgs.msg import Bspline
from sensor_msgs.msg import PointCloud2

origin_ns = int(sys.argv[1])
total_s, warmup_s, steady_s = map(float, sys.argv[2:5])
steady_end_s = warmup_s + steady_s
output_path = sys.argv[5]
output_topic = sys.argv[6]
input_arrivals = deque()
output_arrivals = deque()
input_gaps = deque()
last_input = None
clock_ns = None
sample_count = 0
invalid_sample = False


def prune(values, now):
    while values and values[0] < now - 1.0:
        values.popleft()


rclpy.init()
node = rclpy.create_node("scan_shadow_metrics_collector")
stream = open(output_path, "x", newline="", encoding="utf-8")
writer = csv.writer(stream, lineterminator="\n")
writer.writerow([
    "monotonic_elapsed_s", "input_rate_hz", "output_rate_hz",
    "post_plan_delivery_latency_ms", "input_max_gap_s", "input_drop_observed",
])
stream.flush()


def on_clock(message):
    global clock_ns
    clock_ns = message.clock.sec * 1_000_000_000 + message.clock.nanosec


def on_input(_message):
    global last_input
    now = time.monotonic()
    if last_input is not None:
        input_gaps.append(now - last_input)
    last_input = now
    input_arrivals.append(now)
    prune(input_arrivals, now)


def on_output(message):
    global invalid_sample, sample_count
    now = time.monotonic()
    output_arrivals.append(now)
    prune(input_arrivals, now)
    prune(output_arrivals, now)
    if clock_ns is None:
        return
    start_ns = message.start_time.sec * 1_000_000_000 + message.start_time.nanosec
    post_plan_delivery_ms = (clock_ns - start_ns) / 1_000_000.0
    elapsed = (time.monotonic_ns() - origin_ns) / 1e9
    if not warmup_s <= elapsed <= steady_end_s:
        return
    values = (
        elapsed,
        float(len(input_arrivals)),
        float(len(output_arrivals)),
        post_plan_delivery_ms,
        max(input_gaps, default=0.0),
        0.0,
    )
    if not all(math.isfinite(value) and value >= 0.0 for value in values):
        invalid_sample = True
        return
    writer.writerow(values)
    stream.flush()
    sample_count += 1


node.create_subscription(Clock, "/clock", on_clock, qos_profile_sensor_data)
node.create_subscription(PointCloud2, "/cloud_registered", on_input, qos_profile_sensor_data)
node.create_subscription(Bspline, output_topic, on_output, 10)
try:
    while (time.monotonic_ns() - origin_ns) / 1e9 < total_s:
        rclpy.spin_once(node, timeout_sec=0.1)
finally:
    stream.close()
    node.destroy_node()
    rclpy.shutdown()
if invalid_sample or sample_count < 30:
    raise SystemExit("topic collector has invalid or fewer than 30 output samples")
PY
topic_collector_pid=$!
background_pids+=("$topic_collector_pid")
record_started topic_collector "$topic_collector_pid"

timeout --signal=INT --kill-after=5 "$total_duration_s" \
  ros2 bag play "$bag" --clock --loop --rate 1.0 \
  >"$temporary_dir/bag_play.log" 2>&1 &
bag_pid=$!
background_pids+=("$bag_pid")
record_started bag_play "$bag_pid"
( sleep "$WARMUP_S"; python3 "$SCRIPT_DIR/publish_test_initial_path.py" ) \
  >"$temporary_dir/initial_path.log" 2>&1 &
path_pid=$!
background_pids+=("$path_pid")
record_started initial_path "$path_pid"

sleep "$(python3 - "$WARMUP_S" <<'PY'
import sys
print(float(sys.argv[1]) + 1.0)
PY
)"
graph_audit active
for observed_topic in /cloud_registered "$OUTPUT_TOPIC"; do
  topic_token="$(printf '%s' "$observed_topic" | tr '/' '_')"
  ros2 topic info -v "$observed_topic" \
    >"$temporary_dir/active_${topic_token}_info.log" 2>&1
  grep -Eq 'Publisher count: 1$' "$temporary_dir/active_${topic_token}_info.log" || {
    printf 'topic does not have exactly one publisher: %s\n' "$observed_topic" >&2
    exit 1
  }
done

set +e
wait "$path_pid"
initial_path_status=$?
record_finished initial_path "$path_pid" "$initial_path_status"
wait "$bag_pid"
bag_raw_status=$?
record_finished bag_play "$bag_pid" "$bag_raw_status"
wait "$topic_collector_pid"
topic_collector_status=$?
record_finished topic_collector "$topic_collector_pid" "$topic_collector_status"
wait "$tegra_pid"
tegra_raw_status=$?
if [[ -f "$temporary_dir/tegrastats_child_status.txt" ]]; then
  tegra_child_raw="$(tr -d '\r\n' <"$temporary_dir/tegrastats_child_status.txt")"
else
  tegra_child_raw=999
fi
record_finished tegrastats "$tegra_pid" "$tegra_child_raw"
set -e
bag_status=1
if [[ "$bag_raw_status" == "0" || "$bag_raw_status" == "124" ]]; then
  bag_status=0
fi
kill -0 "$scan_pid" 2>/dev/null || scan_alive=0
ros2 node list | grep -Fxq "/go2_3d_shadow/scan_planner" || scan_alive=0
graph_audit steady_complete
kill -INT "$scan_pid" 2>/dev/null || true
set +e
wait "$scan_pid" 2>/dev/null
scan_raw_status=$?
record_finished scan_planner "$scan_pid" "$scan_raw_status"
set -e
background_pids=()
scan_status=0
if [[ "$scan_alive" != "1" ]] \
  || [[ "$scan_raw_status" != "0" && "$scan_raw_status" != "130" && "$scan_raw_status" != "143" ]]; then
  scan_status=1
fi
graph_audit after

failure_phase="evidence_join"
record_started metrics_join "$$"
set +e
python3 - "$run_id" "$temporary_dir" <<'PY'
import csv
import math
import re
import sys
from pathlib import Path

run_id = int(sys.argv[1])
root = Path(sys.argv[2])

columns = [
    "run_id", "sample_index", "cycle_id", "monotonic_elapsed_s",
    "resource_monotonic_elapsed_s", "topic_monotonic_elapsed_s",
    "event_monotonic_elapsed_s", "resource_topic_skew_s", "resource_event_skew_s",
    "cpu_percent", "gpu_percent",
    "ram_used_mb", "temperature_c", "input_rate_hz", "output_rate_hz",
    "post_plan_delivery_latency_ms", "input_max_gap_s", "input_drop_count",
    "input_drop_observed", "backlog_observed", "backlog_detected", "oom_detected",
]
with (root / "metrics.csv").open("w", newline="", encoding="utf-8") as stream:
    csv.writer(stream, lineterminator="\n").writerow(columns)
scan_text = (root / "scan.log").read_text(errors="replace").lower()
if re.search(r"out of memory|oom-kill|std::bad_alloc|signal 9|killed", scan_text):
    raise SystemExit("OOM evidence detected")
if re.search(r"queue overflow|backlog|message lost|dropp(?:ed|ing)", scan_text):
    raise SystemExit("backlog/drop evidence detected")
raise SystemExit(
    "structured planning telemetry is unavailable; timestamp join cannot be formed"
)
PY
metrics_parser_status=$?
set -e
record_finished metrics_join "$$" "$metrics_parser_status"

# Upstream SCAN currently publishes only a post-plan trajectory start epoch. It
# does not publish the structured cycle duration needed for the planning p95
# gate. Preserve an explicit empty contract artifact and fail closed; do not
# reinterpret post-plan delivery delay as planning duration.
printf '%s\n' \
  'run_id,cycle_id,monotonic_elapsed_s,window,producer,planning_duration_ms,deadline_miss,outcome' \
  >"$temporary_dir/planning_events.csv"
printf '%s\n' 'structured SCAN planning_duration events unavailable' \
  >"$temporary_dir/planning_events.log"
planning_event_status=1
record_started planning_telemetry "$$"
record_finished planning_telemetry "$$" "$planning_event_status"
collector_status=1
if [[ "$topic_collector_status" == "0" && "$metrics_parser_status" == "0" \
  && "$planning_event_status" == "0" ]]; then
  collector_status=0
fi

python3 - "$bag" >"$temporary_dir/bag_snapshot_after.json" <<'PY'
import hashlib
import json
import sys
from pathlib import Path

root = Path(sys.argv[1]).resolve()
files = []
for path in sorted(root.rglob("*")):
    if path.is_symlink():
        raise SystemExit("bag snapshot refuses symlinks")
    if path.is_file():
        files.append({
            "path": path.relative_to(root).as_posix(),
            "size": path.stat().st_size,
            "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        })
print(json.dumps(files, sort_keys=True, separators=(",", ":")))
PY
cmp -s "$temporary_dir/bag_snapshot_before.json" \
  "$temporary_dir/bag_snapshot_after.json" || {
  printf '%s\n' "bag files changed during benchmark" >&2
  exit 1
}

metrics_sha="$(sha256sum -- "$temporary_dir/metrics.csv" | awk '{print $1}')"
planning_events_sha="$(sha256sum -- "$temporary_dir/planning_events.csv" | awk '{print $1}')"
bag_before_sha="$(sha256sum -- "$temporary_dir/bag_snapshot_before.json" | awk '{print $1}')"
bag_after_sha="$(sha256sum -- "$temporary_dir/bag_snapshot_after.json" | awk '{print $1}')"
finished_utc="$(date -u +%Y-%m-%dT%H:%M:%SZ)"
finished_monotonic_ns="$(python3 - <<'PY'
import time
print(time.monotonic_ns())
PY
)"
observation_digest="$(python3 - "$temporary_dir/metrics.csv" \
  "$temporary_dir/planning_events.csv" <<'PY'
import csv
import hashlib
import json
import sys

value = {}
for label, name in (("metrics", sys.argv[1]), ("events", sys.argv[2])):
    with open(name, newline="", encoding="utf-8") as stream:
        value[label] = [
            {key: item for key, item in row.items() if key != "run_id"}
            for row in csv.DictReader(stream)
        ]
print(hashlib.sha256(json.dumps(
    value, sort_keys=True, separators=(",", ":")
).encode()).hexdigest())
PY
)"
python3 - "$temporary_dir/run_manifest.json" "$run_id" "$input_sha_before" \
  "$metrics_sha" "$planning_events_sha" "$scan_status" "$bag_status" \
  "$initial_path_status" "$collector_status" "$scan_raw_status" "$bag_raw_status" \
  "$topic_collector_status" "$tegra_child_raw" "$metrics_parser_status" \
  "$planning_event_status" "$input_manifest" "$bag" "$benchmark_dir" \
  "$duration_s" "$bag_before_sha" "$bag_after_sha" "$run_instance_uuid" \
  "$started_utc" "$finished_utc" "$started_monotonic_ns" \
  "$finished_monotonic_ns" "$bag_pid" "$observation_digest" \
  "$SCAN_INSTALL_PREFIX" "$BUILD_MANIFEST" "$SOURCE_SIDECAR" <<'PY'
import hashlib
import json
import sys
from pathlib import Path

output = Path(sys.argv[1])
fixed = json.load(open(sys.argv[16], encoding="utf-8"))
def normalize(name, raw):
    allowed = {"scan_planner": {0, 130, 143}, "bag_play": {0, 124}}.get(name, {0})
    return 0 if raw in allowed else 1

provenance_sha = hashlib.sha256(json.dumps(
    fixed["provenance"], sort_keys=True, separators=(",", ":")
).encode()).hexdigest()
value = {
    "schema_version": 2,
    "run_id": int(sys.argv[2]),
    "input_manifest_sha256": sys.argv[3],
    "provenance_sha256": provenance_sha,
    "window": fixed["window"],
    "command": [
        "run_shadow_benchmark.sh", "--bag", sys.argv[17],
        "--run-id", sys.argv[2], "--benchmark-dir", sys.argv[18],
        "--duration-s", sys.argv[19],
        "--scan-install-prefix", sys.argv[29],
        "--build-manifest", sys.argv[30],
        "--source-provenance", sys.argv[31],
    ],
    "run_instance_uuid": sys.argv[22],
    "started_utc": sys.argv[23],
    "finished_utc": sys.argv[24],
    "started_monotonic_ns": int(sys.argv[25]),
    "finished_monotonic_ns": int(sys.argv[26]),
    "playback_identity": {
        "pid": int(sys.argv[27]),
        "bag_sha256": fixed["bag_sha256"],
        "ros_domain_id": fixed["provenance"]["ros_domain_id"],
    },
    "observation_digest": sys.argv[28],
    "metrics": {"file": "metrics.csv", "sha256": sys.argv[4]},
    "planning_events": {"file": "planning_events.csv", "sha256": sys.argv[5]},
    "bag_snapshot_before": {
        "file": "bag_snapshot_before.json", "sha256": sys.argv[20]
    },
    "bag_snapshot_after": {
        "file": "bag_snapshot_after.json", "sha256": sys.argv[21]
    },
    "process_exit_codes": {
        "scan_planner": int(sys.argv[6]),
        "bag_play": int(sys.argv[7]),
        "initial_path": int(sys.argv[8]),
        "metrics_collector": int(sys.argv[9]),
    },
    "process_statuses": {
        name: {"raw": raw, "normalized": normalize(name, raw)}
        for name, raw in {
            "scan_planner": int(sys.argv[10]), "bag_play": int(sys.argv[11]),
            "initial_path": int(sys.argv[8]), "topic_collector": int(sys.argv[12]),
            "tegrastats": int(sys.argv[13]), "metrics_join": int(sys.argv[14]),
            "planning_telemetry": int(sys.argv[15]),
        }.items()
    },
}
output.write_text(json.dumps(value, sort_keys=True) + "\n", encoding="utf-8")
if any(status["normalized"] for status in value["process_statuses"].values()):
    failure = {
        "schema_version": 1,
        "phase": "shadow_benchmark",
        "reason": "one or more subprocesses failed or telemetry is unavailable",
        "process_statuses": value["process_statuses"],
    }
    output.with_name("failure_manifest.json").write_text(
        json.dumps(failure, sort_keys=True) + "\n", encoding="utf-8"
    )
PY

input_sha_after="$(sha256sum -- "$input_manifest" | awk '{print $1}')"
if [[ "$input_sha_before" != "$input_sha_after" ]]; then
  printf '%s\n' "fixed input manifest changed during run" >&2
  exit 1
fi
postflight_json="$(python3 "$PROVENANCE_HELPER" preflight \
  --source-root "$WORKSPACE_ROOT" --source-provenance "$SOURCE_SIDECAR" \
  --install-prefix "$SCAN_INSTALL_PREFIX" --build-manifest "$BUILD_MANIFEST")"
[[ "$postflight_json" == "$preflight_json" ]] || {
  printf '%s\n' 'source/install provenance changed during benchmark' >&2
  exit 1
}
if [[ -e "$run_dir" || -L "$run_dir" ]]; then
  printf '%s\n' "run output appeared before atomic promotion" >&2
  exit 1
fi
failure_phase="promotion"
temporary_inode="$(stat -c '%d:%i' "$temporary_dir")"
mv -T -n -- "$temporary_dir" "$run_dir"
if [[ -e "$temporary_dir" || ! -d "$run_dir" || -L "$run_dir" \
    || "$(stat -c '%d:%i' "$run_dir")" != "$temporary_inode" ]]; then
  printf '%s\n' "atomic no-replace promotion failed or target was occupied" >&2
  exit 1
fi
temporary_dir=""
rmdir -- "$lock_dir"
lock_owned=0
trap - EXIT HUP INT TERM
printf '{"run_id":%d,"run_dir":"%s"}\n' "$run_id" "$run_dir"
if ((scan_status != 0 || bag_status != 0 || initial_path_status != 0 || collector_status != 0)); then
  exit 1
fi
