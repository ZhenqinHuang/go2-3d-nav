#!/usr/bin/env bash
set -euo pipefail

PINNED_PCT_COMMIT="35cd73fd82bcd51bc538429294af7646b2a09815"
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"

usage() {
  printf '%s\n' "Usage: $0 --pct-root DIR --pcd FILE --scene NAME [--ground-height H] --output-dir DIR --start X Y --goal X Y --start-layer N --goal-layer N --expected-status reachable|unreachable"
}

pct_root=""
pcd=""
scene=""
ground_height=""
ground_height_seen=0
output_dir=""
start_x=""
start_y=""
goal_x=""
goal_y=""
start_layer=""
goal_layer=""
expected_status=""

while (($#)); do
  case "$1" in
    --pct-root) pct_root="${2:-}"; shift 2 ;;
    --pcd) pcd="${2:-}"; shift 2 ;;
    --scene) scene="${2:-}"; shift 2 ;;
    --ground-height)
      if ((ground_height_seen)); then
        printf '%s\n' "--ground-height may be specified only once" >&2
        exit 2
      fi
      ground_height="${2:-}"
      ground_height_seen=1
      shift 2
      ;;
    --output-dir) output_dir="${2:-}"; shift 2 ;;
    --start) start_x="${2:-}"; start_y="${3:-}"; shift 3 ;;
    --goal) goal_x="${2:-}"; goal_y="${3:-}"; shift 3 ;;
    --start-layer) start_layer="${2:-}"; shift 2 ;;
    --goal-layer) goal_layer="${2:-}"; shift 2 ;;
    --expected-status) expected_status="${2:-}"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) printf 'Unknown argument: %s\n' "$1" >&2; usage >&2; exit 2 ;;
  esac
done

for required in pct_root pcd scene output_dir start_x start_y goal_x goal_y start_layer goal_layer expected_status; do
  if [[ -z "${!required}" ]]; then
    printf 'Missing required argument: %s\n' "$required" >&2
    usage >&2
    exit 2
  fi
done
if [[ "$expected_status" != "reachable" && "$expected_status" != "unreachable" ]]; then
  printf '%s\n' "--expected-status must be reachable or unreachable" >&2
  exit 2
fi

python3 - "$start_x" "$start_y" "$goal_x" "$goal_y" "$start_layer" "$goal_layer" <<'PY'
import math
import sys

values = [float(value) for value in sys.argv[1:5]]
layers = [int(value) for value in sys.argv[5:]]
if not all(math.isfinite(value) for value in values):
    raise SystemExit("start and goal coordinates must be finite")
if any(layer < 0 for layer in layers):
    raise SystemExit("layer indices must be nonnegative")
PY

if ((ground_height_seen)); then
  if ! python3 - "$ground_height" <<'PY'
import math
import sys

try:
    value = float(sys.argv[1])
except ValueError:
    raise SystemExit("ground height must be a finite float")
if not math.isfinite(value):
    raise SystemExit("ground height must be finite")
PY
  then
    exit 2
  fi
fi

pct_root="$(realpath -- "$pct_root")"
pcd="$(realpath -- "$pcd")"
output_dir="$(realpath -m -- "$output_dir")"
if [[ ! -d "$pct_root/.git" && ! -f "$pct_root/.git" ]]; then
  printf '%s\n' "--pct-root must be a Git checkout" >&2
  exit 2
fi
if [[ ! -f "$pcd" ]]; then
  printf '%s\n' "--pcd must be an existing file" >&2
  exit 2
fi
if [[ -e "$output_dir" ]]; then
  printf '%s\n' "--output-dir must be a new path" >&2
  exit 2
fi

staging_pattern='^/home/nvidia/Go2_Nav_ws_staging/3d-nav-feasibility-[^/]+/artifacts/3d_nav_feasibility/pct/.+$'
if [[ ! "$output_dir" =~ $staging_pattern ]]; then
  printf '%s\n' "Refusing output outside /home/nvidia/Go2_Nav_ws_staging/3d-nav-feasibility-*/artifacts/3d_nav_feasibility/pct/" >&2
  exit 2
fi
if [[ "$output_dir" == /home/nvidia/Go2_Nav_ws || "$output_dir" == /home/nvidia/Go2_Nav_ws/* ]]; then
  printf '%s\n' "Refusing output in active workspace" >&2
  exit 2
fi
pcd_dir="$(dirname -- "$pcd")"
if [[ "$output_dir" == "$pcd_dir"/* || "$output_dir" == "$pct_root"/* ]]; then
  printf '%s\n' "Refusing output in a source PCD or PCT checkout directory" >&2
  exit 2
fi

actual_commit="$(git -C "$pct_root" rev-parse HEAD)"
if [[ "$actual_commit" != "$PINNED_PCT_COMMIT" ]]; then
  printf 'PCT commit mismatch: expected %s, got %s\n' "$PINNED_PCT_COMMIT" "$actual_commit" >&2
  exit 2
fi
if [[ -n "$(git -C "$pct_root" status --porcelain --untracked-files=all)" ]]; then
  printf '%s\n' "Refusing dirty or untracked pinned PCT checkout" >&2
  exit 2
fi

output_parent="$(dirname -- "$output_dir")"
output_name="$(basename -- "$output_dir")"
if [[ ! -d "$output_parent" ]]; then
  printf '%s\n' "The staging pct parent directory must already exist" >&2
  exit 2
fi
temporary_prefix=".${output_name}.tmp."
capture_prefix=".${output_name}.capture."
temporary_dir="$(mktemp -d "$output_parent/${temporary_prefix}XXXXXX")"
chmod 700 -- "$temporary_dir"
capture_dir=""
private_capture_dir=""
stdout_capture=""
stderr_capture=""

cleanup_capture_directory() {
  local candidate="${1:-}"
  if [[ -z "$candidate" || -L "$candidate" ]]; then
    return
  fi
  local resolved_capture_directory
  resolved_capture_directory="$(realpath -m -- "$candidate")"
  if [[ -d "$resolved_capture_directory" ]] \
    && [[ "$(dirname -- "$resolved_capture_directory")" == "$output_parent" ]] \
    && [[ "$(basename -- "$resolved_capture_directory")" == "$capture_prefix"* ]]; then
    find "$resolved_capture_directory" -depth -delete 2>/dev/null || true
  fi
}

cleanup_temporary() {
  cleanup_capture_directory "$capture_dir"
  if [[ -z "${temporary_dir:-}" ]]; then
    return
  fi
  local resolved_temporary
  resolved_temporary="$(realpath -m -- "$temporary_dir")"
  if [[ -d "$resolved_temporary" ]] \
    && [[ "$(dirname -- "$resolved_temporary")" == "$output_parent" ]] \
    && [[ "$(basename -- "$resolved_temporary")" == "$temporary_prefix"* ]]; then
    find "$resolved_temporary" -depth -delete 2>/dev/null || true
  fi
}

cleanup_for_signal() {
  local exit_code="$1"
  cleanup_temporary
  temporary_dir=""
  capture_dir=""
  private_capture_dir=""
  stdout_capture=""
  stderr_capture=""
  trap - EXIT HUP INT TERM
  exit "$exit_code"
}

trap cleanup_temporary EXIT
trap 'cleanup_for_signal 129' HUP
trap 'cleanup_for_signal 130' INT
trap 'cleanup_for_signal 143' TERM

capture_dir="$(mktemp -d "$output_parent/${capture_prefix}XXXXXX")"
chmod 700 -- "$capture_dir"
stdout_capture="$capture_dir/stdout.log"
stderr_capture="$capture_dir/stderr.log"

validate_private_capture_evidence() {
  local resolved_temporary_directory
  local resolved_private_capture_directory
  [[ -d "$temporary_dir" && ! -L "$temporary_dir" ]] || return 1
  resolved_temporary_directory="$(realpath -e -- "$temporary_dir")"
  [[ "$(dirname -- "$resolved_temporary_directory")" == "$output_parent" ]] \
    && [[ "$(basename -- "$resolved_temporary_directory")" == "$temporary_prefix"* ]] \
    && [[ "$(stat -c '%a' -- "$resolved_temporary_directory")" == "700" ]] \
    && [[ -d "$private_capture_dir" && ! -L "$private_capture_dir" ]] \
    || return 1
  resolved_private_capture_directory="$(realpath -e -- "$private_capture_dir")"
  [[ "$(dirname -- "$resolved_private_capture_directory")" == "$resolved_temporary_directory" ]] \
    && [[ "$(basename -- "$resolved_private_capture_directory")" == ".capture" ]] \
    && [[ "$(stat -c '%a' -- "$resolved_private_capture_directory")" == "700" ]] \
    && [[ -f "$stdout_capture" && ! -L "$stdout_capture" ]] \
    && [[ -f "$stderr_capture" && ! -L "$stderr_capture" ]] \
    && [[ "$(dirname -- "$(realpath -e -- "$stdout_capture")")" == "$resolved_private_capture_directory" ]] \
    && [[ "$(dirname -- "$(realpath -e -- "$stderr_capture")")" == "$resolved_private_capture_directory" ]] \
    && [[ "$(basename -- "$stdout_capture")" == "stdout.log" ]] \
    && [[ "$(basename -- "$stderr_capture")" == "stderr.log" ]]
}

pcd_sha_before="$(sha256sum -- "$pcd" | awk '{print $1}')"

driver_args=(
  --pct-root "$pct_root"
  --pcd "$pcd"
  --scene "$scene"
  --output-dir "$temporary_dir"
  --start "$start_x" "$start_y"
  --goal "$goal_x" "$goal_y"
  --start-layer "$start_layer"
  --goal-layer "$goal_layer"
)
if ((ground_height_seen)); then
  driver_args+=(--ground-height "$ground_height")
fi
driver_args+=(--expected-status "$expected_status")
controlled_ld_library_path="$pct_root/planner/lib:$pct_root/planner/lib/3rdparty/gtsam-4.1.1/install/lib"

set +e
LD_LIBRARY_PATH="$controlled_ld_library_path" PYTHONDONTWRITEBYTECODE=1 \
  python3 "$SCRIPT_DIR/pct_offline_driver.py" "${driver_args[@]}" \
  >"$stdout_capture" 2>"$stderr_capture"
driver_status=$?
set -e
private_capture_dir="$temporary_dir/.capture"
if [[ -e "$private_capture_dir" || -L "$private_capture_dir" ]]; then
  printf '%s\n' "Private capture target already exists" >&2
  exit 1
fi
mv -T -- "$capture_dir" "$private_capture_dir"
capture_dir=""
stdout_capture="$private_capture_dir/stdout.log"
stderr_capture="$private_capture_dir/stderr.log"
if ! validate_private_capture_evidence; then
  printf '%s\n' "Capture directory or log evidence failed validation" >&2
  exit 1
fi
mv -T -- "$stdout_capture" "$temporary_dir/stdout.log"
stdout_capture=""
mv -T -- "$stderr_capture" "$temporary_dir/stderr.log"
stderr_capture=""
rmdir -- "$private_capture_dir"
private_capture_dir=""
pcd_sha_after="$(sha256sum -- "$pcd" | awk '{print $1}')"
if [[ "$pcd_sha_before" != "$pcd_sha_after" ]]; then
  printf '%s\n' "Source PCD mutation detected" | tee -a "$temporary_dir/stderr.log" >&2
  driver_status=1
fi
git -C "$pct_root" status --porcelain --untracked-files=all >"$temporary_dir/pct_git_status_after.txt"
if [[ -s "$temporary_dir/pct_git_status_after.txt" ]]; then
  printf '%s\n' "Pinned PCT checkout mutation detected" | tee -a "$temporary_dir/stderr.log" >&2
  driver_status=1
fi

validation_status=1
if ((driver_status == 0)) && [[ -f "$temporary_dir/result.json" ]]; then
  set +e
  python3 "$SCRIPT_DIR/validate_pct_route.py" \
    --result "$temporary_dir/result.json" \
    --expected-status "$expected_status" >"$temporary_dir/validation.json"
  validation_status=$?
  set -e
fi

mv -- "$temporary_dir" "$output_dir"
temporary_dir=""
capture_dir=""
private_capture_dir=""
stdout_capture=""
stderr_capture=""
trap - EXIT HUP INT TERM
printf '{"output_dir":"%s","driver_exit_code":%d,"validation_exit_code":%d}\n' \
  "$output_dir" "$driver_status" "$validation_status"
if ((driver_status != 0 || validation_status != 0)); then
  exit 1
fi
