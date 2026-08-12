#!/usr/bin/env bash
set -euo pipefail
umask 077

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
DEFAULT_ROOT="$(cd -- "$SCRIPT_DIR/../.." && pwd -P)"
SOURCE_ROOT="$DEFAULT_ROOT"
OUTPUT_DIR=""
NAME=""
while (($#)); do
  case "$1" in
    --source-root) SOURCE_ROOT="${2:-}"; shift 2 ;;
    --output-dir) OUTPUT_DIR="${2:-}"; shift 2 ;;
    --name) NAME="${2:-}"; shift 2 ;;
    *) printf 'Unknown argument: %s\n' "$1" >&2; exit 2 ;;
  esac
done
[[ -n "$OUTPUT_DIR" ]] || { printf '%s\n' '--output-dir is required' >&2; exit 2; }
[[ ! -L "$SOURCE_ROOT" && ! -L "$OUTPUT_DIR" ]] || {
  printf '%s\n' 'source/output symlink refused' >&2
  exit 2
}
SOURCE_ROOT="$(realpath -e -- "$SOURCE_ROOT")"
OUTPUT_DIR="$(realpath -e -- "$OUTPUT_DIR")"
[[ ! -L "$SOURCE_ROOT" && ! -L "$OUTPUT_DIR" \
    && "$(git -C "$SOURCE_ROOT" rev-parse --is-inside-work-tree)" == "true" ]] || {
  printf '%s\n' 'source must be a Git worktree and output must be a real directory' >&2
  exit 2
}
workspace_commit="$(git -C "$SOURCE_ROOT" rev-parse HEAD)"
[[ -z "$(git -C "$SOURCE_ROOT" status --porcelain --untracked-files=all \
  -- . ':(exclude)src/vendor/**')" ]] || {
  printf '%s\n' 'source worktree must be completely clean' >&2
  exit 1
}
if [[ -z "$NAME" ]]; then NAME="3d-nav-feasibility-${workspace_commit:0:12}"; fi
[[ "$NAME" =~ ^3d-nav-feasibility-[A-Za-z0-9._-]+$ ]] || {
  printf '%s\n' 'invalid export name' >&2
  exit 2
}

declare -A pins=(
  [kiss_matcher]=669fe866b1c612daa3702292571c25dc1bc61c86
  [small_gicp]=8a2d3734f699c042db74ae61d295b0b928163526
  [scan_planner]=103bce48bd9de783511d20e286c5e6299b79e47a
)
for dependency in kiss_matcher small_gicp scan_planner; do
  repo="$SOURCE_ROOT/src/vendor/$dependency"
  [[ ! -L "$repo" && "$(git -C "$repo" rev-parse --is-inside-work-tree)" == "true" ]] || {
    printf 'missing vendor Git checkout: %s\n' "$repo" >&2
    exit 1
  }
  [[ "$(git -C "$repo" rev-parse HEAD)" == "${pins[$dependency]}" ]] || {
    printf 'wrong vendor commit: %s\n' "$dependency" >&2
    exit 1
  }
  [[ -z "$(git -C "$repo" status --porcelain --untracked-files=all)" ]] || {
    printf 'vendor checkout is dirty: %s\n' "$dependency" >&2
    exit 1
  }
done

bundle="$OUTPUT_DIR/$NAME.bundle"
[[ ! -e "$bundle" && ! -L "$bundle" ]] || {
  printf '%s\n' 'export bundle must be new' >&2
  exit 1
}
temporary="$(mktemp -d "$OUTPUT_DIR/.${NAME}.bundle.XXXXXX")"
chmod 700 -- "$temporary"
archive="$temporary/$NAME.tar"
sidecar="$temporary/source-provenance.json"
recorded_archive="$bundle/$NAME.tar"
cleanup() {
  if [[ -n "${temporary:-}" && -d "$temporary" && ! -L "$temporary" \
      && "$(dirname -- "$(realpath -e -- "$temporary")")" == "$OUTPUT_DIR" \
      && "$(basename -- "$temporary")" == ".${NAME}.bundle."* ]]; then
    find "$temporary" -depth -delete
  fi
}
trap cleanup EXIT
trap 'exit 129' HUP
trap 'exit 130' INT
trap 'exit 143' TERM

git -C "$SOURCE_ROOT" archive --format=tar --prefix="$NAME/" \
  --output="$archive" "$workspace_commit"
for dependency in kiss_matcher small_gicp scan_planner; do
  git -C "$SOURCE_ROOT/src/vendor/$dependency" archive --format=tar \
    --prefix="$NAME/src/vendor/$dependency/" \
    --output="$temporary/$dependency.tar" "${pins[$dependency]}"
  tar --concatenate --file="$archive" "$temporary/$dependency.tar"
  rm -- "$temporary/$dependency.tar"
done
python3 "$SCRIPT_DIR/feasibility_provenance.py" source \
  --source-root "$SOURCE_ROOT" --archive "$archive" --archive-prefix "$NAME" \
  --recorded-archive "$recorded_archive" \
  --workspace-commit "$workspace_commit" \
  --dependency "kiss_matcher=${pins[kiss_matcher]}" \
  --dependency "small_gicp=${pins[small_gicp]}" \
  --dependency "scan_planner=${pins[scan_planner]}" \
  --output "$sidecar"
temporary_inode="$(stat -c '%d:%i' "$temporary")"
mv -T --no-clobber "$temporary" "$bundle"
if [[ -e "$temporary" || ! -d "$bundle" || -L "$bundle" \
    || "$(stat -c '%d:%i' "$bundle")" != "$temporary_inode" ]]; then
  printf 'atomic bundle promotion failed; evidence preserved at %s\n' "$temporary" >&2
  trap - EXIT HUP INT TERM
  exit 1
fi
temporary=""
trap - EXIT HUP INT TERM
printf '{"bundle":"%s","archive":"%s","source_provenance":"%s"}\n' \
  "$bundle" "$recorded_archive" "$bundle/source-provenance.json"
