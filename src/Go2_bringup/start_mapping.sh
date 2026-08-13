#!/usr/bin/env bash
set -Eeuo pipefail

cat >&2 <<'EOF'
[mapping] refused: production mapping is owned by the authenticated Web console.
[mapping] Open the Web console and use “开始建图” so one process owner can stop
[mapping] FAST-LIO, generate the PCT Tomogram, validate it and activate it atomically.
EOF
exit 2
