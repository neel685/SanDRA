#!/usr/bin/env bash
# Step 7 (OPTIONAL): Eclipse SUMO 1.24.0 for the reactive closed loop (Level 3,
# tools/closed_loop_eval.py --traffic sumo). Installed into .venv from PyPI; it
# changes no pinned package and needs no sudo.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
# shellcheck disable=SC1091
source "$ROOT/scripts/env.sh"
"$ROOT/.venv/bin/pip" install -r "$ROOT/requirements/sumo-optional.txt"
"$ROOT/.venv/bin/sumo" --version | head -1
