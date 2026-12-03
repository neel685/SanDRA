#!/usr/bin/env bash
# Step 6 (OPTIONAL): CommonRoad rule monitor (crmonitor, package
# commonroad-stl-monitor 2025.1.1), used only by tools/analyze_highenv.py to
# compute R_G1-R_G3 compliance of the Phase 0 highway-env runs.
#
# It cannot go into .venv (it needs commonroad-drivability-checker>=2025.1;
# the pinned version is 2024.2), so it is installed without dependencies into
# $SANDRA_DEPS/crmonitor-site and used through PYTHONPATH:
#
#   PYTHONPATH=$SANDRA_DEPS/crmonitor-site python tools/analyze_highenv.py ...
#
# Downloads CPU-only torch (~200 MB).
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
# shellcheck disable=SC1091
source "$ROOT/scripts/env.sh"
T="$SANDRA_DEPS/crmonitor-site"
mkdir -p "$T"
PIP="$ROOT/.venv/bin/pip"

"$PIP" install --no-deps --target "$T" --index-url https://download.pytorch.org/whl/cpu "torch==2.7.1"
grep -vE '^(#|torch==|$)' "$ROOT/requirements/crmonitor-optional.txt" | \
    xargs "$PIP" install --no-deps --target "$T"

PYTHONPATH="$T" "$ROOT/.venv/bin/python" -c \
    "from crmonitor.evaluation.evaluation import OfflineRuleEvaluator; print('crmonitor OK')"
