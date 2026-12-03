#!/usr/bin/env bash
# Step 4: SPOT ("sonia" branch of CommonRoad's set-based prediction tool),
# used for set-based prediction (use_sonia = True). Python package
# commonroad_spot plus the C++ module sonia; built with g++-10 into .venv.
#
# Pinned to the commit every result was produced with. Override with
# SONIA_COMMIT=<sha> (or SONIA_COMMIT=branch for the master head).
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
# shellcheck disable=SC1091
source "$ROOT/scripts/env.sh"

REPO=https://github.com/CommonRoad/spot-sonia.git
COMMIT="${SONIA_COMMIT:-1e20d8a3e48e524e1313daef0ead06ae4c1996ea}"
JOBS="${JOBS:-6}"

mkdir -p "$SANDRA_DEPS"
cd "$SANDRA_DEPS"
if [ ! -d spot-sonia ]; then
    git clone "$REPO" spot-sonia
fi
cd spot-sonia
if [ "$COMMIT" != "branch" ]; then
    git fetch --depth 1 origin "$COMMIT" 2>/dev/null || git fetch origin
    git checkout -q "$COMMIT"
fi

export CMAKE_POLICY_VERSION_MINIMUM=3.5
export BUILD_JOBS="$JOBS"
"$ROOT/.venv/bin/pip" install -v --no-build-isolation --no-deps . > ../sonia_build.log 2>&1 || {
    echo "Build failed; see $SANDRA_DEPS/sonia_build.log" >&2; exit 1; }

"$ROOT/.venv/bin/python" -c "from commonroad_spot.spot_interface import SPOTInterface; print('SPOT OK')"
echo "Next: scripts/setup/05_ollama.sh (local LLM) and scripts/check_setup.py"
