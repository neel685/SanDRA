#!/usr/bin/env bash
# Step 3: commonroad-reach-semantic (branch feature/sandra), the semantic
# reachability analysis that verifies SanDRA's actions. C++ with Python
# bindings; built with g++-10 into .venv. Takes 10-30 minutes.
#
# Pinned to the commit every result was produced with. Override with
# REACH_COMMIT=<sha> (or REACH_COMMIT=branch for the branch head).
#
# Build notes (see docs/india/DEVLOG.md, Phase 0):
# - the build needs cmake>=3.24; with pip's CMake 4 the bundled third-party
#   CMake files need CMAKE_POLICY_VERSION_MINIMUM=3.5;
# - 20 parallel jobs ran out of memory (cc1plus killed): JOBS=4 works with
#   12 GB of RAM.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
# shellcheck disable=SC1091
source "$ROOT/scripts/env.sh"

REPO=https://github.com/CommonRoad/commonroad-reach-semantic.git
BRANCH=feature/sandra
COMMIT="${REACH_COMMIT:-090314862db45c6b63c713e4f903e1bd6f175b12}"
JOBS="${JOBS:-4}"

mkdir -p "$SANDRA_DEPS"
cd "$SANDRA_DEPS"
if [ ! -d commonroad-reach-semantic ]; then
    git clone --branch "$BRANCH" "$REPO" commonroad-reach-semantic
fi
cd commonroad-reach-semantic
if [ "$COMMIT" != "branch" ]; then
    git fetch --depth 1 origin "$COMMIT" 2>/dev/null || git fetch origin
    git checkout -q "$COMMIT"
fi

export CMAKE_POLICY_VERSION_MINIMUM=3.5
export CMAKE_BUILD_PARALLEL_LEVEL="$JOBS"
"$ROOT/.venv/bin/pip" install -v --no-build-isolation --no-deps . > ../reach_build.log 2>&1 || {
    echo "Build failed; see $SANDRA_DEPS/reach_build.log" >&2; exit 1; }

"$ROOT/.venv/bin/python" -c "import commonroad_reach_semantic; print('commonroad-reach-semantic OK')"
echo "Next: scripts/setup/04_spot_sonia.sh"
