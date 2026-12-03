#!/usr/bin/env bash
# Step 1: Python virtual environment with the exact package versions used for
# every result of the fork (requirements/lock.txt).
#
#   scripts/setup/01_python_env.sh
#
# Environment variables:
#   PYTHON          interpreter to create the venv with (default: python3.10)
#   PIP_INDEX_URL   a PyPI mirror, if pypi.org is slow from your network
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"

PY="${PYTHON:-python3.10}"
if ! command -v "$PY" >/dev/null; then
    echo "$PY not found. SanDRA needs Python 3.10 or 3.11 (pyproject.toml)." >&2
    exit 1
fi

if [ ! -d .venv ]; then
    "$PY" -m venv .venv
fi
.venv/bin/python -m pip install --upgrade pip
.venv/bin/pip install -r requirements/lock.txt

# Make the repository importable as `sandra` from tools/, experiments/ and test/
SITE="$(.venv/bin/python -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])')"
echo "$ROOT" > "$SITE/sandra_repo.pth"

.venv/bin/pip check || echo "(pip check reports conflicts; see requirements/lock.txt notes)"
echo "Python environment ready in $ROOT/.venv. Next: scripts/setup/02_spot_ltl.sh"
