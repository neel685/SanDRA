#!/usr/bin/env bash
# Step 2: Spot 2.11.6, the LTL/automata library that commonroad-reach-semantic
# uses to turn LTLf formulas into automata. Built from source into
# $SANDRA_PREFIX (default ~/.local); its Python bindings are made visible to
# .venv through a .pth file. Takes about 10-20 minutes.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
# shellcheck disable=SC1091
source "$ROOT/scripts/env.sh"

VERSION=2.11.6
JOBS="${JOBS:-4}"
mkdir -p "$SANDRA_DEPS"
cd "$SANDRA_DEPS"

PYBIN="$("$ROOT/.venv/bin/python" -c 'import sys; print(sys._base_executable)')"

if [ ! -d "spot-$VERSION" ]; then
    wget -q "https://www.lrde.epita.fr/dload/spot/spot-$VERSION.tar.gz"
    tar -xzf "spot-$VERSION.tar.gz"
fi
cd "spot-$VERSION"
./configure --prefix="$SANDRA_PREFIX" PYTHON="$PYBIN" > ../spot_configure.log 2>&1
make -j"$JOBS" > ../spot_make.log 2>&1
make install > ../spot_install.log 2>&1

SITE="$("$ROOT/.venv/bin/python" -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])')"
PYVER="$("$ROOT/.venv/bin/python" -c 'import sys; print(f"python{sys.version_info[0]}.{sys.version_info[1]}")')"
echo "$SANDRA_PREFIX/lib/$PYVER/site-packages" > "$SITE/spot_ltl.pth"

"$ROOT/.venv/bin/python" -c "import spot; print('spot', spot.version())"
echo "Spot installed. Next: scripts/setup/03_reach_semantic.sh"
