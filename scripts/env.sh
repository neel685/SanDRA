# Environment for building and running SanDRA (lane-less India fork).
#
#   source scripts/env.sh
#
# Source it (do not execute it) in every new shell before running tests,
# tools or experiments. It
#   - points the build at g++-10 (commonroad-reach-semantic and SPOT need it),
#   - adds the install prefix of the Spot LTL library ($SANDRA_PREFIX, default
#     ~/.local) to the compiler, linker and loader paths,
#   - sets COMMONROAD_REACH_SEMANTIC_ROOT (read by sandra/config.py),
#   - makes matplotlib and pygame headless (no plot windows, no X display),
#   - activates .venv if it exists and no other virtualenv is active.
#
# Override the locations before sourcing if you put things elsewhere:
#   export SANDRA_DEPS=/path/to/deps      # default: <repo>/../deps
#   export SANDRA_PREFIX=/path/to/prefix  # default: ~/.local

if [ -n "${BASH_SOURCE[0]:-}" ]; then
    _sandra_here="${BASH_SOURCE[0]}"
else
    _sandra_here="$0"   # zsh
fi
export SANDRA_ROOT="$(cd "$(dirname "$_sandra_here")/.." && pwd)"
unset _sandra_here

export SANDRA_DEPS="${SANDRA_DEPS:-$(dirname "$SANDRA_ROOT")/deps}"
export SANDRA_PREFIX="${SANDRA_PREFIX:-$HOME/.local}"

export PATH="$SANDRA_PREFIX/bin:$PATH"
export CPATH="$SANDRA_PREFIX/include${CPATH:+:$CPATH}"
export LIBRARY_PATH="$SANDRA_PREFIX/lib${LIBRARY_PATH:+:$LIBRARY_PATH}"
export LD_LIBRARY_PATH="$SANDRA_PREFIX/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

if [ -x /usr/bin/g++-10 ]; then
    export CXX=/usr/bin/g++-10
    export CC=/usr/bin/gcc-10
fi

export COMMONROAD_REACH_SEMANTIC_ROOT="$SANDRA_DEPS/commonroad-reach-semantic"

# headless: no plot windows (tests and tools only save figures) and no X
# display for highway-env's pygame renderer (a display change once killed a
# whole batch, see docs/india/DEVLOG.md)
export MPLBACKEND=Agg
export SDL_VIDEODRIVER=dummy

if [ -z "${VIRTUAL_ENV:-}" ] && [ -f "$SANDRA_ROOT/.venv/bin/activate" ]; then
    # shellcheck disable=SC1091
    . "$SANDRA_ROOT/.venv/bin/activate"
fi
