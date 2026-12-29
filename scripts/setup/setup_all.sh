#!/usr/bin/env bash
# One-shot setup of everything except the datasets.
#
#   scripts/setup/setup_all.sh            # steps 0-5 (asks for sudo in step 0)
#   SKIP_SYSTEM=1 scripts/setup/setup_all.sh   # packages already installed
#   WITH_CRMONITOR=1 scripts/setup/setup_all.sh # also the optional step 6
#   WITH_SUMO=1 scripts/setup/setup_all.sh      # also the optional step 7
#
# Total time: about 30-60 minutes, most of it compiling C++.
# Afterwards: source scripts/env.sh && python scripts/check_setup.py
# Datasets: see data/README.md (they are never committed).
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

[ "${SKIP_SYSTEM:-0}" = 1 ] || "$HERE/00_system_packages.sh"
"$HERE/01_python_env.sh"
"$HERE/02_spot_ltl.sh"
"$HERE/03_reach_semantic.sh"
"$HERE/04_spot_sonia.sh"
"$HERE/05_ollama.sh" || echo "Ollama step skipped/failed: LLM runs need it (or OPENAI_API_KEY)."
[ "${WITH_CRMONITOR:-0}" = 1 ] && "$HERE/06_crmonitor_optional.sh"
[ "${WITH_SUMO:-0}" = 1 ] && "$HERE/07_sumo_optional.sh"

ROOT="$(cd "$HERE/../.." && pwd)"
# shellcheck disable=SC1091
source "$ROOT/scripts/env.sh"
python "$ROOT/scripts/check_setup.py"
