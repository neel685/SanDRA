#!/usr/bin/env bash
# Level 3 pilot: reactive SUMO traffic on DEL4, E0 and E5, 3 ego vehicles, qwen3:8b.
#
# Reproduces docs/india/RESULTS.md, section "Level 3 pilot: reactive traffic (SUMO)".
# Needs the full setup, step 7 (scripts/setup/07_sumo_optional.sh), Ollama and the Phase 1
# scenarios. reach-semantic can abort a run ("Buffering polygon failed"): such runs are
# listed with an error in runs.jsonl.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
# shellcheck disable=SC1091
source scripts/env.sh

# driver parameters (calibration split) and their check (held-out part)
python tools/sumo_realism.py tune --configs 160 --workers 16
python tools/sumo_realism.py check --scenarios 60

python tools/closed_loop_eval.py --traffic sumo --sites DEL4 --experiments E0 E5 --workers 4
for f in results/level3_sumo/traffic/E0_*.jsonl; do
    g="${f/E0_/E5_}"
    name="$(basename "${f%_r0.jsonl}" | cut -c4-)"
    python tools/render_run.py "$f" "$g" --out "outputs/level3/$name.mp4"
    python tools/render_run.py "$f" "$g" --slowdown 3 --between 8 --out "outputs/level3/${name}_slow.mp4"
    python tools/render_run.py "$f" "$g" --between 2 --out "outputs/level3/$name.gif"
done
