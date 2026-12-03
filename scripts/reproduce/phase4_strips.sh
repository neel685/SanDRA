#!/usr/bin/env bash
# Phase 4: strip actions vs lane actions, strip-width sweep, cost of strip containment.
#
# Reproduces the numbers in docs/india/RESULTS.md, section "Phase 4 — strip actions (C1)" and "Phase 4/5 corrections".
# Run from anywhere; needs the full setup (docs/india/SETUP.md); 0.7 m strips take ~1 h to convert and several hours to evaluate.
# Outputs go to outputs/ (git-ignored); the committed tables/figures in
# docs/india/ are overwritten where noted.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
# shellcheck disable=SC1091
source scripts/env.sh

mkdir -p outputs/phase4
python tools/strip_eval.py --per-site 10 --csv outputs/phase4/strip_eval_1.csv \
    --table docs/india/tables/phase4_strip_eval.md
for w in 0.7 1.5; do
    for s in DEL2 DEL3 DEL4 DEL5 NDA1 NDA2; do
        python tools/convert_iitd.py --site "$s" --maps strips --strip-width $w
    done
    python tools/strip_eval.py --per-site 10 --maps strips --strip-width $w \
        --csv outputs/phase4/strip_eval_$w.csv --table docs/india/tables/phase4_strip_eval_width_$w.md
done
python tools/containment_cost.py --per-site 1 --strip-width 1 0.7
