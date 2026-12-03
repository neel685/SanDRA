#!/usr/bin/env bash
# Phase 3: per-type set-based prediction in the verifier, with ablations.
#
# Reproduces the numbers in docs/india/RESULTS.md, section "Phase 3 — per-type SPOT in the verifier".
# Run from anywhere; needs the full setup (docs/india/SETUP.md); about 1 h.
# Outputs go to outputs/ (git-ignored); the committed tables/figures in
# docs/india/ are overwritten where noted.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
# shellcheck disable=SC1091
source scripts/env.sh

mkdir -p outputs/phase3
python tools/setbased_eval.py --per-site 10 --csv outputs/phase3/setbased.csv \
    --table docs/india/tables/phase3_setbased.md
python tools/setbased_eval.py --per-site 10 --configs lanes_per_type \
    --csv outputs/phase3/setbased_lanes_per_type.csv --table docs/india/tables/phase3_setbased_lanes_per_type.md
python tools/setbased_eval.py --per-site 10 --configs lanes_per_type strips_per_type --safe-distance --entry-zone 0 \
    --csv outputs/phase3/setbased_m3_nozone.csv --table docs/india/tables/phase3_setbased_ablation_m3_nozone.md
python tools/setbased_eval.py --per-site 10 --configs strips_per_type --safe-distance \
    --csv outputs/phase3/setbased_m3_zone.csv --table docs/india/tables/phase3_setbased_ablation_m3_zone.md
python tools/setbased_eval.py --per-site 10 --configs strips_per_type --entry-zone 0 \
    --csv outputs/phase3/setbased_nom3_nozone.csv --table docs/india/tables/phase3_setbased_ablation_nozone.md
