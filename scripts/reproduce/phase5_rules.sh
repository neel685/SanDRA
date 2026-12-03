#!/usr/bin/env bash
# Phase 5: lateral clearance calibration, Indian rules, follower responsibility, rule priority.
#
# Reproduces the numbers in docs/india/RESULTS.md, section "Phase 5 — Indian rules, follower responsibility, rule priority" and "Phase 4/5 corrections".
# Run from anywhere; needs the full setup (docs/india/SETUP.md); about 1 h.
# Outputs go to outputs/ (git-ignored); the committed tables/figures in
# docs/india/ are overwritten where noted.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
# shellcheck disable=SC1091
source scripts/env.sh

python tools/calibrate_clearance.py --table docs/india/tables/phase5_clearance.md   # -> limits.json "clearance"
mkdir -p outputs/phase5
python tools/rules_eval.py --per-site 10 --csv outputs/phase5/rules_eval_decel.csv \
    --table docs/india/tables/phase5_rules_eval.md
python tools/rules_eval.py --per-site 10 --strict-speed --csv outputs/phase5/rules_eval_strict.csv \
    --table docs/india/tables/phase5_rules_eval_strict.md
