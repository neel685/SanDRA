#!/usr/bin/env bash
# Phase 6: strip labels of the recorded ego trajectories and their verification.
#
# Reproduces the numbers in docs/india/RESULTS.md, section "Phase 6 — describer and labeler".
# Run from anywhere; needs the full setup (docs/india/SETUP.md); about 10 min.
# Outputs go to outputs/ (git-ignored); the committed tables/figures in
# docs/india/ are overwritten where noted.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
# shellcheck disable=SC1091
source scripts/env.sh

mkdir -p outputs/phase6
python tools/label_eval.py --csv outputs/phase6/label_eval.csv --table docs/india/tables/phase6_labels.md
