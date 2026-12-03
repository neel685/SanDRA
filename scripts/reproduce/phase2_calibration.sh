#!/usr/bin/env bash
# Phase 2: per-class motion limits and SPOT coverage test.
#
# Reproduces the numbers in docs/india/RESULTS.md, section "Phase 2 — per-class limits and SPOT coverage".
# Run from anywhere; needs the full setup (docs/india/SETUP.md) and the Phase 1 scenarios; about 15 min.
# Outputs go to outputs/ (git-ignored); the committed tables/figures in
# docs/india/ are overwritten where noted.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
# shellcheck disable=SC1091
source scripts/env.sh

python tools/calibrate_limits.py --table docs/india/tables/phase2_calibration.md \
    --site-csv docs/india/tables/phase2_calibration_sites.csv    # -> data/calibration/limits.json
mkdir -p outputs/coverage
python tools/coverage_test.py --per-site 20 --csv outputs/coverage/strips_p99.csv \
    --table docs/india/tables/phase2_coverage.md
for L in 95 99.5; do
    python tools/coverage_test.py --per-site 20 --level $L --configs per_type per_type_free \
        --csv outputs/coverage/strips_p$L.csv --table docs/india/tables/phase2_coverage_p$L.md
done
python tools/coverage_test.py --per-site 20 --map lanes --configs default per_type_free \
    --csv outputs/coverage/lanes_p99.csv --table docs/india/tables/phase2_coverage_lanes.md
python tools/plot_coverage.py --csv outputs/coverage/strips_p99.csv --out docs/india/figures/phase2_coverage.png
