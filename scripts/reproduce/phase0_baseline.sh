#!/usr/bin/env bash
# Phase 0: original SanDRA on highway-env setting 1 (4 lanes, density 2.0), qwen3:8b.
#
# Reproduces the numbers in docs/india/RESULTS.md, section "Phase 0 — baseline reproduction".
# Run from anywhere; needs the full setup (docs/india/SETUP.md) and Ollama with qwen3:8b; about 4 h on one 8 GB GPU.
# Outputs go to outputs/ (git-ignored); the committed tables/figures in
# docs/india/ are overwritten where noted.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
# shellcheck disable=SC1091
source scripts/env.sh

# Phase 0 acceptance 2: one decision on the paper's case study, both predictions
python tools/run_commonroad.py --ollama qwen3:8b --no-think --timeout 90
python tools/run_commonroad.py --ollama qwen3:8b --no-think --timeout 90 --sonia

# 10 seeds x {most-likely, set-based} x {rules off, on} = 40 closed-loop runs
python tools/run_highenv_batch.py --ollama qwen3:8b --no-think --timeout 90 \
    --settings 4:2.0 --rules off both --out outputs/highenv

# Table IV metrics (R_G1-R_G3 need the optional crmonitor, 06_crmonitor_optional.sh)
PYTHONPATH="$SANDRA_DEPS/crmonitor-site" python tools/analyze_highenv.py \
    --base outputs/highenv --model qwen3:8b \
    --csv docs/india/tables/phase0_setting1_runs.csv \
    --summary docs/india/tables/phase0_setting1_summary.md
