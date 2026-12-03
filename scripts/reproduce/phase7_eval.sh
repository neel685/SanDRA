#!/usr/bin/env bash
# Phase 7: open-loop (Level 1) and non-reactive closed-loop (Level 2) evaluation with qwen3:8b.
#
# Reproduces the numbers in docs/india/RESULTS.md, section "Phase 7 — evaluation".
# Run from anywhere; needs the full setup (docs/india/SETUP.md) and Ollama; about 10-12 h on one 8 GB GPU with 12 GB RAM.
# Outputs go to outputs/ (git-ignored); the committed tables/figures in
# docs/india/ are overwritten where noted.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
# shellcheck disable=SC1091
source scripts/env.sh

# open-loop scenario set: the held-out part of each recording (after the
# calibration split), dt = 0.04 s, 25 steps, both maps
declare -A T=([DEL2]=2652.7 [DEL3]=2652.7 [DEL4]=2808.2 [DEL5]=2808.1 [NDA1]=1736.0 [NDA2]=1736.0)
for s in DEL2 DEL3 DEL4 DEL5 NDA1 NDA2; do
    python tools/convert_iitd.py --site "$s" --dt 0.04 --steps 25 --goal-step 25 \
        --maps strips lanes --start "${T[$s]}" --stride 10
done

# Level 1: three resumable stages (prompts+labels, LLM, verification)
O=results/phase7_open_loop
python tools/open_loop_eval.py prepare --out $O --per-site 50
python tools/open_loop_eval.py llm --out $O --workers 2
python tools/open_loop_eval.py verify --out $O --workers 4
python experiments/india_open_loop_analysis.py $O/open_loop.csv \
    --table docs/india/tables/phase7_open_loop.md --figures docs/india/figures

# Level 2: E0, E3, E5, B1, B2 in S1-S3 (15 runs each), E4 in S3 (5 runs)
C=results/phase7_closed_loop
python tools/closed_loop_eval.py --out $C --experiments E0 E3 E5 B1 B2 --workers 2
python tools/closed_loop_eval.py --out $C --experiments E4 --settings S3 --workers 1
python experiments/india_closed_loop_analysis.py $C \
    --table docs/india/tables/phase7_closed_loop.md --figures docs/india/figures

python tools/plot_reach_example.py \
    --scenario data/scenarios/india/DEL4/dt0.2/strips-1/IND_DEL4-1_5314_T-36008.xml \
    --out docs/india/figures/phase7_reach_example.png
