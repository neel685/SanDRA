#!/usr/bin/env bash
# Phase 1: convert the IIT Delhi data to CommonRoad scenarios and run the feasibility gate.
#
# Reproduces the numbers in docs/india/RESULTS.md, section "Phase 1 — IIT Delhi converter and feasibility gate".
# Run from anywhere; needs the full setup (docs/india/SETUP.md) and the raw data in data/raw/iitd (data/README.md); about 15 min.
# Outputs go to outputs/ (git-ignored); the committed tables/figures in
# docs/india/ are overwritten where noted.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
# shellcheck disable=SC1091
source scripts/env.sh

# closed-loop scenario set: dt = 0.2 s, 45 steps, 1 m strips + lane map, every 10 s
for s in DEL2 DEL3 DEL4 DEL5 NDA1 NDA2; do
    python tools/convert_iitd.py --site "$s"
done
python tools/plot_iitd_sites.py --out docs/india/figures/phase1_sites_raw.png

# feasibility gate: original SanDRA verifier on two DEL2 strip scenarios
for id in IND_DEL2-1_3025_T-6001 IND_DEL2-1_13179_T-27001; do
    python tools/feasibility_india.py --scenario "data/scenarios/india/DEL2/dt0.2/strips-1/$id.xml" \
        --json "docs/india/tables/phase1_feasibility_$id.json" \
        --figure "docs/india/figures/phase1_feasibility_$id.png"
done
