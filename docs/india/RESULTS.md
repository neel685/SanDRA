# Results

## Phase 0: baseline reproduction (highway-env, setting 1)

Reproduction of Table IV, setting 1 (4 lanes, vehicle density 2.0) of the
SanDRA paper with the original code path, using a local model instead of
GPT-4o.

#### Setup

| | Paper (Table IV) | This reproduction |
|---|---|---|
| LLM | GPT-4o | `qwen3:8b` (Ollama, Q4_K_M, reasoning off via `ollama_think=False`) |
| Seeds | 5838, 2421, 7294, 9650, 4176, 6382, 8765, 1348, 4213, 2572 | same |
| Runs per seed and configuration | several (the 83.3 % success rate implies ≥ 3) | 1 |
| Episode | 30 s, 5 Hz decisions, k = 3 | same |
| Most-likely prediction | constant velocity, h = 15 | same |
| Set-based prediction | SPOT, h = 8 | same |
| "rules" rows | rules in prompt and in reachability | same (`use_rules_in_prompt = use_rules_in_reach = True`) |
| Rule monitor | crmonitor (version not stated) | `commonroad-stl-monitor` 2025.1.1 |

All 40 runs (10 seeds × 2 predictions × rules off/on) finished without
errors. Batch: `tools/run_highenv_batch.py`; metrics:
`tools/analyze_highenv.py`. Per-run values are in
[`tables/phase0_setting1_runs.csv`](tables/phase0_setting1_runs.csv).

Closed-loop results (step metrics are steps per run out of 30; this
reproduction gives mean ± std over the 10 seeds; distance is over finished
runs)

| Method | Source | Success | Coll.-free steps | R_G1 | R_G2 | R_G3 | Success steps | Distance | Fail-safe |
|---|---|---|---|---|---|---|---|---|---|
| Most-likely, no rules | paper | 83.3 % | 28.5 | 23.3 | 21.7 | 28.5 | 15.3 | 114.4 m | 6.5 % |
| | ours | 90.0 % | 27.9 ± 6.3 | 23.5 ± 6.3 | 20.4 ± 5.6 | 27.9 ± 6.3 | 16.0 ± 5.5 | 86.4 ± 14.6 m | 10.7 % |
| Most-likely, rules | paper | 100.0 % | 30.0 | 28.5 | 26.8 | 30.0 | 20.0 | 84.4 m | 25.2 % |
| | ours | 100.0 % | 30.0 ± 0.0 | 28.7 ± 1.2 | 25.4 ± 2.6 | 30.0 ± 0.0 | 24.1 ± 2.4 | 69.0 ± 14.4 m | 21.6 % |
| Set-based, no rules | paper | 100.0 % | 30.0 | 25.0 | 16.2 | 30.0 | 16.5 | 113.6 m | 3.8 % |
| | ours | 100.0 % | 30.0 ± 0.0 | 26.7 ± 3.4 | 21.5 ± 2.2 | 30.0 ± 0.0 | 18.2 ± 3.4 | 92.5 ± 22.0 m | 9.0 % |
| Set-based, rules | paper | 100.0 % | 30.0 | 28.4 | 25.3 | 30.0 | 20.8 | 85.6 m | 25.9 % |
| | ours | 100.0 % | 30.0 ± 0.0 | 29.0 ± 1.1 | 25.0 ± 2.5 | 30.0 ± 0.0 | 24.0 ± 2.7 | 73.3 ± 17.7 m | 21.3 % |
| DiLu (memory disabled) | paper, cited | 93.3 % | 27.7 | 15.7 | 24.4 | 27.7 | 12.3 | 116.5 m | - |

Additional values from this reproduction:

| Method | Top-1 action verified | Runtime per run |
|---|---|---|
| Most-likely, no rules | 81.0 % | 417 s |
| Most-likely, rules | 73.9 % | 468 s |
| Set-based, no rules | 79.0 % | 419 s |
| Set-based, rules | 71.3 % | 435 s |

Runtime is wall time on an RTX 4060 Laptop GPU (8 GB), mostly LLM time.
The last 33 runs ran two at a time sharing the GPU, so it is not a
per-decision latency.

Executed longitudinal action (share of decision steps; "fail-safe" =
no ranked action verified, decelerate + follow lane executed)

| Method | accelerate | keep | decelerate | fail-safe |
|---|---|---|---|---|
| Most-likely, no rules | 21.4 % | 35.0 % | 33.0 % | 10.5 % |
| Most-likely, rules | 27.4 % | 42.3 % | 8.7 % | 21.6 % |
| Set-based, no rules | 19.7 % | 38.7 % | 32.6 % | 9.0 % |
| Set-based, rules | 25.2 % | 46.1 % | 7.4 % | 21.3 % |

#### Comparison

- Safety and rule compliance match the paper.
  - Success, collision-free steps, R_G1, R_G2 (except set-based without
    rules) and R_G3 agree with Table IV to within one standard deviation
    across seeds.
  - As in the paper, the only collision is with most-likely prediction and
    no rules (seed 8765, after 9 steps); every rules run and every
    set-based run succeeds.
- Every configuration shows the paper's trends. Adding rules:
  - raises R_G1, R_G2 and all-rule ("success") steps;
  - raises the fail-safe share from about 10 % to about 21 % (paper: about
    5 % to about 25 %);
  - shortens the distance (ratio rules/no rules: ours 0.80 and 0.79,
    paper 0.74 and 0.75).
- Distance is lower by 12-28 m in every configuration (1-2 std).
  - The local model is more cautious than GPT-4o: without rules it ranks
    *decelerate* first in 33-37 % of steps, and accelerate is executed in
    only 20-27 %.
  - The verifier and the rules behave as in the paper (the relative effect of
    the rules matches), so the lower distance comes from the model.
- Other differences:
  - Without rules, the fail-safe share is higher (9-11 % against 4-7 %) and
    set-based R_G2 is higher (21.5 against 16.2). Both follow from the same
    braking behaviour: the cautious model brakes into situations the
    verifier then rejects, and braking less abruptly raises R_G2.
  - With rules, success steps are higher (24 against 20-21).

The original SanDRA pipeline on this machine reproduces
Table IV setting 1 in safety, rule compliance and the effect of each
component. Absolute efficiency (distance) is lower, which is consistent
with the weaker local model. A GPT-4o run (estimated at about US$13 for this
grid, not run) would be needed to check the absolute distance values.

Differences in method (details in [DEVLOG](DEVLOG.md))
1. Local model and one run per seed. The ± values are spread across seeds,
   not across repetitions as in the paper.
2. The rule monitor is the current crmonitor release; its
   `OfflineRuleEvaluator` replaces the removed `RuleEvaluator` used by the
   `experiments/` scripts.
   - The robustness trace has 31 values (t = 0…30); the initial state is
     dropped, which gives the paper's maximum of 30 steps.
   - The R_G2 fail-safe exemption is applied as in
     `experiments/highwayenv_analysis_xml_rule.py`.
3. In 4 of the 40 recordings, vehicle 24 (≈ 200 m ahead) leaves the observed
   area and comes back, which leaves a gap in its trajectory that crmonitor
   rejects. The analysis splits such vehicles into contiguous pieces; no
   state is added or removed.

#### Reproduce

```bash
source ~/BTech_Project/deps/env.sh   # see DEVLOG: environment
python tools/run_highenv_batch.py --ollama qwen3:8b --no-think --timeout 90 \
    --settings 4:2.0 --rules off both --out outputs/highenv
PYTHONPATH=~/BTech_Project/deps/crmonitor-site \
python tools/analyze_highenv.py --base outputs/highenv --model qwen3:8b \
    --csv docs/india/tables/phase0_setting1_runs.csv \
    --summary docs/india/tables/phase0_setting1_summary.md
```

## Phase 1: IIT Delhi converter and feasibility gate (C6)

Data. All five IIT Delhi releases (DEL_2-DEL_5, NDA_1-NDA_2; Zenodo
10.5281/zenodo.17745347, CC-BY-4.0), MD5-checked against Zenodo. The
recordings are 10 Hz (not 30 fps), drone-tracked with Data from Sky over
160-195 m of midblock road.

Conversion (`tools/convert_iitd.py`, settings for the closed-loop level:
Δt = 0.2 s, 45 steps = 30 decision steps + h = 15, goal at step 30, a start
time every 10 s, a car as ego vehicle, 1.0 m strips). Per carriageway
([`tables/phase1_sites.md`](tables/phase1_sites.md); bands and estimated
roads in [`figures/phase1_sites_raw.png`](figures/phase1_sites_raw.png)):

| Site | Road width (nominal) | Length | Edge dev. | Strips / lanes | Scenarios | Road users per scenario (min / median / max) |
|---|---|---|---|---|---|---|
| DEL2 | 15.10 m (14 m) | 176 m | 1.06 m | 15 / 4 | 379 | 21 / 106 / 182 |
| DEL3 | 14.05 m (14 m) | 177 m | 1.28 m | 14 / 4 | 379 | 20 / 51 / 80 |
| DEL4 | 9.37 m (10.5 m) | 194 m | 1.51 m | 9 / 3 | 371 | 6 / 20 / 42 |
| DEL5 | 9.15 m (10.5 m) | 195 m | 1.02 m | 9 / 3 | 346 | 4 / 17 / 39 |
| NDA1 | 17.18 m (14 m) | 163 m | 2.79 m | 17 / 5 | 170 | 6 / 17 / 32 |
| NDA2 | 12.11 m (14 m) | 160 m | 2.73 m | 12 / 3 | 191 | 4 / 15 / 30 |

- The road width is estimated from the vehicle footprints (0.1 % and
  99.9 % quantiles of the footprint edges); "edge dev." is the largest
  deviation of a 10 m section's edge from the straight-road edge.
- DEL2 and DEL3 match the stated 14 m. DEL4/DEL5 use only about 9.3 m of
  the stated 10.5 m within the drone view.
- NDA1/NDA2 are approximate: merge ramps and crossing (U-turn) flows join
  the carriageway, so their edges deviate by up to 2.8 m. They need a
  closer look before they are used in setting S2.

Feasibility gate (`tools/feasibility_india.py`): original SanDRA,
unchanged, on two DEL2 scenarios with 15 strips. Each of the 9
(longitudinal, lateral) pairs of original SanDRA is verified; on the strip
map a "lane" is one strip, so these are single-strip moves (strip actions
follow in Phase 4). The lane map of the same road is the original-SanDRA
baseline (E0).

| Scenario | Map | Prediction | Build | Safe pairs | Verification per pair |
|---|---|---|---|---|---|
| IND_DEL2-1_3025_T-6001 (152 other road users) | strips | most-likely, h = 15 | 23.2 s | 9 / 9 | 0.23 s |
| | strips | set-based (default SPOT), h = 8 | 20.7 s | 0 / 9 | 0.36 s |
| | lanes | most-likely | 9.5 s | 6 / 9 | 0.23 s |
| | lanes | set-based | 7.3 s | 1 / 9 (decelerate, follow lane) | 0.19 s |
| IND_DEL2-1_13179_T-27001 (28 other road users) | strips | most-likely | 4.3 s | 9 / 9 | 0.03 s |
| | strips | set-based | 4.2 s | 0 / 9 | 0.04 s |
| | lanes | most-likely | 0.9 s | 6 / 6 (right lane change not available) | 0.02 s |
| | lanes | set-based | 0.9 s | 1 / 6 (decelerate, follow lane) | 0.02 s |

Per-pair results: `tables/phase1_feasibility_<scenario>.json`. Figures:
[`figures/phase1_feasibility_IND_DEL2-1_3025_T-6001.png`](figures/phase1_feasibility_IND_DEL2-1_3025_T-6001.png),
[`figures/phase1_feasibility_IND_DEL2-1_13179_T-27001.png`](figures/phase1_feasibility_IND_DEL2-1_13179_T-27001.png)
(strip map with road users by class; reachable set under most-likely
prediction; SPOT occupancy at the horizon).

- The gate is passed: the strip scenarios load, and CommonRoad-Reach
  (reach-semantic) and SPOT run on them without errors.
- Default SPOT freezes on lane-less data, as expected (H1): with the
  shared limits (a_max = 12 m/s², v_max = 30 m/s, no lane constraint) the
  occupancy of every vehicle spreads over the full road width within the
  horizon, also in light traffic. No pair is safe on the strip map; on the
  lane map only "decelerate, follow lane" is.
- Most-likely prediction (recorded trajectories) verifies every pair on
  the strip map.
- Runtime: building the verifier is dominated by reach-semantic
  planning a route for every obstacle (23 s for 152 road users, 4 s for
  28); verification takes 0.02-0.36 s per pair. Phase 3's obstacle
  filtering addresses the build time.
- Vehicles entering later: SPOT only predicts vehicles present at
  t = 0; vehicles that enter the drone view later keep their recorded
  trajectory in set-based mode (13 of 152 and 16 of 28 here). To be
  handled in Phase 3.

## Phase 2: per-class limits and SPOT coverage (C2, part 1)

Converter changes found by the coverage test (scenarios regenerated;
site summary in [`tables/phase2_sites.md`](tables/phase2_sites.md)):
- 0.7 s are dropped at both ends of every track piece. Vehicles leaving the
  camera view showed braking of up to 11 m/s² (box cut at the image edge,
  smoothing least reliable at the ends); 88 % of the footprints that left
  even calibrated occupancy were within 12 steps of their track's end.
- Autos and buses use real footprints (1.3 × 2.65 m, 2.6 × 12 m) instead of
  the CSV boxes (1.0 × 2.5 m, 4.0 × 12.5 m), as decided at the Phase 1
  review.

Calibration (`tools/calibrate_limits.py` → `data/calibration/limits.json`;
first 70 % of each recording, all six sites pooled; full table in
[`tables/phase2_calibration.md`](tables/phase2_calibration.md), per site in
[`tables/phase2_calibration_sites.csv`](tables/phase2_calibration_sites.csv)):

| Class | Tracks | Calibrated | v p99 [m/s] | a_lon+ p99 | a_lon− p99 | \|a_lat\| p99 | \|a\| p99 [m/s²] |
|---|---|---|---|---|---|---|---|
| M2W (two-wheeler) | 5374 | yes | 15.7 | 1.48 | 2.05 | 0.82 | 1.86 |
| M3W (auto) | 2251 | yes | 12.5 | 1.39 | 2.17 | 0.36 | 1.76 |
| Car | 6592 | yes | 16.4 | 2.13 | 3.06 | 0.37 | 2.49 |
| LCV | 1326 | yes | 13.4 | 2.80 | 2.81 | 0.34 | 2.82 |
| Bus | 242 | yes | 12.2 | 3.96 | 5.53 | 0.28 | 4.59 |
| HCV | 277 | yes | 15.1 | 5.09 | 6.27 | 0.51 | 5.59 |
| Bicycle | 44 | **no** (< 50 tracks) | 6.7 | 0.79 | 1.37 | 0.42 | 1.15 |
| Pedestrian | 41 | **no** (< 50 tracks) | 3.6 | 0.86 | 0.76 | 0.58 | 0.90 |

- SPOT limits: v_max = v, a_max = |a|, a_max_long / a_min_long from the
  signed longitudinal values (percentile among samples of that sign).
- Uncalibrated classes get cautious defaults, never below the observed
  p99.5: bicycles original SanDRA's 12 m/s² / 30 m/s, pedestrians
  3.65 m/s and 1.02 m/s² (SPOT's own pedestrian default of 2 m/s is below
  the data). E-rickshaws, cycle-rickshaws and others are not in the data.
- Two-wheelers have the largest lateral acceleration (0.82 m/s² against
  0.28-0.51 for the other classes): they weave. SPOT has no lateral limit;
  a_max bounds the total acceleration.
- Bus and HCV accelerations are high for heavy vehicles (|a| p99 of 4.6
  and 5.6 m/s²); probably tracking jitter of the large boxes. This errs on
  the safe side.
- All footprints are fixed per class in the data, so the footprint
  "percentile" is the class box.

Coverage (`tools/coverage_test.py`; 120 held-out scenarios, 20 per
site, strip map, h = 8 at Δt = 0.2 s; a footprint counts as covered if at
most 1 % of its on-map area is outside the predicted occupancy; 1,816 road
users, 13,898 steps; full tables in
[`tables/phase2_coverage.md`](tables/phase2_coverage.md)):

| SPOT configuration | Steps covered | Vehicles covered at all steps | Mean occupancy area | SPOT time per obstacle |
|---|---|---|---|---|
| (a) original SanDRA (a_max 12, v_max 30) | 98.8 % | 97.8 % | 140 m² | 4.1 ms |
| (b) (a) with lane changes allowed | 98.8 % | 97.8 % | 140 m² | 4.3 ms |
| (c) per-type p99, lane changes for M2W/M3W (planned Phase 3 setting) | 97.3 % | 94.4 % | 46 m² | 2.7 ms |
| (c) with lane changes for all | 97.3 % | 94.4 % | 46 m² | 2.9 ms |
| **(c) per-type p99, lane changes for all, M3 off** | **99.7 %** | **99.6 %** | **48 m²** | 2.8 ms |
| same at p95 / p99.5 | 99.3 % / 99.8 % | 98.6 % / 99.7 % | 30 / 57 m² | |
| lane map: (a) / per-type p99, M3 off | 98.3 % / 99.8 % | 97.0 % / 99.7 % | 139 / 48 m² | |

![Coverage and occupancy area per class](figures/phase2_coverage.png)

- H3 holds for per-type limits without M3: 99.7 % of steps covered
  (every class ≥ 99.2 %; M3W lowest) with a third of the default's
  occupancy area. The per-class gain in area is largest for two-wheelers
  and autos (119-124 m² → 24-25 m²).
- SPOT's M3 is the main source of misses. M3 assumes that other
  vehicles keep a safe distance to the ego vehicle and removes their
  occupancy in the ego vehicle's lane; in lane-less traffic vehicles cut in
  close, so the assumption fails. Original SanDRA's default, which keeps
  M3, misses 1.2 % of steps despite its much larger limits.
- Lane-change constraints have no effect on the strip map (a = b, and
  both per-type lane settings are equal): the occupancy is not limited by
  them here.
- Remaining misses at p99 without M3 (0.3 % of steps): vehicles that brake
  or accelerate beyond their class's p99, which a p99 limit allows by
  design.
- Coverage only counts footprints on the road map; 8 of 13,906 steps were
  skipped because less than half of the vehicle was on the map.

Consequence for Phase 3: per-type SPOT uses the p99 limits with M3 off
and lane changes allowed for every class, not lane changes for
two-wheelers and autos only as planned.

## Phase 3: per-type SPOT in the verifier (C2, part 2)

Implementation (`spot_per_type = True`, with `use_sonia = True`; all
defaults keep the original path, checked by the golden-output test):
- each obstacle gets its class's p99 limits from `limits.json` (autos via
  the scenario's side table), lane changes allowed, SPOT's M3 off, the
  setting chosen from the Phase 2 coverage test;
- only obstacles whose bounded reachable disc (speed and acceleration
  limits over the horizon, plus half diagonals) can meet the ego
  vehicle's are passed to SPOT; the others keep their recorded trajectory;
- vehicles appearing after t = 0: the first 15 m of every entry lanelet are
  unobserved (the tracker starts late and 0.7 s are trimmed); one phantom
  per lanelet covers that zone with speed in [0, 16.4 m/s] and the most
  permissive calibrated limits (a_max 5.6 m/s²). Late vehicles first seen
  inside a zone are replaced by the phantoms; those first seen elsewhere
  (late tracking, ramps) keep their recorded trajectory;
- SPOT supports v_max, a_max, a_max_long, a_min_long, v_s, speedingFactor,
  onlyInLane, constr_no_lane_change, constr_no_backward and
  compute_occ_m1/m2/m3 per obstacle. **SPOT has no separate lateral
  acceleration limit**: a_max bounds the total acceleration, so the
  lateral spread grows with the longitudinal limit (the two-wheelers'
  lateral p99 is 0.82 m/s², their total p99 1.86 m/s²). SPOT's C++ is not
  modified.

Evaluation (`tools/setbased_eval.py`; 60 held-out scenarios, 10 per
site; all 9 lane-action pairs of original SanDRA verified with set-based
prediction, h = 8; "not frozen" = at least one safe pair; tables
[`tables/phase3_setbased.md`](tables/phase3_setbased.md) and
`tables/phase3_setbased_*.md`):

| Map | SPOT setting | Not frozen | Mean safe pairs | Predicted / filtered obstacles | Build | Verification per pair |
|---|---|---|---|---|---|---|
| lanes (E0) | original SanDRA | 80.0 % | 3.8 | all / 0 | 0.9 s | 0.03 s |
| strips | original SanDRA | 43.3 % | 2.9 | all / 0 | 3.2 s | 0.04 s |
| strips | **per-type (strict)** | **63.3 %** | 4.3 | 17.8 / 10.1 (incl. 12.3 phantoms) | 3.2 s | 0.05 s |
| lanes | per-type (strict) | 70.0 % | 4.2 | 11.7 / 7.6 | 0.8 s | 0.02 s |

Ablation of the per-type setting (strip map / lane map, not frozen):

| M3 (others keep a safe distance to the ego) | Entry phantoms | Strips | Lanes | Coverage (Phase 2, strips) |
|---|---|---|---|---|
| off | yes (default) | 63.3 % | 70.0 % | 99.7 % (+ phantoms) |
| on | yes | 65.0 % | - | |
| off | no | 73.3 % | - | 99.7 % |
| on | no | 75.0 % | 98.3 % | 97.3 % |

- Per-type SPOT reduces freezing on the strip map from 43 % to 63 %
  not-frozen scenarios, with 50 % more safe pairs, at equal runtime.
- The relevance filter passes 18 of 28 obstacles (incl. phantoms) to
  SPOT on average; SPOT then takes 0.01-0.2 s.
- The strip map is still more often frozen than the lane map with the
  same prediction. With original SanDRA's lane actions, "follow lane" on
  the strip map means staying in one 1 m strip, against a 3.5 m lane on
  the lane map; Phase 4's strip actions address this.
- The sound setting freezes more often. The strict setting (M3 off,
  phantoms) is the one whose assumptions the data supports. M3 assumes that other
  vehicles keep a safe distance to the ego vehicle, which cutting-in
  vehicles violate (Phase 2); without phantoms, vehicles that appear later
  follow their recorded future, which the verifier could not know.
  Dropping both gives 75 % (strips) and 98 % (lanes) not frozen, but with
  2.7 % of footprint steps outside the prediction and future knowledge.
- Vehicles closing from behind freeze many scenarios: with M3 off a
  faster vehicle behind, in a neighbouring strip, can reach the ego vehicle
  within its limits unless the ego accelerates (example: IND_DEL2-1_13175_T-27008,
  only "accelerate" is safe). Whether the ego should be responsible for
  such vehicles is a rule question for Phase 5.
- Dense DEL2 stays mostly frozen (30 % not frozen under every strict
  setting).

## Phase 4: strip actions (C1)

> Corrected after Phase 5. The strip action formulas below were too weak:
> reach-semantic's `InLanelet_i` holds when the footprint *touches* strip i, so
> a shift held without moving. The fixed encoding (`strip_containment`) and the
> re-run numbers are under *Phase 4/5 corrections* at the end of this file;
> the conclusions below still hold.

Lateral actions on the strip map: KEEP_STRIPS (stay within the strips the
ego footprint occupies), SHIFT_LEFT/RIGHT_k (that set moved by k ≤ 2
strips) and ENTER_GAP (the nearest free lateral interval ahead wide enough
for the ego plus 0.5 m). Each becomes a disjunction of `InLanelet_i`
atoms. All available (longitudinal, lateral) pairs were verified on the 60
held-out scenarios of Phases 2-3 (`tools/strip_eval.py`; tables
`tables/phase4_strip_eval*.md`). Most-likely prediction uses h = 15;
per-type SPOT (strict: p99, M3 off, phantoms) uses h = 8.

| Map | Lateral actions | Prediction | Not frozen | Mean safe / available pairs | Build | Verification per pair |
|---|---|---|---|---|---|---|
| lanes | lane | most-likely | 100 % | 7.8 / 7.9 | 0.9 s | 0.03 s |
| lanes | lane | per-type | 70.0 % | 4.2 / 7.9 | 0.9 s | 0.03 s |
| strips 1 m | lane | most-likely | 100 % | 9.0 / 9.0 | 3.3 s | 0.04 s |
| strips 1 m | **strip** | most-likely | 100 % | **15.5** / 15.6 | 3.3 s | 0.05 s |
| strips 1 m | lane | per-type | 66.7 % | 4.5 / 9.0 | 3.3 s | 0.05 s |
| strips 1 m | **strip** | per-type | **68.3 %** | **8.2** / 15.6 | 3.3 s | 0.04 s |

Strip width (strip map, strip actions; lane actions in the tables):

| Strip width | Strips (mean) | Not frozen, most-likely / per-type | Mean safe pairs, per-type | Build |
|---|---|---|---|---|
| 0.7 m | 17.8 | 100 % / 68.3 % | 8.6 | 35.9 s |
| 1.0 m | 12.5 | 100 % / 68.3 % | 8.2 | 3.3 s |
| 1.5 m | 8.3 | 100 % / 68.3 % | 7.6 | 1.7 s |

- Strip actions add safe options but hardly reduce the frozen scenarios.
  Under per-type SPOT the mean number of safe pairs rises from 4.5 to 8.2
  (+82 %) and every strip action is used (KEEP_STRIPS 19 %, SHIFT_*_1
  35 %, SHIFT_*_2 36 %, ENTER_GAP 11 % of the safe pairs), but only one
  more scenario (of 60) gets a safe pair.
- The remaining freezes are mostly longitudinal. In the frozen
  scenarios no lateral choice helps; mostly a vehicle behind or beside can
  reach the ego under its p99 limits whatever the ego does. This is the follower case that
  Phase 5 handles by a rule (the follower is responsible).
- Width: the outcome does not depend on the strip width in 0.7-1.5 m;
  build time does (reach-semantic's region intersections, ×11 from 1 m to
  0.7 m). 1 m stays the default.
- Correction of the Phase 3 strip-map numbers. reach-semantic shrinks
  lanelet regions by 5 cm (`buffer_polygon = -0.05`); on 1 m strips this
  left 10 cm holes that held the ego's initial position in 3 of 60
  scenarios, which then failed every lateral formula. With
  `use_strips` the shrink is now 0 (lane maps unchanged). The Phase 3
  strip-map rows were affected: with the fix, original lane actions under
  per-type SPOT give 66.7 % (was 63.3 %), and with most-likely prediction
  no scenario is frozen on either map.
- Runtime stays well under a second per decision except the one-time
  verifier build on the strip map (3.3 s at 1 m), which is dominated by
  reach-semantic's semantic model, not SPOT.

## Phase 5: Indian rules, follower responsibility, rule priority (C3, C4)

> Updated. These numbers use the Phase 4 strip encoding and the strict
> R_IN3. The re-run with the corrected encoding and the R_IN3 deceleration
> variant is under *Phase 4/5 corrections* at the end of this file.

Rules R_IN1-R_IN5 (`sandra.rules.IndianRule`, `rule_set = "india"`) on the
strip map with strip actions. Source clauses of the Motor Vehicles
(Driving) Regulations, 2017 are recorded per rule but **all are
UNVERIFIED**: only an unverified copy of the text could be retrieved.

| Rule | Meaning | Clause (unverified) | Class | Encoding |
|---|---|---|---|---|
| R_IN1 | safe distance to the leader | 17(1), 17(3) | safety | LTLf, `IndSafeDistance_V` |
| R_IN2 | lateral clearance d(v, type) | none (5(4), 14(1)) | safety | footprints widened by d |
| R_IN3 | speed limit (50 km/h assumed) | 16(3), 16(5) | safety | v cap |
| R_IN4 | overtake on the right | 14(2) + provisos | convenience | LTLf, `Beside_V`, `IndRightOf_V` |
| R_IN5 | keep left unless overtaking | 4(3), 4(4), 14(6) | convenience | LTLf, negated `InLanelet` |

Leader = in front and overlapping the ego vehicle's strips; vehicles to
pass = slower (by ≥ 0.5 m/s) moving vehicles ahead or beside, within 40 m,
at most 3. Relaxation order: R_IN5, R_IN4, R_IN3, R_IN2, R_IN1; collision
freedom is never dropped.

### Lateral clearance d(v, type)

p5 of the gap between a car and its nearest left/right neighbour with
longitudinal overlap, IIT Delhi training split, 422,969 gaps (overlapping
boxes, 17 %, dropped; `tables/phase5_clearance.md`):

| Neighbour | 0-3 m/s | 3-6 | 6-9 | 9-12 | ≥ 12 m/s |
|---|---|---|---|---|---|
| Car | 0.11 | 0.14 | 0.32 | 0.31 | 0.33 |
| M2W | 0.04 | 0.06 | 0.19 | 0.28 | 0.49 |
| M3W | 0.11 | 0.15 | 0.30 | 0.42 | 0.62 |
| Bus | 0.39 | 0.54 | 0.47 | 0.97 | 0.70 |
| LCV / HCV | 0.05-0.23 | | | | |

Drivers keep 4-40 cm at low speed and more as speed rises; buses get the
widest berth. Bicycle and pedestrian cells are too thin (247 / 168 gaps)
and use pooled values.

### Effect of the rules

All available pairs of the 60 held-out scenarios
(`tools/rules_eval.py`, `tables/phase5_rules_eval.md`); per-type =
strict SPOT (p99, M3 off, phantoms), h = 8; most-likely h = 15.

| Rules | Not frozen: most-likely | per-type | per-type + follower responsible |
|---|---|---|---|
| none | 100 % | 68.3 % | **83.3 %** |
| R_IN1 | 98.3 % | 66.7 % | 83.3 % |
| R_IN2 | 100 % | 66.7 % | 81.7 % |
| R_IN3 | 85.0 % | 56.7 % | 68.3 % |
| R_IN4 | 96.7 % | 66.7 % | 83.3 % |
| R_IN5 | 100 % | 68.3 % | 83.3 % |
| all five | 81.7 % | 53.3 % | 65.0 % |

Safe pairs removed by each rule (share of the safe pairs without rules):

| Rule | most-likely | per-type | per-type + follower |
|---|---|---|---|
| R_IN1 | 9.3 % | 7.7 % | 7.2 % |
| R_IN2 | 0.9 % | 4.1 % | 5.1 % |
| R_IN3 | 18.2 % | 18.5 % | 18.1 % |
| R_IN4 | 5.0 % | 1.6 % | 1.0 % |
| R_IN5 | 1.6 % | 3.9 % | 2.2 % |
| all five | 29.8 % | 30.8 % | 29.6 % |

### Rule priority relaxation

All available pairs as candidates; share of scenarios in which a rule had
to be dropped to find a safe pair (cumulative: dropping R_IN3 implies R_IN5
and R_IN4 were dropped first):

| Setting | All rules kept | R_IN5 | R_IN4 | R_IN3 | R_IN2 | R_IN1 | Frozen even without rules |
|---|---|---|---|---|---|---|---|
| most-likely | 81.7 % | 18.3 % | 18.3 % | 16.7 % | 1.7 % | 1.7 % | 0 % |
| per-type | 53.3 % | 15.0 % | 15.0 % | 15.0 % | 3.3 % | 1.7 % | 31.7 % |
| per-type + follower | 65.0 % | 18.3 % | 18.3 % | 18.3 % | 3.3 % | 0 % | 16.7 % |

- Follower responsibility halves the frozen scenarios under per-type
  SPOT (31.7 % → 16.7 %, mean safe pairs 8.2 → 11.2). This is the case
  Phase 4 left open: a vehicle behind that could reach the ego under its
  p99 limits no longer freezes it.
- R_IN3 removes the most options, mostly because of the starting speed. 15 % of
  the scenarios start above 50 km/h (median initial speed 10.1 m/s). Under
  most-likely prediction R_IN3's 9 freezes are exactly these 9 scenarios:
  G(v ≤ limit) is false at the first step whatever the ego does. Rule
  priority then drops R_IN5 and R_IN4 uselessly before R_IN3. A variant
  "at or below the limit, or decelerating" would keep R_IN3 meaningful;
  the 50 km/h limit itself is an assumption (no signed limits in the data).
- The convenience rules almost never decide alone. R_IN4 and R_IN5
  remove 1-5 % of the safe pairs and freeze at most 2 scenarios; whenever
  they are dropped, R_IN3 (and in 1-2 scenarios R_IN1 or R_IN2) is the real
  cause.
- R_IN1 and R_IN2 cost few options: 7-9 % and 1-5 % of the safe pairs.
  R_IN2 matters more under SPOT, whose occupancies already leave little
  lateral room.
- Runtime is unchanged: 0.02-0.06 s per verification, 3.2-3.3 s verifier
  build.

### reach-semantic findings (dependency unchanged)

- The C++ position predicates (Behind_V, InFrontOf_V, LeftOf_V, RightOf_V,
  SafeDistance_V) read obstacles from the scenario XML and use a frame
  offset by the 15 m reference-path extension; Python replacements
  (`IndBehind_V`, `IndLeftOf_V`, `IndRightOf_V`, `IndSafeDistance_V`) are
  registered at run time.
- C++ SafeDistance_V takes the ego deceleration from the action-restricted
  `a_lon_min` (−0.2 m/s² for KEEP), demanding v²/0.4 of gap. **Original
  SanDRA's R_G1 is likely affected**; not changed and not re-checked in
  highway-env.
- The C++ backend terminates the process (not an exception) when the
  velocity bounds leave no state, and when the collision checker cannot
  buffer a degenerate polygon. SanDRA checks R_IN3 feasibility before reach
  and cleans clipped occupancies.

## Phase 4/5 corrections: strip containment and the R_IN3 variant

Strip containment. reach-semantic's `InLanelet_i` holds as soon as the ego
footprint touches strip i (checked on a synthetic 8-strip road: `G(InLanelet_3)`
verifies for an ego whose reference point is in strip 4). The Phase 4 strip
formulas were disjunctions over the action's strip set, so they held whenever one
strip of the set was touched: a car spanning strips 3-5 satisfied SHIFT_LEFT_2
(strips 5-7) without moving, even together with KEEP_STRIPS. With
`strip_containment` (default) the formula forbids every strip outside the set
(`!InLanelet_j`): the footprint stays within it. ENTER_GAP uses all strips of the
gap; a shift clipped at the road edge to less than the ego width is unavailable.

Phase 4 re-run (60 held-out scenarios, strip map, strip actions;
`tables/phase4_strip_eval*.md`):

| Strip width | Prediction | Not frozen, Phase 4 → corrected | Mean safe pairs, Phase 4 → corrected |
|---|---|---|---|
| 1.0 m | most-likely | 100 % → 100 % | 15.5 → 15.2 |
| 1.0 m | per-type | 68.3 % → 70.0 % | 8.2 → 7.6 |
| 1.5 m | per-type | 68.3 % → 68.3 % | 7.6 → 6.7 (of 14.2 available: wide strips leave fewer shifts that fit at the road edge) |
| 0.7 m | per-type | 68.3 % → 66.7 % | 8.6 → 7.9 |

The Phase 4 conclusions hold: strip actions give about 70 % more safe options
than lane actions under per-type SPOT (7.6 vs 4.5) and every strip action is used;
the frozen scenarios are longitudinal. The safe pairs now mean what the actions
say. One more scenario has a safe pair than before: ENTER_GAP now requires the
footprint within the gap's strips instead of touching the reference-point strips,
which is not always stricter.

Cost of the corrected encoding (`tools/containment_cost.py`, 6 scenarios per
width, both encodings alternating per pair in one process so background load
affects both alike; absolute times measured under load): verification takes
1.9× as long on 1 m strips (0.26 vs 0.13 s per pair) and 2.2× on 0.7 m
strips (0.52 vs 0.23 s): each strip outside the set is one more atom that
reach-semantic splits the reachable set on. A decision verifies up to κ = 3
pairs, so this stays around a second per decision on 1 m strips.

R_IN3 deceleration variant (`india_speed_decelerate`, default on). Under
strict R_IN3 an ego vehicle above 50 km/h at t = 0 violates the rule whatever it
does; under most-likely prediction R_IN3's freezes were exactly these 15 % of the
scenarios. Now such an ego vehicle keeps R_IN3 by decelerating (largest
acceleration below 0); KEEP and ACCELERATE still violate it.

Phase 5 re-run (corrected encoding; `tables/phase5_rules_eval.md`,
`tables/phase5_rules_eval_strict.md`):

| Setting | All rules kept: strict R_IN3 | All rules kept: decelerate variant | Frozen even without rules |
|---|---|---|---|
| most-likely | 81.7 % | **95.0 %** | 0 % |
| per-type SPOT | 51.7 % | **60.0 %** | 30.0 % |
| per-type + follower responsible | 65.0 % | **76.7 %** | 16.7 % |

Safe pairs removed by each rule (decelerate variant):

| Rule | most-likely | per-type | per-type + follower |
|---|---|---|---|
| R_IN1 safe distance | 11.2 % | 10.5 % | 9.5 % |
| R_IN2 lateral clearance | 0.9 % | 5.3 % | 6.7 % |
| R_IN3 speed limit | 13.9 % | 12.1 % | 11.7 % |
| R_IN4 overtake on the right | 4.9 % | 1.1 % | 0.7 % |
| R_IN5 keep left | 9.1 % | 15.8 % | 12.7 % |
| all five | 34.2 % | 34.2 % | 33.0 % |

Rule priority relaxation (decelerate variant; share of scenarios in which a rule
had to be dropped, cumulative):

| Setting | All kept | R_IN5 | R_IN4 | R_IN3 | R_IN2 | R_IN1 | Frozen without rules |
|---|---|---|---|---|---|---|---|
| most-likely | 95.0 % | 5.0 % | 5.0 % | 1.7 % | 1.7 % | 1.7 % | 0 % |
| per-type | 60.0 % | 10.0 % | 10.0 % | 8.3 % | 6.7 % | 1.7 % | 30.0 % |
| per-type + follower | 76.7 % | 6.7 % | 6.7 % | 5.0 % | 3.3 % | 0 % | 16.7 % |

- R_IN3 no longer freezes scenarios under most-likely prediction (15 % → 0 %);
  it still removes 12-14 % of the safe pairs (the accelerating ones near the limit
  and, above it, everything but decelerating).
- R_IN5 matters more than in the first evaluation (9-16 % of safe pairs instead
  of 2-4 %): with the corrected encoding a right shift really moves right, into the
  strips that keep-left forbids.
- Follower responsibility still halves the frozen scenarios under per-type SPOT
  (30.0 % → 16.7 %).
- The evaluation verification times in the tables (0.1-0.3 s) were measured with
  up to 11 evaluations sharing the CPU and are not comparable with Phase 4/5.

## Phase 6: describer and labeler (C5)

Strip describer (`describer_mode = "strip"`, `sandra/india/describer.py`).
Road users are named by everyday type from the class map and placed by strips
relative to the ego vehicle, e.g. "Two-wheeler 1001: in strips 7-8, 2 strips to
your left, 9.2 m ahead, closing at 2.1 m/s." The ego description gives its strips,
the space left and right and the free gaps; each strip action is explained with its
strips ("shift_left_1: move 1 strip to the left, into strips 4-6"). The output
schema (top-k ranked pairs, chain of thought) is unchanged. With `rule_set =
"india"` the rule prompt lists R_IN1-R_IN5 with the speed limit and the calibrated
clearances at the ego vehicle's speed. Two problems of the base describer on
converted scenarios were found on the first render and avoided in strip mode:
road users that only enter later were described as present (16 of 42 in a DEL3
scenario), and CriMe's lane-based TTC was infinite for every road user. The strip
describer lists present road users only, nearest 15, with a TTC along the road for
road users sharing a strip.

Labeler (`sandra.labeler.StripTrajectoryLabeler`). The strip action formulas
are evaluated on the recorded ego footprints over the verification horizon with
the verifier's containment meaning (FG on a finite trace = the last state). If
several actions hold the label is KEEP_STRIPS, then the smallest shift, then
ENTER_GAP. Labels of the 60 held-out scenarios and whether the verifier accepts
them (`tools/label_eval.py`, `tables/phase6_labels.md`):

| Setting | Horizon | No strip label | Label verifies | Label unsafe |
|---|---|---|---|---|
| most-likely, no rules | 3 s | 5.0 % | **95.0 %** | 0 % |
| most-likely, R_IN1-R_IN5 | 3 s | 5.0 % | 71.7 % | 23.3 % |
| per-type SPOT + follower responsible | 1.6 s | 13.3 % | 60.0 % | 26.7 % |

Lateral labels over 3 s: KEEP_STRIPS 61.7 %, SHIFT_RIGHT_1 20.0 %, SHIFT_LEFT_1
11.7 %, SHIFT_LEFT_2 1.7 %; longitudinal: keep 50 %, accelerate 30 %, decelerate
20 %.

- The verifier accepts what human drivers did when it predicts the others'
  recorded trajectories: no labelled action is unsafe. This supports the label
  definition and the strip encoding together.
- Almost a quarter of the human actions break an Indian rule as formalised
  (most often keep-left or speed). A rule-compliant LLM will therefore not match
  the human label in those scenarios; top-k accuracy (Phase 7) should be reported
  with and without the rules.
- Per-type SPOT rejects 27 % of the human actions: the safety margin it buys
  is visible as conservatism. Over 1.6 s, 13 % of the trajectories are in the
  middle of a strip change and match no strip action.

Decider. Strip actions returned by the LLM are parsed (`use_strips`); before
they raised an error that ended the run. End-to-end check with the local model
(qwen3:8b, think off) on 3 held-out scenarios: 12-15 s per call, every ranked pair a
valid strip action and verified safe under most-likely prediction; the recorded
action was in the top 3 in 2 of 3. No paid LLM was used.

## Phase 7: evaluation

Local model only: qwen3:8b through Ollama (think off, temperature = model default,
90 s timeout). No paid LLM was used. Every response is logged with the model and a
hash of the prompt (`results/phase7_*/responses_*.jsonl`).

Scale (the minimal design agreed before the run, instead of the full 800
scenarios and 10 egos × 3 repetitions):

| Part | Scale |
|---|---|
| Open loop, E0 / E1 / E4 / E5 / B1 / B2 | 300 held-out scenarios, 50 per site, dt = 0.04 s, h = 25, k = 3 |
| Prompt ablations | the first 100 of them (site-interleaved) |
| LLM variance | the first 50, strip prompt, 3 queries each |
| Closed loop, E0 / E3 / E5 / B1 / B2 | 3 settings × 5 egos × 1 run = 15 runs each, dt = 0.2 s, 30 decisions |
| Closed loop, E4 (H4) | 5 runs, S3 (DEL3) |

S1 = DEL4 (3 egos) + DEL5 (2); S2 = DEL2 (2) + NDA1 (2) + NDA2 (1); S3 = DEL3 (5). Egos
are held-out scenarios (start after the calibration split), evenly spaced in time.
S3 = DEL3 follows the plan's settings table. Phase 1 measured DEL2 as the slower
site (mean 14 km/h against 32 km/h for DEL3); DEL3 is the second densest (median 51
road users per scenario against 106 for DEL2). "Congested S3" below means the plan's
S3, i.e. dense DEL3, not the slowest site.
E1, E2 and E6 are not run in closed loop; their effects are measured without the LLM
in Phases 3-5 (prediction, strips and strip width).

Open-loop protocol (`tools/open_loop_eval.py`, as `batch_labelling`): one
decision per scenario; Safe@k verifies the LLM's top-k pairs with the other road
users' recorded trajectories as most-likely prediction; Match@k compares them with
the trajectory label (E0: `TrajectoryLabeler` on the lane map; strip experiments:
`StripTrajectoryLabeler`). Safe@3+FS also counts the fail-safe (decelerate,
keep_strips / follow_lane) verified without rules. E1 = no rules, E4 = R_IN1-R_IN5,
E5 = rule priority relaxation, all on the same strip ranking; B1 = the top-1 of the
same ranking without verification (collision = the top-1 is unsafe without rules);
B2 = three distinct random pairs of the available actions, verified as E5.

Closed-loop protocol (`tools/closed_loop_eval.py`): at every step the scenario
is cut at the current time (the others' recorded future, the ego vehicle's simulated
state as initial state) and the unchanged pipeline runs on it; the LLM ranks with
the 5 last executed actions in the prompt; the first verified pair is planned by
`commonroad-reactive-planner` in its driving corridor; the ego vehicle moves one
step. Set-based experiments use h = 8. E3-E5, B1 and B2 use per-type SPOT with
follower responsibility (the Phase 5 configuration). Fail-safe: the corridor of
(decelerate, keep) without rules, else an emergency stop (6 m/s²) along the road.
Collisions are checked with the drivability checker at every step; R_IN1-R_IN5
robustness is monitored on the executed trace (`sandra.india.monitor`).

#### Deviations from the plan, and why

- Rear hits by recorded followers do not end a run. The others replay their
  recordings and cannot react; a first try ended every run at the first hit from
  behind after the ego vehicle braked (all 13 collisions of its first 18 runs). Such
  hits are counted (`rear hits`), the follower leaves the replay and the run goes on;
  a collision with a road user ahead or beside (at fault) ends the run. This is the
  at-fault convention of non-reactive benchmarks such as nuPlan.
- E0 verifies without rules in closed loop. The original R_G1 under set-based
  prediction (`ReachVerifier.parse_traffic_rule`) builds on obstacle 85748, the
  phantom vehicle of highway-env scenarios; on CommonRoad scenarios it raises on
  every verification, and E0 then never verified an action. It uses the original
  default (`use_rules_in_reach = False`); 8 E0 runs that started before the fix
  were run again.
- E0's prompt uses `LaneDescriber`: the original describer raises on
  motorcycles, the most common class in the data.
- R_G robustness (crmonitor) is not reported; the R_IN monitor is applied to
  every experiment, E0 included (the road is Indian whatever the baseline's rules).
- Planner workarounds in the runner (SanDRA unchanged): the planner plans on a
  scenario without road users, because its own collision check rejects every sample
  inside the corridor under set-based occupancies (the corridor already keeps clear
  of them); its worker processes are off (they cannot pickle the corridor); its
  standstill lookahead is capped at h; its rear-axle states are shifted to the
  centre. A first emergency stop along the current heading could leave the road
  (2 of 14 runs); it now brakes along the road. All reported runs use the final code.
- DECELERATE is infeasible below about 0.5 m/s (G(a < -0.2) cannot hold over the
  horizon when the speed cannot fall below 0): reach then raises "A polygon requires
  at least 3 vertices", which the verifier counts as unsafe, which is correct. Near
  standstill the fail-safe is therefore the emergency stop.
- LLM time in the runs is measured with up to 6 requests sharing one GPU; the
  single-request latency is measured separately.
- One repetition per ego in closed loop; ± is the standard deviation over the
  egos, not over repetitions. The LLM variance is measured in open loop.

### Level 1: open loop (`tables/phase7_open_loop.md`)

300 held-out scenarios, 0 errors, 95 % Wilson intervals in brackets.

| Experiment | Safe@1 | Safe@3 | Safe@3+FS | Top-1 | Top-3 |
|---|---|---|---|---|---|
| E0 lane map, original | 96.0 [93, 98] | 98.3 [96, 99] | 98.3 | 26.7 [22, 32] | 65.3 [60, 70] |
| E1 strips, no rules | 97.0 [94, 98] | **100.0** [99, 100] | 100.0 | 17.7 [14, 22] | 38.0 [33, 44] |
| E4 strips, R_IN1-5 strict | 74.7 [69, 79] | 82.3 [78, 86] | 100.0 | 17.7 | 38.0 |
| E5 strips, rule priority | 90.7 [87, 93] | **100.0** [99, 100] | 100.0 | 17.7 | 38.0 |
| B1 unverified top-1 | 97.0 [94, 98] | - | - | 17.7 | - |
| B2 random ranking + E5 | 74.7 [69, 79] | 100.0 [99, 100] | 100.0 | 7.3 [5, 11] | 20.7 [16, 26] |

The trajectory labels verify in 100 % (strip) and 98 % (lane) of the scenarios;
71.5 % of the human strip actions keep all five Indian rules.

- H1 does not hold in open loop. With the others' recorded futures as
  prediction and a 1 s horizon, almost every action of the original SanDRA is safe
  (Safe@3 98.3 %). The protocol cannot show the freezing of lane-based SanDRA on
  lane-less data; that needs set-based prediction (closed loop below, and Phase 3).
- Top-k accuracy is not comparable across maps. The lane map offers 3 lateral
  actions, the strip map 5-8, so Top-3 is 65 % on lanes and 38 % on strips.
- The LLM adds value beyond the verifier (B2): its top-1 is safe in 97.0 % vs
  74.7 % for a random available pair, and matches the human label 2.4× as often
  (Top-1 17.7 vs 7.3 %, Top-3 38.0 vs 20.7 %). Verification makes both 100 % safe
  at k = 3; the LLM needs fewer fallbacks and keeps more rules.
- Strict Indian rules cost 18 pp of Safe@3 (E4, 82.3 %), most in congested
  S3 (78 %). Rule priority (E5) restores 100 % and keeps 4.34 of 5 rules on
  average; a rule is dropped in 17.7 % of the scenarios, convenience rules first
  (R_IN4 and R_IN5 17.7 %, R_IN3 13.0 %, R_IN2 9.3 %, R_IN1 8.0 %).
- Without verification (B1) the top-1 collides with a recorded trajectory in
  3.0 % [2, 6] of the scenarios and breaks an Indian rule in another 22.3 %. With
  rule priority (E5) neither happens: every executed action is collision-free, and
  rules are dropped only when no ranked action keeps them.
- The LLM's actions differ from the humans'. Its top-1 is often a left shift
  (shift_left_1 or shift_left_2 in 34 % of the scenarios), while 82 % of the human labels keep
  their strips. The description of free space on the left may invite this.
- Prompt ablations (100 scenarios; only differences ≥ ~15 pp are resolvable):
  the rule prompt raises Safe@1 under the strict rules from 75 to 84 %; "drive
  aggressively" lowers it to 63 %; "drive cautiously" changes little. Without
  rules all variants are ≥ 96 % safe at k = 1.
- The LLM is not deterministic at the model's default temperature: over three
  queries of the same 50 prompts Safe@1 is 95.3 ± 3.1 % and Top-1 18.0 ± 6.0 %,
  and the top-1 action is the same in all three queries in only 16 % of the
  scenarios.
- Runtime: verification per pair 0.05 s (lane map) and 0.15 s (strip map;
  0.08 s with ≤ 10 road users, 0.24 s with 30-50). The pipeline build (strip
  network, semantic model) takes 3-11 s and grows with the road users.

### Level 2: non-reactive closed loop (`tables/phase7_closed_loop.md`)

80 runs: 78 completed, 2 E3 runs aborted (see below). Mean ± std over the egos;
success with 95 % Wilson intervals; "compliant steps" = steps on which the monitored
robustness is ≥ 0 (or the rule has no target).

| Exp. | Runs | Success | At-fault coll. | Rear hits (runs) | R_IN1 | R_IN2 | R_IN3 | R_IN4 | R_IN5 | Success steps | Distance [m] | Fail-safe |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| E0 | 15 | 100 % [80, 100] | 0 | 18 (6) | 30.0 | 27.7 ± 4.7 | 28.5 ± 5.7 | 30.0 | 16.5 ± 13.5 | 12.9 ± 11.4 | 39.0 ± 25.9 | 35.6 ± 29.1 % |
| E3 | 13 | 100 % [77, 100] | 0 | 20 (9) | 30.0 | 27.1 ± 4.7 | 29.1 ± 3.3 | 30.0 | 20.7 ± 14.0 | 18.0 ± 13.3 | 23.0 ± 18.3 | 22.6 ± 16.2 % |
| E4 (S3) | 5 | 100 % [57, 100] | 0 | 12 (4) | 30.0 | 27.0 ± 3.2 | 30.0 | 30.0 | 24.0 ± 13.4 | 21.2 ± 12.2 | 17.1 ± 3.8 | 24.0 ± 13.8 % |
| E5 | 15 | 100 % [80, 100] | 0 | 23 (11) | 30.0 | 27.5 ± 4.4 | 29.7 ± 1.0 | 30.0 | 18.5 ± 13.8 | 16.5 ± 13.0 | 25.2 ± 19.1 | 24.7 ± 25.8 % |
| B1 | 15 | 100 % [80, 100] | 0 | 23 (10) | 30.0 | 27.9 ± 2.7 | 29.4 ± 1.6 | 30.0 | 19.1 ± 13.5 | 17.3 ± 12.7 | 22.1 ± 11.0 | 16.7 ± 8.5 %* |
| B2 | 15 | 100 % [80, 100] | 0 | 14 (7) | 29.9 ± 0.3 | 28.1 ± 4.6 | 29.7 ± 1.3 | 30.0 | 18.6 ± 13.3 | 16.6 ± 12.7 | 35.8 ± 16.0 | 25.3 ± 17.4 % |

\* B1 is not verified; its "fail-safe" steps are steps where the planner found no
trajectory in the unverified action's corridor (or the LLM failed).

Per setting the fail-safe rate is: E0 26.7 / 31.3 / 48.7 % (S1 / S2 / S3),
E3 24.0 / 22.5 / 20.8 %, E5 44.7 / 8.0 / 21.3 %, E4 (S3) 24.0 %
(`figures/phase7_fail_safe_rate.png`). Paired over the same egos (Wilcoxon):

| Comparison | Fail-safe rate | Distance |
|---|---|---|
| E0 → E3 (13 egos) | −10.3 pp, lower for 8 of 13, p = 0.41 | −18.2 m, shorter for 10 of 13, **p = 0.01** |
| E0 → E5 (15) | −10.9 pp, lower for 10 of 15, p = 0.15 | −13.7 m, p = 0.10 |
| E5 → B2 random (15) | +0.7 pp, p = 0.64 | +10.6 m, longer for 12 of 15, **p = 0.048** |
| E5 → B1 unverified (15) | −8.0 pp, p = 0.47 | −3.1 m, p = 0.89 |

- No at-fault collision in 78 runs (2340 decisions), in every experiment. With 15
  runs per experiment the at-fault collision rate is below 20 % with 95 % confidence
  for each, below 4.7 % pooled over the 78 runs (Wilson).
- Rear hits by followers that cannot react happen in 40-80 % of the runs of
  every experiment (0.9-2.4 per run), most in congested S3 and after braking. They
  come from the non-reactive replay, in which followers cannot brake.
- E0 is the original SanDRA without its rules (see deviations). It is in fail-safe
  most in congested S3 (48.7 %, against 20.8 % for E3 and 21.3 % for E5) and least
  in freer flow, where its lane actions and the default SPOT let it drive further.
- Distance is set by the LLM's caution more than by the verifier: random
  rankings (B2) drive 10.6 m further than E5 with the same verifier, and the LLM's
  executed actions are mostly decelerate (E5 51 % decelerate + keep_strips, 18 %
  decelerate + shift_left_1).
- Rule priority in closed loop: E5 drops rules on 8.3 % of the steps with a
  verified action, the convenience rules R_IN4/R_IN5 with them and the safety rule
  R_IN1 only on 0.3 %.
- Monitored rule compliance is similar across experiments: R_IN1, R_IN3 and R_IN4
  hold on (almost) every step, R_IN2 (lateral clearance) on 27-28 of 30, R_IN5
  (keep left) on only 17-24 of 30: the egos start right of the left half, and the
  robustness of G(R_IN5) is close to 0 (−0.2 to 0.4 m), i.e. they stay near their
  starting strips. E4 (strict rules) keeps R_IN5 best (24.0 steps).
- Runtime: verification of all candidates of a step 0.12 s (E0), 0.26 s (E3),
  0.34 s (E4), 0.55 s (E5 with relaxation); SPOT per step ~0.01-0.1 s. LLM time in the
  runs 28-43 s with up to 6 requests sharing the GPU; one request alone takes
  12.3 ± 1.7 s (strip prompt) and 11.7 ± 1.7 s (lane prompt) on the RTX 4060
  Laptop (paper: 0.67 s for Qwen3 on its hardware).
- Aborts: 2 of 15 E3 runs aborted at step 21 twice (reach-semantic's
  "Buffering polygon failed" after the SPOT prediction; it did not reproduce with the
  recorded ego state, so it depends on the simulated pose). Both were collision-free
  for 21 steps; they are reported as aborted and left out of the table.

### Hypotheses

- H1 (E0 high fail-safe rate, low Safe@k on lane-less data): partly. Open loop
  with recorded futures does not show it (Safe@3 98.3 %). In closed loop with SPOT,
  E0 is in fail-safe on 35.6 % of the steps, the highest of all experiments, and
  48.7 % in congested S3; the difference to E3/E5 is not significant with 15 egos.
- H2 (E3-E5 fewer fail-safes, more distance, no collisions): partly. No
  collisions: yes (0 at fault). Fewer fail-safes: by ~10 pp on average, not
  significant (p = 0.15-0.41). More distance: no, E0 drives further (significant
  for E3), because the LLM on the strip prompt decelerates more often.
- H3 (per-type SPOT ≥ 99 % coverage with smaller occupancies): holds, from
  Phase 2/3 (99.7 % of steps covered without M3; Phase 4/5 corrections).
- H4 (E5 fewer fail-safes than E4 in S3): weakly. 21.3 % vs 24.0 % over 5 egos;
  not significant. In open loop the effect is large: Safe@3 78 % (E4) vs 100 % (E5)
  in S3.
- **H5 (B1 has collisions or rule violations that E5 does not): open loop yes,
  closed loop no.** Open loop: B1's top-1 collides in 3.0 % and breaks a rule in
  22.3 % of the scenarios; E5's executed action never collides. Closed loop: no
  at-fault collision for B1 either, and similar monitored compliance. The LLM's
  cautious actions (mostly decelerate) plus a planner in the action's corridor were
  enough in these 15 runs; the closed loop is too small to show rare failures.

### Extension metrics

| Metric | Result | Source |
|---|---|---|
| Prediction coverage per class | per-type SPOT 99.7 % of steps (no M3) | Phase 2/3, `tables/phase2_coverage.md`, `phase3_setbased.md` |
| Occupancy area | per class in `figures/phase2_coverage.png` | Phase 2 |
| False acceptances | 0 at-fault collisions in 2340 closed-loop decisions; 0 unsafe labels under most-likely | Phase 6, Phase 7 |
| Verification time vs road users / strips | 0.08 s (≤ 10 road users) to 0.24 s (30-50) per pair, open loop; `figures/phase7_open_loop_runtime.png`, `phase7_runtime_vs_obstacles.png` | Phase 7 |
| Rule relaxation | open loop: rule dropped in 17.7 % of the scenarios (R_IN4/5 17.7 %, R_IN1 8.0 %); closed loop: 8.3 % of verified steps | Phase 7 |
| Action distribution | open loop top-1: left shifts 34 %, keep_strips 60 %; closed loop executed: decelerate 50-60 % | Phase 7 |
| Strip width (E6) | 0.7 / 1 / 1.5 m: per-type 66.7 / 70.0 / 68.3 % not frozen | Phase 4 (corrected) |

## Level 3 pilot: reactive traffic (SUMO)

The closed loop of Phase 7 with SUMO's sublane model driving the other road
users instead of the replay, so they react to the ego vehicle
(`sandra/india/sumo_traffic.py`, `tools/closed_loop_eval.py --traffic sumo`).
A pilot: DEL4, E0 and E5, the 3 DEL4 ego vehicles of Phase 7, one run each,
30 decisions of 0.2 s, qwen3:8b. Every road user starts at its recorded
position and speed; afterwards SUMO drives it.

![Ego 1: E0 above, E5 below](figures/level3_pilot_ego1.gif)

### Realism of the traffic (`tools/sumo_realism.py`)

SUMO drives everybody (no SanDRA) and is compared with the recording over
8.8 s. Parameters were chosen from 160 random sets on 16 DEL4 scenarios of
the calibration split (IDM car following; fewest steps beyond the class
limits, score within 0.01 of the best) and checked on 60 held-out ones.
Score: mean Wasserstein distance over five quantities, in recorded standard
deviations.

| Held-out, p5 / p50 / p95 | SUMO | Recording |
|---|---|---|
| Speed [m/s] | 1.10 / 9.66 / 13.39 | 3.77 / 9.60 / 13.31 |
| Longitudinal acceleration [m/s²] | -0.95 / 0.05 / 0.72 | -1.00 / 0.00 / 0.82 |
| Gap to the leader [m] | 1.72 / 11.89 / 34.68 | 1.99 / 12.37 / 34.04 |
| Lateral gap to neighbours [m] | 0.28 / 1.41 / 4.24 | 0.12 / 1.22 / 4.24 |
| Lateral speed [m/s] | 0.00 / 0.00 / 0.48 | 0.00 / 0.11 / 0.49 |

Score 0.233 (Krauss with SUMO-like default gaps: 0.382). Mean position error
after 6 s: 5.1 m along and 0.53 m across the road. Weak points: the slowest
road users are too slow, and real drivers drift sideways all the time while
SUMO's keep their lateral position. Each desired speed is taken from the road
user's own recording, so the speed match is not an independent test.

### Closed loop

| Ego | Exp. | Fail-safe steps, SUMO (replay) | Distance [m] | Rear hits | At-fault collisions |
|---|---|---|---|---|---|
| 1 (`4358`) | E0 | 7 (2) | 42.6 (50.5) | 0 (0) | 0 (0) |
| 1 | E5 | 8 (2) | 14.2 (13.4) | 0 (1) | 0 (0) |
| 2 (`5352`) | E0 | 30 (26) | 1.7 (2.5) | 0 (4) | 0 (0) |
| 2 | E5 | 27 (23) | 2.4 (3.2) | 0 (4) | 0 (0) |
| 3 (`6339`) | E0 | 4 (5) | 68.3 (68.0) | 0 (0) | 0 (0) |
| 3 | E5 | 3 (4) | 26.4 (33.1) | 0 (1) | 0 (0) |
| Total / mean | E0 | 41 (33) of 90 | 37.5 (40.3) | 0 (4) | 0 (0) |
| Total / mean | E5 | 38 (29) of 90 | 14.3 (16.6) | 0 (6) | 0 (0) |

- The rear hits disappear: 0 instead of 10 on the same egos. They came from
  the replay, as assumed in Phase 7.
- Fail-safe rates do not improve with reactive traffic (E0 46 %, E5 42 %).
- E5 drives less than half as far as E0, as in Phase 7. Nearly all of its
  executed actions are decelerate, and all 3 E5 runs end at a standstill
  (E0: 2 of 3).
- Once the ego vehicle stands in dense traffic (ego 2) it stays in fail-safe,
  even when the road ahead clears.
- Road users exceed the p99 limits that SPOT assumes on 9.6 % (E0) and 11.8 %
  (E5) of the road-user steps, against 3.9 % without a blocking ego vehicle.
  Most are drivers braking hard. The safety guarantee assumes the limits, so
  it does not formally cover those steps.
- 3 egos with one run each and a non-deterministic LLM show that the
  simulation works. They do not support a comparison of E0 and E5.

Reproduce: `scripts/setup/07_sumo_optional.sh`, then `make level3` (about
25 min on the RTX 4060 Laptop); videos in `outputs/level3/`.
