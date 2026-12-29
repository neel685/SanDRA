# Changelog

All notable changes to this fork are documented here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/).

## [Unreleased: lane-less India extension]

### Changed
- Documentation prose (README section, SETUP, DEVLOG, RESULTS, CHANGELOG,
  data README, manual) reworded in plainer language: no dashes as
  connectors, no bold lead-ins on list items, contrasts and summary lines
  replaced by direct statements. Numbers, code and commands are unchanged.
- `data/README.md` now lists `limits.json` among the committed files.
- `COMMONROAD_REACH_SEMANTIC_ROOT` is read from the environment variable of
  the same name, falling back to the original hard-coded path.
- `ollama` client requirement raised from `~0.4.7` to `>=0.5,<0.7`, the
  first versions that accept the `think` argument.

### Fixed
- With `use_strips`, reach-semantic's lanelet regions are no longer shrunk
  by 5 cm (`buffer_polygon = 0`): on 1 m strips the 10 cm holes between
  regions could hold the ego vehicle's initial position, which then lay in
  no lanelet and failed every lateral formula (5 % of held-out scenarios).
- IIT Delhi conversion drops 7 samples (0.7 s) at both ends of every track
  piece (`--trim`). There the smoothing is least reliable and the tracker's
  box is cut at the edge of the camera view, which appeared as braking of up
  to 11 m/s² just before vehicles left the view. The calibration uses the
  same trimming.
- Strip actions keep the ego footprint within their strip set
  (`SanDRAConfiguration.strip_containment`, default on). reach-semantic's
  `InLanelet_i` holds as soon as the footprint touches strip i, so the
  Phase 4 disjunctions were satisfied by any trajectory that touched one
  strip of the set: a car spanning strips 3-5 satisfied SHIFT_LEFT_2
  ([5, 6, 7]) without moving, together with KEEP_STRIPS. The formulas now
  forbid every strip outside the set (`!InLanelet_j`); ENTER_GAP uses the
  gap's strips, and a shift clipped at the road edge to less than the ego
  width is not available. `strip_containment = False` restores the Phase 4
  encoding.
- Follower responsibility no longer aborts the process: cutting followers'
  SPOT occupancies left slivers about 1 µm wide (and polygons inside geometry
  collections were lost), which reach-semantic's collision checker failed to
  buffer (`std::logic_error`, process terminated). Clipped occupancies are now
  cleaned by a 1 mm opening, and every polygon part is kept.

### Added
- Level 3 pilot, reactive closed loop: `sandra/india/sumo_traffic.py` (SUMO's
  sublane model drives the other road users from their recorded start),
  `tools/closed_loop_eval.py --traffic {replay,sumo}` (default `replay`, as
  before) and `--sites`, `tools/sumo_realism.py` (driver parameters and
  comparison with the recordings), `tools/render_run.py` (MP4/GIF of the
  runs), `requirements/sumo-optional.txt`, `scripts/setup/07_sumo_optional.sh`,
  `make level3`, tests and results.
- Setup tooling, so the repository can be set up without the author's
  machine: `scripts/setup/` (system packages, `.venv` from
  `requirements/lock.txt`, Spot 2.11.6, commonroad-reach-semantic and SPOT
  at the pinned commits, Ollama, optional crmonitor), `scripts/env.sh`
  (replaces the local `deps/env.sh`), `scripts/check_setup.py`,
  `scripts/run_tests.sh` (one pytest process per file), one reproduction
  script per phase in `scripts/reproduce/`, and a top-level `Makefile`.
- `requirements/lock.txt`: exact package versions of every result;
  `requirements/crmonitor-optional.txt` for the Phase 0 rule monitor.
- `docs/india/SETUP.md`: setup from a fresh machine, data placement,
  reproduction per phase, troubleshooting.
- `docs/manual/`: LaTeX manual with PDF (76 pages): glossary of every
  codename, background, original SanDRA, design, one chapter per phase,
  catalogue of 56 bugs and pitfalls, setup, code reference, status and
  future work; `make manual` rebuilds it.
- README section for the fork with links, contributions and repository map.
- RESULTS: the paper's DiLu row (cited, not re-run) in the Phase 0 table, and
  a note that S3 = DEL3 is the plan's choice, not the slowest site.
- Git-ignore rules for datasets (`data/`), model weights and local settings;
  `data/calibration/limits.json` (aggregate statistics, no raw data) is
  tracked.
- `data/README.md` describing where each dataset goes.
- `docs/india/DEVLOG.md` development log.
- `SanDRAConfiguration.ollama_think` (default `None`, Ollama's own default)
  to switch Qwen3 reasoning off for local runs, and
  `SanDRAConfiguration.llm_timeout` (default 30 s, as before) for the
  per-call timeout of the offline LLM path.
- Golden-output regression test of the original pipeline
  (`test/india/test_regression_original.py`, `tools/golden_output.py`).
- `tools/run_commonroad.py`: one SanDRA decision on a single CommonRoad
  scenario with the model and prediction mode given on the command line.
- `tools/run_highenv_batch.py`: resumable runner for a subset of the
  highway-env grid of `highwayenv_run.py`, writing results in the layout the
  `experiments/` scripts expect.
- `tools/analyze_highenv.py`: closed-loop metrics per configuration in the
  layout of Table IV (success, collision-free steps, R_G1-R_G3 and
  all-rule compliant steps per run, distance, fail-safe share), plus top-1
  verified share and runtime, following the `experiments/` scripts, for any
  result directory and model, using the current crmonitor API.
- `docs/india/RESULTS.md` with the Phase 0 reproduction of Table IV,
  setting 1, and the per-run values in `docs/india/tables/`.
- `sandra/india/road.py`: straight-road maps for lane-less traffic, a strip
  map (N equal strips, one lanelet each, with left/right adjacency) and a
  lane map (about 3.5 m lanes) of the same road, and the strips a footprint
  occupies.
- `tools/convert_iitd.py` and `sandra/india/iitd.py`: IIT Delhi UAV CSV to
  CommonRoad scenarios on a strip map and a lane map of the same road
  (carriageway selection, road-axis alignment, Savitzky-Golay smoothing,
  resampling to any Δt, ego vehicle and goal as in the MONA scenarios), with
  a `.meta.json` per scenario holding obstacle classes and the auto IDs.
- `data/calibration/class_map.yaml`: configurable vehicle classes (dataset
  type, CommonRoad type, SPOT class, everyday name, default footprint).
- `sandra/india/iitd_sites.yaml`: carriageway band and travel direction per
  IIT Delhi site.
- `use_class_size` in `class_map.yaml`: use the class footprint even when the
  CSV has a size; set for autos (1.3 m x 2.65 m instead of the CSV's
  1.0 m x 2.5 m) and buses (2.6 m x 12 m instead of 4.0 m x 12.5 m).
- `tools/plot_iitd_sites.py`: raw positions, carriageway bands and the
  estimated roads of the IIT Delhi sites
  (`docs/india/figures/phase1_sites_raw.png`).
- `tools/feasibility_india.py`: verifies every action pair of original
  SanDRA on a converted scenario (strip and lane map, most-likely and SPOT
  prediction), with timings and a figure of the map, reachable set and SPOT
  occupancy.
- `docs/india/RESULTS.md`, Phase 1: converted sites and the feasibility
  gate on DEL_2 (`docs/india/tables/phase1_*`, `docs/india/figures/`).
- `tools/calibrate_limits.py` and `data/calibration/limits.json`: per-class
  speed and acceleration limits (95th/99th/99.5th percentile) from the
  IIT Delhi data, with sample sizes, flags for classes with too little data
  and the SPOT limits per level (`docs/india/tables/phase2_calibration*`).
- `sandra/india/spot_limits.py`: SPOT update maps, original SanDRA's shared
  setting and per-obstacle maps from the calibrated per-class limits
  (lane changes allowed per class, SPOT's safe-distance abstraction M3
  optional).
- `tools/coverage_test.py`: coverage of SPOT occupancy (share of recorded
  footprints inside the predicted occupancy), mean occupancy area and SPOT
  runtime on held-out data, per configuration, class and site;
  `tools/plot_coverage.py` draws it (`docs/india/figures/phase2_coverage.png`,
  `docs/india/tables/phase2_coverage*.md`).
- Per-type set-based prediction in `ReachVerifier.verify_sonia`, behind
  `SanDRAConfiguration.spot_per_type` (default `False`, original
  behaviour). New options `limits_file`, `spot_limit_level`,
  `spot_safe_distance` and `spot_entry_zone`. Obstacles get their class's
  calibrated SPOT limits (autos via the scenario's side table), lane changes
  are allowed and SPOT's M3 is off; only obstacles that can reach the ego
  vehicle within the horizon are predicted; phantoms cover the unobserved
  road start for vehicles that appear later (`sandra/india/set_based.py`).
- Strip actions (`StripLateralAction`: KEEP_STRIPS, SHIFT_LEFT_k /
  SHIFT_RIGHT_k, ENTER_GAP) with LTLf templates in `ActionLTL`,
  `EgoStripNetwork` (occupied strips, shifted sets, free gaps) and their
  translation to InLanelet disjunctions in `ReachVerifier.parse_action`;
  options `use_strips`, `strip_width`, `max_shift_k` (defaults: lane
  actions as before); `sandra/india/pipeline.py` builds the pipeline with
  the strip network.
- `tools/setbased_eval.py`: set-based verification of all action pairs on
  held-out scenarios per map and SPOT setting, with ablation options
  (`docs/india/tables/phase3_setbased*.md`); `docs/india/RESULTS.md`,
  Phase 3.
- `sandra.rules.IndianRule`: rules R_IN1-R_IN5 for lane-less Indian traffic
  (safe distance, lateral clearance, speed limit, overtake on the right,
  keep left) with their source clauses of the Motor Vehicles (Driving)
  Regulations, 2017, priority classes (safety / convenience) and
  `relaxation_order`. The clauses are marked UNVERIFIED: only an unverified
  copy of the regulations could be retrieved. `InterstateRule` is unchanged.
- Verification of R_IN1-R_IN5 behind `SanDRAConfiguration.rule_set =
  "india"` (default `"interstate"`: R_G1-R_G3 as before), with
  `india_speed_limit`, `india_left_portion`, `rule_target_range` and
  `rule_max_targets` (`sandra/india/rules.py`). Targets are strip-aware: the
  leader overlaps one of the ego vehicle's strips, vehicles to pass are
  slower vehicles ahead or beside. R_IN1, R_IN4 and R_IN5 are LTLf formulas;
  R_IN2 widens the road users' footprints by the calibrated clearance and
  R_IN3 caps the ego vehicle's speed, both as configuration changes like
  R_G2. New reach-semantic predicates `IndBehind_V`, `IndLeftOf_V`,
  `IndRightOf_V` and `IndSafeDistance_V` (`sandra/india/predicates.py`,
  registered at run time) replace the C++ Behind_V / SafeDistance_V, whose
  longitudinal frame is offset by the reference-path extension and whose
  safe distance uses the action-restricted deceleration. Under per-type
  SPOT the rule targets are constant-velocity "rule ghosts".
- `SanDRAConfiguration.india_speed_decelerate` (default on, only with
  `rule_set = "india"`): an ego vehicle already above the speed limit at the
  initial time keeps R_IN3 by decelerating (largest acceleration below 0),
  instead of violating it with every action. With the flag off R_IN3 is as
  first evaluated in Phase 5.
- `SanDRAConfiguration.follower_responsible` (default off): road users fully
  behind the ego vehicle at the initial time, including entry phantoms, are
  responsible for not hitting it (17(1), 14(1)). Their predicted occupancy
  is cut out of the band of the ego vehicle's current strips; moving into
  their possible positions stays unsafe.
- Rule priority relaxation behind `SanDRAConfiguration.rule_priority`
  (default off): `ReachVerifier.verify_with_priority` verifies all
  candidates with all rules and, while none is safe, drops the next rule of
  `relaxation_order` (convenience first, then safety in reverse order);
  collision freedom is never dropped. The log records the rules active at
  each step and the rule dropped next. The decider uses it for its ranking
  and records the dropped rules (`dropped-rules`).
- `tools/calibrate_clearance.py` and the `lateral_clearance` entry of
  `data/calibration/limits.json`: lateral clearance d(v, type) that car
  drivers keep to the nearest road user beside them (p5 per speed bin and
  neighbour class, IIT Delhi training split), for rule R_IN2
  (`docs/india/tables/phase5_clearance.md`).
- Strip describer behind `SanDRAConfiguration.describer_mode = "strip"`
  (default `"lane"`: `CommonRoadDescriber` as before;
  `sandra/india/describer.py`). Road users are named by everyday type
  (two-wheeler, auto, bus, from the class map) and described by their strips
  relative to the ego vehicle, the longitudinal gap and the closing speed;
  the ego description gives its strips and the free gaps, and each strip
  action is explained with its strips. Only road users on the road at the
  current step are described, nearest first (`describer_max_road_users`,
  15), with a time-to-collision along the road for those sharing a strip.
  The output schema is unchanged. With `rule_set = "india"` the traffic-rule
  prompt (both describer modes) lists R_IN1-R_IN5 with the speed limit and the
  calibrated clearances at the ego vehicle's speed.
- The decider accepts strip actions in the LLM's ranking when `use_strips` is
  on (`Decider._lateral_action`); lane maps parse only lane actions, as before.
- `sandra.labeler.StripTrajectoryLabeler`: labels a recorded trajectory with
  a (longitudinal, strip) action pair, the ground truth for top-k accuracy on
  strip maps. The strip action formulas are evaluated on the recorded
  footprints over the verification horizon with the verifier's containment
  meaning; KEEP_STRIPS, then the smallest shift, then ENTER_GAP if several
  hold (all are listed). `TrajectoryLabeler` is unchanged.
- `tools/containment_cost.py`: verification time of the strip action
  encodings (`strip_containment` on/off), alternating per pair.
- `tools/label_eval.py`: strip action labels of the recorded ego trajectories
  of the held-out scenarios and whether the labelled pair verifies, per
  setting (`docs/india/tables/phase6_labels.md`).
- `tools/rules_eval.py`: R_IN1-R_IN5 one by one and in the cumulative sets
  of rule priority relaxation, with and without follower responsibility, on
  held-out scenarios (`docs/india/tables/phase5_rules_eval.md`). Every
  scenario and setting runs in a child process, so a C++ abort of
  reach-semantic is recorded as an error and the batch goes on.
  `--strict-speed` evaluates R_IN3 without `india_speed_decelerate`;
  `--from-csv` (also in `tools/strip_eval.py`, with `--slice`) builds the
  table from runs split by site or scenario range.
- `tools/strip_eval.py`: strip actions against lane actions on held-out
  scenarios per map, prediction and strip width
  (`docs/india/tables/phase4_strip_eval*.md`); `docs/india/RESULTS.md`,
  Phase 4.
- `sandra.india.describer.LaneDescriber`: `CommonRoadDescriber` for the lane
  map of converted Indian scenarios (baseline E0). The original raises on
  motorcycles; they are described like the other vehicles. Everything else
  is inherited, and `CommonRoadDescriber` is unchanged.
- `sandra.india.monitor.RuleMonitor`: robustness of R_IN1-R_IN5 at one step
  of an executed trajectory, in the strip frame (gap to the leader minus the
  safe distance, lateral gap minus the calibrated clearance, speed limit
  minus speed, passing side, distance to the keep-left portion). The
  robustness of G(rule) over a run is the minimum over its steps.
- `tools/open_loop_eval.py`: open-loop evaluation (Phase 7, Level 1) on
  held-out scenarios converted with dt = 0.04 s (h = 25, k = 3, the MONA
  protocol of `batch_labelling`). Three resumable stages: `prepare` (prompts
  of every prompt variant and the trajectory labels on both maps), `llm`
  (parallel worker processes, repetitions) and `verify` (one row per
  scenario, experiment and repetition with `Safe_Top1`, `Safe_TopK`,
  `Match_Top1`, `Match_TopK`, plus `Safe_TopK_FS`). Experiments E0, E1, E4,
  E5, B1, B2 and the prompt ablations; each scenario runs in a child process.
  Verification rows are kept as JSON lines (`open_loop_rows.jsonl`), from
  which `open_loop.csv` is written.
- `tools/closed_loop_eval.py`: non-reactive closed-loop evaluation (Phase 7,
  Level 2). The ego vehicle executes SanDRA decisions through
  `sandra.commonroad.plan.ReactivePlanner` in the driving corridor of the
  verified action; the other road users replay their recordings (dt = 0.2 s,
  30 decisions, k = 3, 5 past actions, h = 8 under set-based prediction). At
  every step the scenario is cut at the current time, the pipeline is built
  on it, and collisions are checked with the drivability checker. A
  collision with a road user ahead or beside ends the run; a recorded
  follower that runs into the ego vehicle from behind is logged and taken out
  of the replay. Fail-safe: the corridor of (decelerate, keep), else
  emergency braking along the road with the footprint kept within the road
  edges. Experiments E0, E3, E4, E5, B1 (unverified) and B2
  (random ranking); R_IN robustness is monitored for all of them. E0 verifies
  without rules: the original R_G1 under set-based prediction needs
  highway-env's phantom vehicle (id 85748) and raises on other scenarios. The
  planner's own collision check (which rejects samples inside the corridor
  under set-based occupancies), its worker processes (which cannot pickle
  the corridor) and its 10-step standstill lookahead (beyond h = 8) are
  bypassed; its rear-axle states are shifted to the vehicle centre.
- `experiments/india_open_loop_analysis.py` and
  `experiments/india_closed_loop_analysis.py`: Phase 7 tables (rates with
  95 % Wilson intervals; closed loop in the format of the paper's Table IV,
  mean ± std over runs) and figures.
- `tools/plot_reach_example.py`: a strip map with the reachable sets of
  strip actions under per-type SPOT (`docs/india/figures/phase7_reach_example.png`).
- `docs/india/tables/phase7_open_loop.md` and
  `docs/india/figures/phase7_open_loop_runtime.png`: open-loop results on 300
  held-out scenarios (qwen3:8b), with the prompt ablations on 100 and the LLM
  variance on 50.
- `docs/india/tables/phase7_closed_loop.md` (with the per-run
  `phase7_closed_loop_runs.csv`), `docs/india/figures/phase7_fail_safe_rate.png`
  and `phase7_runtime_vs_obstacles.png`: closed-loop results of E0, E3, E5, B1,
  B2 (15 runs each) and E4 (5 runs, S3). The closed-loop analysis counts
  dropped rules on the steps with a verified action only.
- `docs/india/RESULTS.md`, Phase 7: setup, deviations, open- and closed-loop
  results, hypotheses H1-H5 and the extension metrics; `docs/india/DEVLOG.md`,
  2026-12-03.
