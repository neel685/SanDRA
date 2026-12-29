# Development log: lane-less India extension

## 2026-11-30: Phase 0 start

#### Changed
- Forked `CommonRoad/SanDRA` to `neel685/SanDRA`; branch
  `feature/laneless-india` from `develop` (`bb704f4`). Push URL of
  `upstream` set to `DISABLE` so nothing can be pushed there by accident.
- `sandra/config.py`: `COMMONROAD_REACH_SEMANTIC_ROOT` reads the env var.
- `.gitignore`: `data/` (except README and class map), weights, local
  settings. Upstream already ignores `results*/`, so committed result
  summaries go to `docs/india/` instead of `results/`.

#### Environment
- WSL2 Ubuntu 22.04, Python 3.10.12, g++-10 10.5.0, CMake 3.22.1,
  Boost 1.74, Poetry 2.5.2, Ollama 0.40.19.

#### Deviations from the plan
- `pytest` is not a declared dependency of upstream (`pyproject.toml` only
  has `coverage` in the optional test group).
- `poetry.lock` is stale against `pyproject.toml`, and `poetry lock` was not
  run, so the lock stays as upstream has it. Dependencies were installed
  with pip into `.venv` at the versions pinned in `poetry.lock`. Not in
  the lock and added by hand: `commonroad-prediction` 0.1.1 (0.1.2 needs
  `commonroad-drivability-checker>=2025.1`, which conflicts with the
  locked 2024.2), `psutil` 6.1.1, `ollama`, `line_profiler_pycharm`.
- pypi.org is very slow from this WSL network, so wheels came from the
  Tencent and Aliyun PyPI mirrors. Every file's sha256 was checked against
  `poetry.lock` or the pypi.org JSON API before an offline
  `pip install --no-index --no-deps`.
- Spot 2.11.6 (LTL library) is built from source into `~/.local`; `.venv`
  sees its Python bindings through a `.pth` file.
- `commonroad-reach-semantic` (`0903148`) and `spot-sonia` (`1e20d8a`) are
  cloned and built in `~/BTech_Project/deps/`, outside the repo.
  - The reach-semantic build needs `cmake>=3.24`, so pip's build isolation
    pulled CMake 4, which needs `CMAKE_POLICY_VERSION_MINIMUM=3.5` for the
    bundled third-party CMake files.
  - Building with 20 jobs ran out of memory (`cc1plus` killed);
    `CMAKE_BUILD_PARALLEL_LEVEL=4` works.
- `deps/env.sh` sets the compiler (g++-10), the `~/.local` paths,
  `COMMONROAD_REACH_SEMANTIC_ROOT` and `MPLBACKEND=Agg`.

## 2026-11-30: Phase 0: local LLM

- The local model is `qwen3:8b` through Ollama 0.40.19 on an RTX 4060 Laptop
  GPU (8 GB). The SanDRA prompt is about 2,400 tokens.
- With Qwen3's default reasoning, one decision took about 135 s (about 16k
  characters of thinking), so a 31-step episode would take over an hour.
  `think=False` gives schema-valid rankings in 11-20 s per call.
  - A custom Modelfile template that strips the thinking tags broke
    Ollama's JSON-grammar output, so it was dropped.
  - Instead, `SanDRAConfiguration.ollama_think` (default `None`, request
    unchanged) passes `think` through to `ollama.chat`.
- `SanDRAConfiguration.llm_timeout` (default 30 s, the old hard-coded value)
  exposes the SIGALRM timeout. Local runs use 90 s, because a cold model
  load takes ~20 s.
- The `ollama` Python client is raised from `~0.4.7` to `>=0.5,<0.7`
  (0.6.3 installed); `think` arrived in 0.5.
- If another program holds the GPU (a game, for example), calls slow down
  enough to hit the timeout. Long batches need an idle GPU.

## 2026-11-30: Phase 0: acceptance checks

1. Test suite (`pytest test/`): 14 passed, 6 failed. All 6 failures
come from upstream and are unrelated to this setup:
- `test_highenv_decider.py` (4 tests): `HighEnvDecider.configure([4213])`
  passes a list where the current signature expects a
  `SanDRAConfiguration`, which raises AttributeError in `configure`.
- `test_verifier.py::test_verification_sonia`: calls `verify_sonia([STOP])`,
  but `verify_sonia` now requires a `rules` argument (TypeError).
- `test_verifier.py::test_reactive_planning`: for STOP the reactive planner
  samples zero trajectories (desired velocity 0.05 m/s) and returns `None`,
  so `visualize` raises AttributeError on `None.state_list`.

The new regression test `test/india/test_regression_original.py`
(2 tests) passes.

`test/test_verifier.py` calls `matplotlib.use("TkAgg")` at import. pytest
imports all test modules before running any, so in one `pytest test/` run
every later `plt.show()` (for example in `test_road_network.py`) opens a
Tk window and blocks until it is closed. Run the suite in two processes,
which gives the same 14 passed / 6 failed:
`pytest test/ --ignore=test/test_verifier.py`, then
`pytest test/test_verifier.py`.

2. CommonRoad case study (`tools/run_commonroad.py`, which builds the
same pipeline as `commonroad_run.py`) on `DEU_Goeppingen-37_1_T-4`,
`qwen3:8b` with `think=False`:
- Most-likely prediction (h=15): ranking (decelerate, right),
  (stop, follow_lane), (keep, right). The first choice was verified safe;
  13.8 s in total.
- Set-based prediction / SPOT (h=8): ranking (decelerate, follow_lane),
  (decelerate, right), (stop, follow_lane). The first choice was verified
  safe; 13.2 s.
- Without an LLM (golden file), every follow-lane and right-change pair is
  safe in both modes. Every left-change pair raises AssertionError, because
  the left lane runs in the opposite direction.

3. highway-env setting 1: see `docs/india/RESULTS.md`.

#### Pre-existing upstream behaviour observed (not changed)
- `retries` in `llm.get_structured_response` is never decremented, so a
  model that keeps returning invalid JSON is retried forever.
- The describer prints `Failed to compute curvilinear distance: not enough
  values to unpack` for some obstacles, in Goeppingen and in highway-env.
- Runs write the converted highway-env scenario to
  `scenarios/ZAM_Sandra-<seed>_1_T-1.xml`, which upstream git-ignores.
- With rules in the reachability analysis, seed 4213 step 0 is unsafe for
  every action, because the ego starts at 25 m/s about 6.3 m (bumper to
  bumper) behind vehicle 6. The 0.3 s reaction-time term of the safe
  distance alone is 7.5 m, so `G(SafeDistance_V6)` cannot hold. SanDRA falls
  back to (decelerate, follow_lane), as designed.
- `experiments/` scripts hard-code `/home/liny/...`, `gpt-4o` and a
  `<seed>/run-*/` layout, and import `crmonitor.evaluation.evaluation.RuleEvaluator`.
  That class is absent from the current crmonitor release
  (`commonroad-stl-monitor` 2025.1.1, which has `OfflineRuleEvaluator`).
  `tools/analyze_highenv.py` reimplements their metrics with the new API;
  the scripts are unchanged.
- `commonroad-stl-monitor` 2025.1.1 requires
  `commonroad-drivability-checker>=2025.1` (conflicts with the lock) plus
  torch, gpytorch and shap.
  - It is installed with `--no-deps` into `deps/crmonitor-site/` and used
    only through `PYTHONPATH` by the analysis.
  - Alongside it: CPU-only torch 2.7.1, gpytorch 1.14, shap 0.48.0,
    `commonroad-clcs` 2025.2.0 and their dependencies, all hash-checked.
  - `.venv` is unchanged by this.

## 2026-12-01: Phase 0: highway-env setting 1 batch

- 40 runs (10 seeds × most-likely/set-based × rules off/on), `qwen3:8b`,
  all finished with no errors and no LLM timeouts. Results in `RESULTS.md`.
- Crash 1 (fixed): the first batch died after 5 runs (00:10 IST) with
  `X Error ... BadRROutput (RANDR)`.
  - highway-env renders through pygame, which had opened the WSLg X
    display; a display change (likely the screen turning off) killed the
    process.
  - Batches now run headless: `SDL_VIDEODRIVER=dummy` (added to
    `deps/env.sh`) and no `DISPLAY`. Videos and frames are still produced.
- Monitoring bug (fixed): the waiter used `pgrep -f`, which matched its
  own command line, so the crash went unnoticed for about 10 h. Waiters now
  watch the process id.
- Speed-up: Ollama runs with `OLLAMA_NUM_PARALLEL=2` (systemd drop-in
  `/etc/systemd/system/ollama.service.d/parallel.conf`).
  - Two concurrent calls took 15.4 s against 25.8 s in sequence (1.67×);
    VRAM use was 6.6 GB of 8 GB.
  - The last 33 runs ran as two workers on disjoint seed sets, finishing in
    about 2 h instead of about 4.
  - Seeds must not be shared between workers: each run rewrites
    `scenarios/ZAM_Sandra-<seed>_1_T-1.xml`.
- Rule monitoring: in 4 recordings vehicle 24 leaves and re-enters the
  observed area, so its trajectory has a gap and crmonitor's `World`
  rejects it. `tools/analyze_highenv.py` now splits such vehicles into
  contiguous pieces.
- The local model drives more cautiously than GPT-4o: without rules it
  ranks decelerate first in 33-37 % of steps. Distances are 12-28 m below
  Table IV, while the safety and rule metrics agree.

## 2026-12-01: Phase 1: IIT Delhi converter

- Data: all five Zenodo releases of the IIT Delhi data downloaded with
  their MD5 sums checked (DEL_2 495 MB, DEL_3 215 MB, DEL_4, DEL_5, NDA_1/2;
  about 810 MB). Layout in `data/README.md`.
- The data differs from the plan:
  - 10 Hz (Δt ≈ 0.1 s), not 30 fps.
  - Classes: Car, Motorcycle (M2W), Tuk-Tuk (M3W), Medium Vehicle (LCV),
    Bus, Heavy Vehicle (HCV), and also Bicycle and Pedestrian
    (2-44 and 2-39 tracks per site). The class table is in
    `data/calibration/class_map.yaml`.
  - Vehicle sizes are fixed per class (Data from Sky boxes), not measured:
    e.g. car 2.0 × 5.0 m, two-wheeler and auto both 1.0 × 2.5 m, bus
    4.0 × 12.5 m. A bus is in reality about 2.6 m wide; the auto is too
    narrow. DEL_4/DEL_5 have no size or angle columns; the converter
    uses the same class boxes there. `dimensions_source: class_map`
    switches all sites to the class-map sizes.
  - Two CSV layouts: DEL_2/DEL_3/NDA with `;`, sizes and heading;
    DEL_4/DEL_5 with `,` and neither.
  - Each CSV holds several roads (carriageways in both directions, service
    roads, ramps). The carriageway is chosen with a lateral band per site in
    `sandra/india/iitd_sites.yaml`, read off `figures/phase1_sites_raw.png`.
  - Congestion: DEL_2 is the congested site (mean 14 km/h); DEL_3 is near
    free flow (32 km/h). The plan's settings table (S3 = DEL_3 congested)
    needs revising in Phase 7.
- Smoothing: the CSV positions are already smooth (Savitzky-Golay
  residual p99 under 3 cm for windows up to 1.5 s), but accelerations from
  them have long tails (p99.9 of |a_lon| about 11 m/s² at 0.5 s windows).
  Chosen: Savitzky-Golay, window 15 samples (1.5 s), cubic. It cuts the
  p99.9 to 10.1 m/s², keeps p99 at 3.1 m/s² (CSV: 2.7) and changes speed by
  at most ±0.22 m/s (p1/p99) against the CSV speed. Speed, heading and
  accelerations are derivatives of the smoothed positions; the heading is
  held while the speed is below 0.5 m/s. Phase 2 revisits the window for
  the calibration.
- Road axis: PCA of the positions of vehicles travelling along the
  carriageway. The CSV x axis is within 0.6° of the road axis at every
  site, but the rotation still matters: 0.5° over 176 m is 1.5 m sideways.
- Scenario names: the plan's `IND_<site>-<seq>_T-<t>` is not a valid
  CommonRoad benchmark ID (the configuration id is missing; CommonRoad
  rewrites it to `ZAM_...`). Used the MONA pattern instead:
  `IND_<site>-<carriageway>_<ego track>_T-<frame>`, with the frame counted
  from 1 because CommonRoad prediction ids start at 1 (`T-0` is read back
  as `T-1`).
- MONA conventions kept: all obstacles from step 0; the ego vehicle
  stays in the scenario as an obstacle (the verifier removes it); goal =
  4 m × 3 m rectangle at the recorded state of the goal step, ±2.5 m/s,
  ±0.2 rad.
- Performance: with a vertex every 2 m the verifier took 63 s to build
  on a 152-vehicle scenario. reach-semantic plans a route per obstacle,
  and `Lanelet.__eq__` compares vertex arrays via their string form. A
  vertex every 10 m (enough for a straight road) gives 22 s with identical
  verification results.
- Edge margin: an ego vehicle whose footprint touches the road edge has
  no reachable set (reach-semantic inflates the ego by its inscribed
  circle). Ego candidates keep 0.1 m from both edges.
- SPOT behaviour (pre-existing, upstream):
  - `verify_sonia` writes the set-based prediction into the verifier's
    scenario, so later calls on the same verifier find no trajectory to
    predict ("Number of predicted obstacles: 0") and reuse the first
    call's occupancy sets. Results are consistent because the horizon is
    the same.
  - SPOT predicts only vehicles present at t = 0; vehicles entering later
    keep their recorded trajectory. Highway-env never has such vehicles.
    Phase 3 decision.
- Verification results: see `RESULTS.md`, Phase 1. Default SPOT has no
  safe action on the strip map in dense or light traffic; most-likely
  prediction verifies every pair.
- NDA: the NDA_1 band was tightened to y ≤ 59.5 m to exclude the merge
  ramp (width estimate 18.8 → 17.2 m). NDA_1 and NDA_2 remain approximate.
- `scipy` and `pyyaml` are used by the converter; both are installed as
  dependencies of the CommonRoad packages, so `pyproject.toml` is unchanged.
- Tests: `test/india/test_converter.py` (synthetic 3-vehicle CSV fixture
  → valid scenario, alignment, classes, vehicles inside their strips,
  verifier runs) and `test/india/test_strip_map.py` (adjacency, lane map,
  occupied strips). Suite: 27 passed, 6 failed (the 6 pre-existing).

## 2026-12-01: Phase 2: calibration and coverage

- Phase 1 review decisions applied: vehicles entering after t = 0 get a
  cautious occupancy (Phase 3); autos and buses use real footprints
  (`use_class_size` in `class_map.yaml`).
- SPOT API (read in `deps/spot-sonia/src`): `updateProperties` takes
  `{class: {id: {property: value}}}`, with class one of Vehicle (all
  vehicle classes), PassengerCar, Motorcycle, Bus, Truck, Bicycle,
  Pedestrian, and id 0 for all of the class. Vehicle properties: v_max,
  a_max, a_max_long, a_min_long, v_s, constr_no_backward,
  constr_no_lane_change (default true), compute_occ_m1/m2/m3, speedingFactor,
  onlyInLane, wheelbase, maxSteeringAngle. Defaults: vehicles a_max 8 m/s²
  and a_min_long −8 m/s², bicycles v_max 12 m/s, pedestrians 2 m/s and
  0.6 m/s².
  - A rejected update is only logged as a warning. `coverage_test.py`
    catches the warning and raises.
  - The "could not update ... ID: 0" warning in every SanDRA run comes
    from `verify_sonia` calling `update_properties` before the scenario is
    registered; `do_occupancy_prediction` repeats the update after
    registering, which succeeds. Harmless, pre-existing.
  - SPOT raises v_max / a_max of an obstacle to its current speed or
    acceleration when these exceed the limit.
- M3 (`Vehicle::M3_safeDistanceOccupancy`) removes occupancy in the ego
  vehicle's lane that would violate a safe distance to the ego vehicle. On
  the strip map this cuts a strip-wide hole in front of other vehicles; the
  recorded vehicles enter it. Switching M3 off removed every miss in the
  traced example.
- Coverage measurement: SPOT clips occupancy to the lanelets, so
  vehicles still recorded a few metres past the road end looked
  uncovered. Coverage now uses only the on-map part of a footprint and
  skips steps with less than half of it on the map.
- Track ends: see `RESULTS.md`, Phase 2. 0.7 s trimmed at both ends in
  the converter and the calibration; scenarios and limits regenerated.
- Validator for figure colours: node is not installed, so the dataviz
  palette validator could not run; the coverage figure uses the first
  three slots of the reference palette (already validated) and marker
  shapes as a second encoding.
- Timings: conversion of all sites about 15 min (DEL2 7 min);
  calibration 3 min; coverage 120 scenarios × 5 configurations about 10 min.
- Tests: `test_calibration.py`, `test_spot_limits.py`,
  `test_coverage.py`, plus converter tests for the class sizes and the
  trimming. Suite: 40 passed, 6 failed (the 6 pre-existing).

## 2026-12-01: Phase 3: per-type SPOT in the verifier

- Decision from the Phase 2 review: per-type SPOT uses p99 limits, lane
  changes for every class and M3 off.
- Hook: `verify_sonia` gets one branch (`if spot_per_type`) at its top;
  the new code is `verify_sonia_per_type` / `_predict_per_type` in
  `reach.py` plus `sandra/india/set_based.py`. The golden-output test of
  the original path passes.
- Prediction once per verifier: the occupancy does not depend on the
  action. Original `verify_sonia` calls SPOT for every action, and from the
  second call on SPOT finds no trajectory left to predict (Phase 1 note).
- Uncertain initial states: SPOT reads a Rectangle/Circle position and
  an Interval velocity/orientation (`TranslatePythonTypes.cpp`). Phantoms
  use a zone-sized rectangle and speed in [0, v_max]. In the reach scenario
  they get a point speed (v_max / 2) and the SPOT occupancy; reach-semantic
  accepts obstacles added after the semantic model is built.
- Where late vehicles appear (scenarios sampled every 150 s, first seen
  within 15 steps): 72-100 % within 15 m of the road start per site (NDA_1
  lowest: ramp), the rest mid-road. The entry zone is clipped to end 0.5 m
  behind the ego vehicle, which is observed.
- Relevance filter: a disc bound, reach radius = min(v T + a T²/2,
  max(v, v_max) T) plus half diagonals, 1 m margin. Conservative;
  filtered obstacles keep their recorded trajectory.
- Open question for Phase 5 (raised with the user): vehicles closing
  from behind in neighbouring strips make keep/decelerate unsafe; M3 does
  not help on a strip map because the ego "lane" is one strip.
- Runs: `setbased_eval.py` 60 scenarios × 3 settings about 25 min;
  ablations about 10 min each. Results in `RESULTS.md`, Phase 3.
- Tests: `test/india/test_set_based.py` (limits, relevance filter, entry
  zones and phantoms, classes, verifier integration, area smaller than the
  default).

## 2026-12-01: Phase 4: strip actions

- Decision from the Phase 3 review: the follower is responsible for
  vehicles closing from behind; this becomes a Phase 5 rule, not a change
  of the prediction.
- Actions: `StripLateralAction` in `sandra/actions.py` (KEEP_STRIPS,
  SHIFT_LEFT/RIGHT_1..3, ENTER_GAP); LTL templates in `ActionLTL` use
  placeholders (`InStripsCurrent`, `InStripsLeft{k}`, …) that
  `ReachVerifier.parse_action` replaces by `InLanelet_i` disjunctions from
  `EgoStripNetwork`. Lane actions and their templates are untouched;
  identical template strings would have made the enum values aliases, so
  every template is distinct (tested).
- EgoStripNetwork (`sandra/utility/road_network.py`): occupied strips
  from the footprint's lateral extent, shifts clipped at the road edge
  (a shift fully off the road is not offered), gaps from obstacles within
  max(10 m, 2 s × v) ahead; a gap must fit the ego width plus 0.5 m.
- Bug found: region holes. 3 of 60 strip scenarios were frozen even
  with most-likely prediction. The ego reference point lay between two
  shrunk lanelet regions (`buffer_polygon = -0.05`), so no reach node
  satisfied any `InLanelet`. Fixed by setting the buffer to 0 under
  `use_strips` (`test_strip_regions_have_no_holes`).
- Runs: `strip_eval.py` 60 scenarios on strips and lanes about 11 min;
  width sweep 0.7 m (slow build, about 1 h) and 1.5 m about 5 min.
  Results in `RESULTS.md`, Phase 4.

## 2026-12-01: Phase 5: Indian rules, follower responsibility, rule priority

- Regulation text: only the Indian Kanoon copy of the Motor Vehicles
  (Driving) Regulations, 2017 (G.S.R. 634(E)) was retrievable, and it is
  marked there as not verified; the MoRTH pages and the PDF path return a
  JavaScript shell. All clauses in `INDIAN_RULE_INFO` are UNVERIFIED.
  Clauses used: 17(1) safe distance, 16(3) speed limit, 14(2) overtake on
  the right (provisos: stationary vehicle, vehicle turning right, marked
  lanes), 4(3) keep left, 14(6) return to the left. No clause sets a
  lateral clearance (R_IN2 rests on 5(4) and 14(1) and the data).
- Clearance d(v, type): nearest left/right neighbour with longitudinal
  overlap, every 0.5 s of the training split, car subjects (the ego class).
  22 % of all pairs (17 % for cars) have overlapping boxes: axis-aligned,
  partly class-default footprints; LCV/HCV down to -3 m. Those are dropped;
  p5 of the rest per speed bin rises with speed (cars 0.11 → 0.33 m, M2W
  0.04 → 0.49 m, buses 0.39 → 0.97 m). Pedestrian and bicycle cells are thin
  (168 / 247 gaps) and fall back to pooled values.
- reach-semantic findings (dependency unchanged):
  - The C++ position predicates (Behind_V, InFrontOf_V, LeftOf_V,
    RightOf_V, SafeDistance_V) read obstacles from the scenario XML, not
    from the in-memory scenario, and convert them in a frame whose
    longitudinal origin differs from the reach nodes' by the 15 m reference
    path extension (eps2 = 5 m in `EgoLaneNetwork`). A leader 4 m ahead was
    not "behind"; with eps2 = 0 the frames agree. Found by bisecting the
    leader position at which Behind_V flips.
  - SafeDistance_V takes the ego deceleration from the current
    `a_lon_min`, which SanDRA's actions set to -0.2 (keep) or +0.2
    (accelerate), so the required gap is v²/0.4 (250 m at 10 m/s). This
    also concerns original SanDRA's R_G1 (not changed, not checked in
    highway-env).
  - The C++ backend aborts the process when the velocity bounds leave no
    state (accelerate with a speed cap just above v0).
  - Python predicates are looked up through the `predicates` package
    attribute, so SanDRA registers `IndBehind_V`, `IndLeftOf_V`,
    `IndRightOf_V`, `IndSafeDistance_V` at run time; they use the semantic
    model's vehicle predictions in the reach nodes' frame. The semantic
    model is built once at the verifier's construction, so under per-type
    SPOT the rule targets are constant-velocity ghosts added before it
    (otherwise Beside_V would read the recorded future).
- Encodings and decisions:
  - R_IN1 safe distance with the leader braking at least as hard as the
    ego vehicle can (the calibrated p99 braking of cars, 3.1 m/s², is far
    below an emergency stop and made the gap 0); speed bound per reach node
    from its largest speed (conservative).
  - R_IN5 first as "touches the left portion": with InLanelet meaning
    "footprint touches strip", a straddling position satisfied both a
    right shift and the rule. Now it forbids the strips entirely right of
    the portion start (left 50 % of the road, or the ego vehicle's right
    edge if further right).
  - R_IN2 and R_IN3 are configuration changes (widened footprints, v cap),
    restored when the rule is dropped; R_IN3 infeasibility is decided
    before reach (see the abort above).
  - Speed limit 50 km/h: no signed limits in the converted scenarios.
  - Follower responsibility: occupancy of road users fully behind the ego
    (and entry phantoms) is cut out of the band of the ego vehicle's
    current strips; changing strips into them stays unsafe.
- Commits were split from one working tree with staged intermediate
  versions (rule table, rule verification, follower responsibility, rule
  priority), each tested before committing.
- Tests: `test/india/test_india_rules.py` (11: rule table and order,
  defaults, clearance lookup, one synthetic scenario per rule where the rule
  decides, priority relaxation incl. a collision that stays unsafe,
  follower responsibility, rule ghosts), `test/india/test_clearance.py`.
- Evaluation crash (fixed in 5a8f1d8): the first full run of
  `tools/rules_eval.py` died at scenario 17 of 60 with
  `std::logic_error: <CollisionChecker> Buffering polygon failed`, only
  with follower responsibility. Cutting a follower's SPOT occupancy by the
  ego band left parts about 1 µm wide (area ~1e-5 m², above the old 1e-6
  filter). A 1 mm opening of every clipped part removes them; polygons
  nested in geometry collections were also dropped before and are kept
  now. The evaluation runs every scenario and setting in a child process
  since. The waiter loop missed the crash because `pgrep -f` matched its
  own command line; the rerun was waited on directly.
- Evaluation: 60 held-out scenarios, 3 settings, 0 errors, about 35 min.
  R_IN3 dominates: the 9 scenarios starting above 50 km/h are frozen by it
  under most-likely prediction, so "R_IN3 dropped" is mostly "already
  speeding at t = 0" (G(v ≤ limit) cannot hold at the first step). Open:
  a "decelerate towards the limit" variant of R_IN3.

## 2026-12-02: R_IN3 variant, strip containment fix, Phase 6

- R_IN3 deceleration variant (`india_speed_decelerate`, default on): the
  Phase 5 evaluation showed R_IN3 freezing exactly the scenarios that start
  above 50 km/h. Above the limit at t = 0 the rule now holds for actions
  whose largest acceleration is negative (DECELERATE); v_lon_max is the
  initial speed so the C++ backend keeps a non-empty velocity range. KEEP
  (a ≤ +0.2) and ACCELERATE still violate it. Off = the strict rule.
- Strip containment (bug in the Phase 4 encoding). Found while defining
  the labels: an empirical probe on a synthetic 8-strip road showed that
  `G(InLanelet_3)` verifies for an ego whose footprint only touches strip 3
  (reference point in strip 4), and that SHIFT_LEFT_2 and KEEP_STRIPS
  verify together. `InLanelet_i` means "footprint touches strip i", so a
  disjunction over a strip set holds as soon as one strip of it is
  touched; a shift by k ≤ (strips occupied − 1) held without moving. The
  formulas now forbid every strip outside the set (`!InLanelet_j`), the
  same device as R_IN5. ENTER_GAP uses the gap's strips; a shift clipped at
  the road edge to less than the ego width is unavailable.
  `strip_containment = False` gives the Phase 4 encoding. Phase 4 and Phase
  5 strip-map numbers are re-run (Phase 4 corrections in RESULTS.md).
- Rerun logistics: the five reruns in parallel were too slow (0.7 m
  strips and the rules evaluation each one scenario at a time, ~3 h left
  after 15 min). They were split by site groups (DEL2+3, DEL4+5, NDA1+2;
  same 60 scenarios, checked) and merged with the new `--from-csv` option of
  `strip_eval.py` / `rules_eval.py`; merging the earlier Phase 5 CSV
  reproduced its table exactly. A `pkill -f` pattern also matched the
  waiting shell and killed it (exit 144); the runs themselves were unaffected.
- Labeler (`StripTrajectoryLabeler`): strip formulas evaluated on the
  recorded footprints over the verification horizon with the containment
  meaning; on a finite trace FG = the last state. Several actions can hold
  (a small move within the occupied strips is KEEP_STRIPS); the label is
  KEEP_STRIPS, then the smallest shift, then ENTER_GAP, and all are kept
  (`satisfied`). The longitudinal label uses TrajectoryLabeler's rule over
  the same horizon without writing accelerations into the states (the
  original does).
- Describer (`StripDescriber`): first render on a DEL3 scenario
  described 42 road users, including 16 that only enter later (the base
  class takes every initial state as present at step 0, true for MONA, not
  for converted scenarios) and gave CriMe TTC "inf" for every road user
  (lane-based). Now: present road users only, nearest 15, TTC along the
  road for road users sharing a strip, ≤ 20 s.
- Decider: `LateralAction(value)` raised on strip actions; the decider
  now also accepts `StripLateralAction` values with `use_strips`.
- Local LLM smoke test (qwen3:8b, think off, 3 held-out scenarios):
  12-15 s per call, every ranked pair a valid strip action and verified
  safe under most-likely prediction; the recorded action was in the top 3
  in 2 of 3.

## 2026-12-03: Phase 7 (evaluation)

- Scale: the minimal design agreed on 2026-12-02 (300 open-loop scenarios, 100
  for prompt ablations, 50 × 3 for LLM variance; closed loop 15 runs per core
  experiment, 5 for E4 in S3, B2 LLM-free). Local qwen3:8b only.
- Open-loop scenarios: `convert_iitd.py --dt 0.04 --steps 25 --goal-step 25
  --maps strips lanes --start <train split> --stride 10` per site (63-117
  held-out scenarios each, < 35 s per site).
- Runner design: open loop in three resumable stages (prompts/labels, LLM,
  verify), so the GPU and the CPU work at the same time; two Ollama workers in
  parallel gave 7.5 s per query instead of 13 s. Closed loop cuts the scenario
  at every step and runs the unchanged pipeline on it.
- Memory: Ollama's server holds 8.4 GB of the 11.8 GB of WSL; run processes
  take ~300 MB each. Six run processes plus Ollama left < 1 GB; at most 4-5 run
  processes were kept, one LLM-free B2 worker beside them. One idle shell
  wait loop was stopped under memory pressure; no run was affected.
- Bugs found while building the closed loop (all fixed in the runner, SanDRA
  unchanged):
  - the original describer raises on motorcycles → `LaneDescriber` for E0;
  - the reactive planner's collision check rejects every sample inside the
    corridor under set-based occupancies → plan on a scenario without road users;
  - the planner's worker processes cannot pickle reach nodes → multiproc off;
  - standstill lookahead of 10 steps > h = 8 → capped;
  - planner states at the rear axle (1.42 m behind the centre; first symptom:
    the travelled distance decreased) → shifted to the centre;
  - emergency stop along the current heading left the road (2 of 14 runs) →
    brakes along the road.
- Rear hits: the first try ended every run at the first hit from behind by a
  recorded (non-reacting) follower (13 of 13 collisions in 18 runs). Changed to the
  at-fault convention: rear hits are logged, the follower leaves the replay, and
  only collisions ahead or beside end a run. All runs were restarted.
- E0 under SPOT with rules: `parse_traffic_rule` builds R_G1 on obstacle 85748
  (highway-env's phantom); on CommonRoad scenarios every verification raised and
  E0 never verified anything. Found from E0's 100 % fail-safe rate, which looked
  like the expected H1 result. E0 now verifies without rules; 8 E0 runs re-run.
- Open-loop CSV: appending frames without a header misaligned columns when a
  pass verified only repetitions; rows are now JSON lines, the CSV is written at
  the end, and all 300 scenarios were verified again.
- Aborts: 2 closed-loop runs (E3) aborted with reach-semantic's "Buffering
  polygon failed" at step 21 (a SPOT occupancy the collision checker cannot
  buffer); both were run again once.
- "A polygon requires at least 3 vertices" (~29 % of reach computations in
  the main log) is reach's way of reporting an empty set for DECELERATE near
  standstill, not a geometry bug (checked at v0 = 0 / 0.05 / 0.3 / 1 / 3 m/s).
- Results in short: open loop Safe@3 100 % on strips (E1/E5), 82.3 % with the
  strict rules; the LLM beats random rankings on Safe@1 and Match@k; closed loop 0
  at-fault collisions in 78 runs, E0 most often in fail-safe (35.6 %) but driving
  furthest. Single-request LLM latency 12.3 s on the laptop GPU.
- Tests: 88 passed and the 2 known `test_verifier` failures, file by file
  (1 min). All files in one pytest process hung twice at ~80 % (once in a lock
  wait); the hang is not in the new tests (`test/india` passes alone in 23 s).
  `test_highenv_decider.py` (LLM calls) was not run during the evaluation.

## 2026-12-03: Repository structure and manual

- Goal: someone who clones the fork can set it up and understand it without
  asking; only the datasets stay manual (licences not confirmed).
- Setup scripts reproduce what was done by hand in Phase 0
  (`scripts/setup/00`-`06`, `setup_all.sh`), with the pinned dependency commits
  (reach-semantic `0903148`, spot-sonia `1e20d8a`, Spot 2.11.6) and
  `requirements/lock.txt` from `pip list --format=freeze` of the `.venv` every
  result was produced with. The mirror/offline-wheel route of Phase 0 is not
  needed on a normal network; `PIP_INDEX_URL` covers slow PyPI access.
  `scripts/env.sh` locates the deps folder relative to the repository
  (`SANDRA_DEPS`, default `../deps`), so the old `deps/env.sh` is no longer
  needed. Checked on this machine: `check_setup.py` all OK, `run_tests.sh
  --india` 69 passed. A from-scratch run of the build scripts on a fresh
  machine was not done.
- Reproduction scripts contain the exact commands behind RESULTS.md,
  recovered from the session logs of each phase.
- Manual (`docs/manual/`): LaTeX, chapters per phase, TikZ diagrams,
  glossary of every codename (C1-C6, E0-E7, B1/B2, H1-H5, S1-S3, R_G/R_IN, …),
  a catalogue of 56 bugs and pitfalls, setup, code reference, future work.
- Found while writing: Phase 7 kept the plan's S3 = DEL3 ("congested"),
  although Phase 1 had measured DEL2 as the slower site. Noted in RESULTS and
  the manual; results unchanged.
- DiLu: the paper's DiLu numbers are now cited in the Phase 0 table (the
  plan's option of citing instead of re-running).

## 2026-12-29: Level 3 pilot, reactive traffic with SUMO

- Approved by the author as a pilot (DEL4, 3 egos, E0 and E5).
- SUMO is driven directly through `traci`. commonroad-sumo 2025.1.4 fits our
  versions and enables the sublane model, but its map conversion and traffic
  generation are not needed for one straight carriageway, and exact recorded
  start states are easier to set directly.
- Road: one lane as wide as the carriageway. The 1 m strips cannot be SUMO
  lanes, because a car does not fit into one.
- Everything else in the closed loop is unchanged. The default is still the
  replay; `ReactiveRun` only overrides how the others move.
- Problem: many road users braked with up to 6 m/s² in the first steps, even
  50 m from the ego vehicle. The recorded gaps are shorter than SUMO's Krauss
  model accepts. The realism check had missed it because it skipped the first
  second. Limit violations are now counted from the first step, and IDM
  replaced Krauss (fewer violations, smaller position error).
- `traci.start` sleeps 1 s before its first retry, longer than a whole
  simulation; the module starts SUMO itself and polls every 50 ms.
- One LLM-free test run (B2) aborted with reach-semantic's "Buffering polygon
  failed", as two E3 runs did in Phase 7. None of the 6 pilot runs did.
- Installing SUMO changed no pinned package.
