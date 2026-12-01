# Development log: lane-less India extension

## 2026-11-30 — Phase 0 start

**Changed**
- Forked `CommonRoad/SanDRA` to `neel685/SanDRA`; branch
  `feature/laneless-india` from `develop` (`bb704f4`). Push URL of
  `upstream` set to `DISABLE` so nothing can be pushed there by accident.
- `sandra/config.py`: `COMMONROAD_REACH_SEMANTIC_ROOT` reads the env var.
- `.gitignore`: `data/` (except README and class map), weights, local
  settings. Note: upstream already ignores `results*/`, so committed result
  summaries go to `docs/india/` instead of `results/`.

**Environment**
- WSL2 Ubuntu 22.04, Python 3.10.12, g++-10 10.5.0, CMake 3.22.1,
  Boost 1.74, Poetry 2.5.2, Ollama 0.40.19.

**Deviations from the plan**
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

## 2026-11-30 — Phase 0: local LLM

- The local model is `qwen3:8b` through Ollama 0.40.19 on an RTX 4060 Laptop
  GPU (8 GB). The SanDRA prompt is about 2,400 tokens.
- With Qwen3's default reasoning, one decision took about 135 s (about 16k
  characters of thinking), so a 31-step episode would take over an hour.
  `think=False` gives schema-valid rankings in 11–20 s per call.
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

## 2026-11-30 — Phase 0: acceptance checks

**1. Test suite** (`pytest test/`): 14 passed, 6 failed. All 6 failures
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

**2. CommonRoad case study** (`tools/run_commonroad.py`, which builds the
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

**3. highway-env setting 1**: see `docs/india/RESULTS.md`.

**Pre-existing upstream behaviour observed (not changed)**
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

## 2026-12-01 — Phase 0: highway-env setting 1 batch

- 40 runs (10 seeds × most-likely/set-based × rules off/on), `qwen3:8b`,
  all finished with no errors and no LLM timeouts. Results in `RESULTS.md`.
- **Crash 1 (fixed):** the first batch died after 5 runs (00:10 IST) with
  `X Error ... BadRROutput (RANDR)`.
  - highway-env renders through pygame, which had opened the WSLg X
    display; a display change (likely the screen turning off) killed the
    process.
  - Batches now run headless: `SDL_VIDEODRIVER=dummy` (added to
    `deps/env.sh`) and no `DISPLAY`. Videos and frames are still produced.
- **Monitoring bug (fixed):** the waiter used `pgrep -f`, which matched its
  own command line, so the crash went unnoticed for about 10 h. Waiters now
  watch the process id.
- **Speed-up:** Ollama runs with `OLLAMA_NUM_PARALLEL=2` (systemd drop-in
  `/etc/systemd/system/ollama.service.d/parallel.conf`).
  - Two concurrent calls took 15.4 s against 25.8 s in sequence (1.67×);
    VRAM use was 6.6 GB of 8 GB.
  - The last 33 runs ran as two workers on disjoint seed sets, finishing in
    about 2 h instead of about 4.
  - Seeds must not be shared between workers: each run rewrites
    `scenarios/ZAM_Sandra-<seed>_1_T-1.xml`.
- **Rule monitoring:** in 4 recordings vehicle 24 leaves and re-enters the
  observed area, so its trajectory has a gap and crmonitor's `World`
  rejects it. `tools/analyze_highenv.py` now splits such vehicles into
  contiguous pieces.
- **The local model drives more cautiously than GPT-4o:** without rules it
  ranks decelerate first in 33–37 % of steps. Distances are 12–28 m below
  Table IV, while the safety and rule metrics agree.
