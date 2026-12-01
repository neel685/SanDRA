# Changelog

All notable changes to this fork are documented here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/).

## [Unreleased – lane-less India extension]

### Changed
- `COMMONROAD_REACH_SEMANTIC_ROOT` is read from the environment variable of
  the same name, falling back to the original hard-coded path.
- `ollama` client requirement raised from `~0.4.7` to `>=0.5,<0.7`, the
  first versions that accept the `think` argument.

### Added
- Git-ignore rules for datasets (`data/`), model weights and local settings.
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
  layout of Table IV (success, collision-free steps, R_G1–R_G3 and
  all-rule compliant steps per run, distance, fail-safe share), plus top-1
  verified share and runtime, following the `experiments/` scripts, for any
  result directory and model, using the current crmonitor API.
- `docs/india/RESULTS.md` with the Phase 0 reproduction of Table IV,
  setting 1, and the per-run values in `docs/india/tables/`.
- `sandra/india/road.py`: straight-road maps for lane-less traffic, a strip
  map (N equal strips, one lanelet each, with left/right adjacency) and a
  lane map (about 3.5 m lanes) of the same road, and the strips a footprint
  occupies.
