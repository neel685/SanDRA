# Local setup

This page covers what you need to run the fork on a fresh machine. The
datasets are the exception: their licences are not confirmed, so they are never
committed (see [`data/README.md`](../../data/README.md)). The manual,
[`docs/manual/sandra_india_manual.pdf`](../manual/sandra_india_manual.pdf),
explains the background in its chapter "Local setup".

The setup was tested on Ubuntu 22.04 (native and WSL2), Python 3.10.12, g++-10 10.5,
CMake 3.22 (system) / 4.x (pip), Boost 1.74, 12 GB RAM, RTX 4060 Laptop
(8 GB) for the local LLM. Other Linux distributions work if you install the
equivalent packages of step 0. macOS and native Windows are not supported by
the C++ dependencies; on Windows use WSL2.

## Quick start

```bash
git clone https://github.com/neel685/SanDRA.git
cd SanDRA
git checkout feature/laneless-india

scripts/setup/setup_all.sh          # 30-60 min, asks for sudo once (apt)
source scripts/env.sh               # in every new shell
python scripts/check_setup.py       # every line should say OK
scripts/run_tests.sh                # ~1 min; 2 known upstream failures
```

You can also use make: `make setup`, `make check`, `make test`.

## What gets installed where

```
<parent>/
├── SanDRA/                     this repository
│   ├── .venv/                  Python 3.10 virtualenv (git-ignored)
│   └── data/                   datasets and generated scenarios (git-ignored)
└── deps/                       $SANDRA_DEPS: C++ dependencies, built from source
    ├── spot-2.11.6/            Spot LTL library sources (installed to ~/.local)
    ├── commonroad-reach-semantic/   branch feature/sandra @ 0903148
    ├── spot-sonia/             SPOT set-based prediction @ 1e20d8a
    └── crmonitor-site/         optional rule monitor (Phase 0 only)
```

Change the locations by exporting `SANDRA_DEPS` (default `../deps`) and
`SANDRA_PREFIX` (default `~/.local`) before running the scripts and before
sourcing `scripts/env.sh`.

## Step by step

| Step | Script | What it does | Time |
|---|---|---|---|
| 0 | `scripts/setup/00_system_packages.sh` | apt: g++-10, CMake, Boost, Eigen, GMP, OpenMP, yaml-cpp, Python 3.10 dev, ffmpeg | 5 min |
| 1 | `scripts/setup/01_python_env.sh` | `.venv` with [`requirements/lock.txt`](../../requirements/lock.txt) (exact versions of every result) | 5 min |
| 2 | `scripts/setup/02_spot_ltl.sh` | Spot 2.11.6 from source into `~/.local`, Python bindings visible to `.venv` | 10-20 min |
| 3 | `scripts/setup/03_reach_semantic.sh` | commonroad-reach-semantic (`feature/sandra`, pinned commit) into `.venv` | 10-30 min |
| 4 | `scripts/setup/04_spot_sonia.sh` | SPOT / sonia (pinned commit) into `.venv` | 5-10 min |
| 5 | `scripts/setup/05_ollama.sh` | checks Ollama, pulls `qwen3:8b` | 5 min |
| 6 | `scripts/setup/06_crmonitor_optional.sh` | optional: crmonitor for Phase 0 rule monitoring | 5 min |
| 7 | `scripts/setup/07_sumo_optional.sh` | optional: SUMO 1.24.0 for the reactive closed loop (Level 3); no sudo | 1 min |

You can re-run any step; it reuses what is already built.

### LLM

- Every result of the fork used a local model: Ollama with `qwen3:8b`,
  reasoning off, 90 s timeout. In code: `SanDRAConfiguration(use_ollama=True,
  model_name="qwen3:8b", ollama_think=False, llm_timeout=90)`; on the
  command line of the tools: `--ollama qwen3:8b --no-think --timeout 90`.
  Expect 11-15 s per decision on an 8 GB laptop GPU.
- For OpenAI models, `export OPENAI_API_KEY=...` and keep `use_ollama=False`
  (`model_name="gpt-4o"`). These calls are paid; no result of the fork used them.

### Data

Download the IIT Delhi UAV mixed-traffic data (Zenodo
10.5281/zenodo.17745347, all versions of the record) and place the CSVs as
listed in [`data/README.md`](../../data/README.md). Then
`scripts/reproduce/phase1_convert.sh` builds the CommonRoad scenarios
(~15 min). The calibrated limits (`data/calibration/limits.json`) and the class
table (`class_map.yaml`) are committed, so Phases 3-7 do not need Phase 2 to be
re-run.

## Reproducing the results

[`scripts/reproduce/`](../../scripts/reproduce/) has one script per phase
(`make phase0` ... `make phase7`) with the commands that produced
[`RESULTS.md`](RESULTS.md). Phases 0 and 7 call the LLM and take hours.

## Troubleshooting

| Symptom | Cause and fix |
|---|---|
| `cc1plus: fatal error: Killed` while building reach-semantic | out of memory; `JOBS=2 scripts/setup/03_reach_semantic.sh` |
| CMake error about `cmake_minimum_required` / policy | pip's CMake 4; the script sets `CMAKE_POLICY_VERSION_MINIMUM=3.5`, export it if you build by hand |
| `ModuleNotFoundError: spot` | step 2 not done, or the `.pth` points to another Python version; re-run step 2 |
| tests open plot windows and wait | `scripts/env.sh` not sourced (`MPLBACKEND=Agg`), or run with `scripts/run_tests.sh` |
| `pytest test/` hangs at ~80 % | run file by file: `scripts/run_tests.sh` |
| `X Error ... BadRROutput` during highway-env runs | `SDL_VIDEODRIVER=dummy` (set by `scripts/env.sh`) |
| LLM calls time out | another program uses the GPU, or the model is loading (first call ~20 s); `--timeout 90` |
| `Failed to compute curvilinear distance` printed | harmless upstream message from the describer |
| `could not update ... ID: 0` warning from SPOT | harmless; SPOT repeats the update after registering the scenario |
| process aborts with `Buffering polygon failed` | C++ abort in reach-semantic on a degenerate polygon; the evaluation tools run each scenario in a child process for this reason |
