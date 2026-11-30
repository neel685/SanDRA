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
