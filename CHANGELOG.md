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
