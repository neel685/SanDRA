# Convenience targets for the lane-less India fork of SanDRA.
# Every target sources scripts/env.sh itself; see docs/india/SETUP.md.
#
#   make setup        full setup except datasets (asks for sudo once)
#   make check        verify the environment
#   make test         test suite, one file per process (no LLM)
#   make test-india   only the fork's tests (~25 s)
#   make manual       build docs/manual/sandra_india_manual.pdf
#   make phase1 ...   reproduce a phase (see scripts/reproduce/)
#   make level3       reactive SUMO pilot (needs setup step 7)

SHELL := /bin/bash
ENV := source scripts/env.sh &&

.PHONY: help setup setup-python check test test-india manual \
        phase0 phase1 phase2 phase3 phase4 phase5 phase6 phase7 level3

help:
	@sed -n '1,13p' Makefile

setup:
	scripts/setup/setup_all.sh

setup-python:
	scripts/setup/01_python_env.sh

check:
	@$(ENV) python scripts/check_setup.py

test:
	@scripts/run_tests.sh

test-india:
	@scripts/run_tests.sh --india

manual:
	$(MAKE) -C docs/manual

phase0:
	scripts/reproduce/phase0_baseline.sh
phase1:
	scripts/reproduce/phase1_convert.sh
phase2:
	scripts/reproduce/phase2_calibration.sh
phase3:
	scripts/reproduce/phase3_setbased.sh
phase4:
	scripts/reproduce/phase4_strips.sh
phase5:
	scripts/reproduce/phase5_rules.sh
phase6:
	scripts/reproduce/phase6_labels.sh
phase7:
	scripts/reproduce/phase7_eval.sh
level3:
	scripts/reproduce/level3_pilot.sh
