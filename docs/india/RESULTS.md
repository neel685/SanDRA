# Results

## Phase 0 — baseline reproduction (highway-env, setting 1)

Reproduction of Table IV, setting 1 (4 lanes, vehicle density 2.0) of the
SanDRA paper with the original code path, using a local model instead of
GPT-4o.

**Setup**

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
[`results/phase0_setting1_runs.csv`](results/phase0_setting1_runs.csv).

**Closed-loop results** (step metrics are steps per run out of 30; this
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

**Executed longitudinal action** (share of decision steps; "fail-safe" =
no ranked action verified, decelerate + follow lane executed)

| Method | accelerate | keep | decelerate | fail-safe |
|---|---|---|---|---|
| Most-likely, no rules | 21.4 % | 35.0 % | 33.0 % | 10.5 % |
| Most-likely, rules | 27.4 % | 42.3 % | 8.7 % | 21.6 % |
| Set-based, no rules | 19.7 % | 38.7 % | 32.6 % | 9.0 % |
| Set-based, rules | 25.2 % | 46.1 % | 7.4 % | 21.3 % |

**Comparison**

- **Safety and rule compliance reproduce.**
  - Success, collision-free steps, R_G1, R_G2 (except set-based without
    rules) and R_G3 agree with Table IV to within one standard deviation
    across seeds.
  - As in the paper, the only collision is with most-likely prediction and
    no rules (seed 8765, after 9 steps); every rules run and every
    set-based run succeeds.
- **The paper's trends reproduce in every configuration.** Adding rules:
  - raises R_G1, R_G2 and all-rule ("success") steps;
  - raises the fail-safe share from about 10 % to about 21 % (paper: about
    5 % to about 25 %);
  - shortens the distance (ratio rules/no rules: ours 0.80 and 0.79,
    paper 0.74 and 0.75).
- **Distance is lower by 12–28 m in every configuration** (1–2 std).
  - The local model is more cautious than GPT-4o: without rules it ranks
    *decelerate* first in 33–37 % of steps, and accelerate is executed in
    only 20–27 %.
  - This is a property of the model, not of the verifier. The relative
    effect of the rules matches the paper.
- **Other differences:**
  - Without rules, the fail-safe share is higher (9–11 % against 4–7 %) and
    set-based R_G2 is higher (21.5 against 16.2). Both follow from the same
    braking behaviour: the cautious model brakes into situations the
    verifier then rejects, and braking less abruptly raises R_G2.
  - With rules, success steps are higher (24 against 20–21).

**Verdict:** The original SanDRA pipeline on this machine reproduces
Table IV setting 1 in safety, rule compliance and the effect of each
component. Absolute efficiency (distance) is lower, which is consistent
with the weaker local model. A GPT-4o run (estimated at about US$13 for this
grid, not run) would be needed to check the absolute distance values.

**Differences in method** (details in [DEVLOG](DEVLOG.md))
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

**Reproduce**

```bash
source ~/BTech_Project/deps/env.sh   # see DEVLOG: environment
python tools/run_highenv_batch.py --ollama qwen3:8b --no-think --timeout 90 \
    --settings 4:2.0 --rules off both --out outputs/highenv
PYTHONPATH=~/BTech_Project/deps/crmonitor-site \
python tools/analyze_highenv.py --base outputs/highenv --model qwen3:8b \
    --csv docs/india/results/phase0_setting1_runs.csv \
    --summary docs/india/results/phase0_setting1_summary.md
```
