"""
Closed-loop metrics for highway-env runs, per configuration.

This reproduces the metric logic of ``experiments/highwayenv_analysis_xml.py``,
``experiments/highwayenv_analysis_xml_rule.py`` and
``experiments/highwayenv_analysis_fail-safe.py`` with the result directory,
model and settings given on the command line. The scripts in ``experiments/``
are left unchanged.

Differences from those scripts (see docs/india/DEVLOG.md):
  * Results may sit directly in ``<base>/<seed>/<folder>`` (as written by
    ``tools/run_highenv_batch.py``) or in ``<base>/<seed>/run-*/<folder>``.
  * Rule monitoring uses the current crmonitor API
    (``OfflineRuleEvaluator.create_for_rule(rule, dt).evaluate(world, ego_id)``);
    the scripts use the removed ``RuleEvaluator.create_from_config``.
  * ``evaluation.csv`` ends with a non-numeric "Travelled" row; it is dropped
    before ``iteration-id`` and ``verified-id`` are read as integers (the
    original keeps the column as strings and compares with ``str(idx)``,
    which selects the same rows).

Rule metrics need crmonitor (package commonroad-stl-monitor) on the path;
without it they are skipped.

Example:
    python tools/analyze_highenv.py --base outputs/highenv --model qwen3:8b \
        --csv docs/india/results/phase0_setting1.csv
"""

import argparse
import itertools
import json
import os
from pathlib import Path

import numpy as np
import pandas as pd
from commonroad.common.file_reader import CommonRoadFileReader

from sandra.utility.general import extract_ego_vehicle

SEEDS = [5838, 2421, 7294, 9650, 4176, 6382, 8765, 1348, 4213, 2572]
RULES = ["R_G1", "R_G2", "R_G3"]
RULE_COLUMNS = RULES + ["all"]
RULE_OPTIONS = {"off": (False, False), "prompt": (True, False), "reach": (False, True), "both": (True, True)}
FAIL_SAFE_ID = 3  # verified-id written by Decider when no ranked action is safe

try:
    from crmonitor.common.world import World
    from crmonitor.evaluation.evaluation import OfflineRuleEvaluator
except ImportError:  # rule metrics are optional
    World = OfflineRuleEvaluator = None


def folder_name(model, lanes, density, seed, set_based, prompt, reach):
    spot = "-spot" if set_based else ""
    return f"results-True-{model}-{lanes}-{density}-{seed}{spot}-rule_prompt-{prompt}-reach-{reach}"


def result_folders(base, seed, name):
    seed_dir = base / str(seed)
    if not seed_dir.exists():
        return []
    found = [seed_dir / name] if (seed_dir / name).is_dir() else []
    found += sorted(p / name for p in seed_dir.iterdir()
                    if p.is_dir() and p.name.startswith("run-") and (p / name).is_dir())
    return found


def rule_compliance(scenario, ego_id, evaluation):
    """Compliant-step arrays per rule, as in highwayenv_analysis_xml_rule.py."""
    world = World.create_from_scenario(scenario)
    verified = {}
    if evaluation is not None:
        verified = dict(zip(evaluation["iteration-id"].astype(int), evaluation["verified-id"].astype(int)))
    compliant = {}
    for rule in RULES:
        evaluator = OfflineRuleEvaluator.create_for_rule(rule, world.dt)
        # trace[t] is the robustness at time step t = 0..T. The initial state
        # is not the result of any decision, so it is dropped: a full run then
        # has 30 evaluated steps, the scale of Table IV.
        rob = np.asarray(evaluator.evaluate(world, ego_id), dtype=float)[1:]
        if rule == "R_G2" and evaluation is not None:
            # braking seen at time t+1 comes from decision t; it is exempt when
            # that decision was the fail-safe (as in the original script)
            ok = [r > 0 or (r < 0 and verified.get(t, -1) == FAIL_SAFE_ID)
                  for t, r in enumerate(rob)]
            compliant[rule] = (np.array(ok, dtype=bool), rob)
        else:
            compliant[rule] = (rob >= 0, rob)
    return compliant


def analyse_run(folder, with_rules):
    evaluation = None
    if (folder / "evaluation.csv").exists():
        evaluation = pd.read_csv(folder / "evaluation.csv")
        numeric = pd.to_numeric(evaluation["iteration-id"], errors="coerce").notna()
        evaluation = evaluation[numeric].copy()  # drop the trailing "Travelled" row
    runs = []
    for xml in sorted(folder.glob("*.xml")):
        scenario, problems = CommonRoadFileReader(str(xml)).open(lanelet_assignment=True)
        problem = next(iter(problems.planning_problem_dict.values()))
        ego = extract_ego_vehicle(scenario, problem)
        trajectory = ego.prediction.trajectory
        final_step = trajectory.final_state.time_step
        xs = [s.position[0] for s in trajectory.state_list]
        run = {
            "folder": str(folder),
            "finished": final_step in (30, 31),
            "final_step": final_step,
            # decision steps completed without collision (30 for a full run)
            "collision_free_steps": min(final_step, 31) - 1,
            "distance": xs[-1] - xs[0],
        }
        if evaluation is not None and len(evaluation):
            ids = evaluation["verified-id"].astype(int)
            run["decision_steps"] = len(ids)
            run["fail_safe_steps"] = int((ids == FAIL_SAFE_ID).sum())
            run["top1_verified_steps"] = int((ids == 0).sum())
        if with_rules:
            per_rule = rule_compliance(scenario, ego.obstacle_id, evaluation)
            for rule, (ok, rob) in per_rule.items():
                run[f"{rule}_steps"] = int(ok.size)
                run[f"{rule}_compliant"] = int(ok.sum())
                run[f"{rule}_min_rob"] = float(rob.min()) if rob.size else np.nan
            # all rules at once, as the ensemble in highwayenv_analysis_xml_rule.py
            all_ok = np.logical_and.reduce([ok for ok, _ in per_rule.values()])
            run["all_steps"] = int(all_ok.size)
            run["all_compliant"] = int(all_ok.sum())
        runs.append(run)
    return runs


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--base", type=Path, default=Path("outputs/highenv"))
    parser.add_argument("--model", default="qwen3:8b")
    parser.add_argument("--seeds", type=int, nargs="+", default=SEEDS)
    parser.add_argument("--settings", nargs="+", default=["4:2.0"])
    parser.add_argument("--pred", nargs="+", default=["set-based", "most-likely"])
    parser.add_argument("--rules", nargs="+", default=["off", "both"], choices=sorted(RULE_OPTIONS))
    parser.add_argument("--no-rule-monitor", action="store_true")
    parser.add_argument("--csv", help="write per-run rows to this CSV")
    parser.add_argument("--summary", help="write the per-configuration summary (Markdown)")
    args = parser.parse_args()

    with_rules = OfflineRuleEvaluator is not None and not args.no_rule_monitor
    if not with_rules:
        print("crmonitor not available or disabled: rule metrics skipped")

    seconds = {}
    log = args.base / "batch_log.jsonl"
    if log.exists():
        for line in log.read_text().splitlines():
            entry = json.loads(line)
            if entry.get("status") == "done":
                seconds[os.path.normpath(entry["save_path"])] = entry["seconds"]

    rows = []
    for setting, pred, rules, seed in itertools.product(args.settings, args.pred, args.rules, args.seeds):
        lanes, density = setting.split(":")
        prompt, reach = RULE_OPTIONS[rules]
        name = folder_name(args.model, int(lanes), float(density), seed, pred == "set-based", prompt, reach)
        for folder in result_folders(args.base, seed, name):
            try:
                for run in analyse_run(folder, with_rules):
                    run.update(setting=setting, pred=pred, rules=rules, seed=seed,
                               seconds=seconds.get(os.path.normpath(str(folder))))
                    rows.append(run)
            except Exception as exc:  # reported, not fatal, as in the original scripts
                print(f"error in {folder}: {type(exc).__name__}: {exc}")

    if not rows:
        print("no runs found")
        return
    df = pd.DataFrame(rows)
    if args.csv:
        os.makedirs(os.path.dirname(os.path.abspath(args.csv)), exist_ok=True)
        df.to_csv(args.csv, index=False)

    def mean_std(values, digits=1):
        values = pd.Series(values, dtype=float).dropna()
        if values.empty:
            return "–"
        std = values.std(ddof=0)
        return f"{values.mean():.{digits}f} ± {std:.{digits}f}"

    # Columns as in Table IV of the paper: step metrics are steps per run
    # (out of 30), given as mean ± std over runs.
    header = ["setting", "prediction", "rules", "runs", "success %", "coll.-free steps",
              *RULES, "success steps", "distance [m]", "fail-safe %",
              "top-1 verified %", "runtime/run [s]"]
    lines = ["| " + " | ".join(header) + " |", "|" + "---|" * len(header)]
    for (setting, pred, rules), g in df.groupby(["setting", "pred", "rules"], sort=False):
        finished = g[g["finished"]]
        steps = g["decision_steps"].sum() if "decision_steps" in g else 0
        cells = [setting, pred, rules, str(len(g)),
                 f"{100 * g['finished'].mean():.1f}",
                 mean_std(g["collision_free_steps"])]
        for rule in RULE_COLUMNS:  # R_G1..R_G3, then all rules = success steps
            col = f"{rule}_compliant"
            cells.append(mean_std(g[col]) if col in g else "–")
        cells += [
            mean_std(finished["distance"]) if len(finished) else "–",
            f"{100 * g['fail_safe_steps'].sum() / steps:.1f}" if steps else "–",
            f"{100 * g['top1_verified_steps'].sum() / steps:.1f}" if steps else "–",
            f"{g['seconds'].mean():.0f}" if g["seconds"].notna().any() else "–",
        ]
        lines.append("| " + " | ".join(cells) + " |")
    table = "\n".join(lines)
    print(table)
    if args.summary:
        os.makedirs(os.path.dirname(os.path.abspath(args.summary)), exist_ok=True)
        Path(args.summary).write_text(table + "\n")


if __name__ == "__main__":
    main()
