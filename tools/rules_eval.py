"""
Indian rules, follower responsibility and rule priority relaxation on
converted IIT Delhi scenarios (Phase 5, C3/C4).

For the held-out scenarios of ``tools/coverage_test.py`` the strip-map
pipeline is built with ``rule_set = "india"`` and every available
(longitudinal, strip) pair is verified under these rule sets: none, each
rule alone, and the cumulative sets that rule priority relaxation visits
(R_IN1-5, R_IN1-4, ..., R_IN1). Settings:

* ``most_likely``: recorded trajectories, h = 15;
* ``per_type``: per-type SPOT (strict: p99, M3 off, entry phantoms), h = 8;
* ``per_type_follower``: as per_type with ``follower_responsible``.

``--strict-speed`` evaluates R_IN3 without ``india_speed_decelerate``.

Rule priority relaxation is evaluated with all available pairs as the
candidates: the result is the first set of the relaxation order under which
a pair is safe, so the share of scenarios in which a rule had to be dropped
follows from the per-set results without further runs (the same order as
``ReachVerifier.verify_with_priority``).

Example:
    python tools/rules_eval.py --per-site 10 --csv outputs/phase5/rules_eval.csv \
        --table docs/india/tables/phase5_rules_eval.md
"""

import argparse
import contextlib
import io
import itertools
import multiprocessing
import os
import sys
import time

import pandas as pd

from sandra.actions import LongitudinalAction, StripLateralAction
from sandra.config import PROJECT_ROOT, SanDRAConfiguration
from sandra.india.pipeline import build_pipeline
from sandra.india.spot_limits import load_limits
from sandra.rules import INDIAN_RULES, relaxation_order
from sandra.verifier import VerificationStatus

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from coverage_test import markdown, select_scenarios  # noqa: E402

LONGITUDINAL = [LongitudinalAction.KEEP, LongitudinalAction.ACCELERATE, LongitudinalAction.DECELERATE]
SETTINGS = {
    "most_likely": dict(use_sonia=False, spot_per_type=False, h=15, follower_responsible=False),
    "per_type": dict(use_sonia=True, spot_per_type=True, h=8, follower_responsible=False),
    "per_type_follower": dict(use_sonia=True, spot_per_type=True, h=8, follower_responsible=True),
}


def rule_sets():
    """name -> rules: none, single rules, cumulative relaxation sets."""
    sets = {"none": []}
    sets.update({rule.name: [rule] for rule in INDIAN_RULES})
    active = list(INDIAN_RULES)
    for dropped in relaxation_order(INDIAN_RULES):
        sets["+".join(r.name for r in active) if len(active) > 1 else active[0].name] = list(active)
        active.remove(dropped)
    return sets


def relaxation_path():
    """Names of the cumulative sets in relaxation order, ending with no rules."""
    names, active = [], list(INDIAN_RULES)
    for dropped in relaxation_order(INDIAN_RULES):
        names.append("+".join(r.name for r in active) if len(active) > 1 else active[0].name)
        active.remove(dropped)
    return names + ["none"]


def run_scenario(path, setting, max_shift_k, speed_decelerate=True):
    config = SanDRAConfiguration()
    for key, value in SETTINGS[setting].items():
        setattr(config, key, value)
    config.use_strips, config.rule_set, config.use_rules_in_reach = True, "india", True
    config.max_shift_k = max_shift_k
    config.india_speed_decelerate = speed_decelerate
    start = time.perf_counter()
    with contextlib.redirect_stdout(io.StringIO()):
        _, verifier, net = build_pipeline(path, config)
    build = time.perf_counter() - start
    targets = verifier.india_rules.targets
    pairs = [[lo, la] for lo, la in itertools.product(LONGITUDINAL, net.available_actions())]
    rows = []
    for name, rules in rule_sets().items():
        safe, seconds = [], []
        for pair in pairs:
            start = time.perf_counter()
            try:
                with contextlib.redirect_stdout(io.StringIO()):
                    status = verifier.verify(pair, rules=list(rules))
            except Exception:
                status = VerificationStatus.UNSAFE
            seconds.append(time.perf_counter() - start)
            if status == VerificationStatus.SAFE:
                safe.append(f"{pair[0].value}|{pair[1].value}")
        rows.append({"setting": setting, "rules": name, "available": len(pairs), "n_safe": len(safe),
                     "safe": ";".join(safe), "verify_mean_s": sum(seconds) / len(seconds), "build_s": build,
                     "leader": targets.leader is not None, "to_pass": len(targets.to_pass),
                     "followers": len(targets.followers), "right_strips": len(targets.right_strips),
                     "v0": float(verifier.initial_state.velocity)})
    return rows


def _job(path, setting, max_shift_k, speed_decelerate, queue):
    queue.put(run_scenario(path, setting, max_shift_k, speed_decelerate))


def run_isolated(path, setting, max_shift_k, speed_decelerate=True):
    """run_scenario in a child process: reach-semantic's C++ backend aborts the
    process on some inputs, which is recorded as an error row."""
    context = multiprocessing.get_context("spawn")
    queue = context.Queue()
    process = context.Process(target=_job, args=(path, setting, max_shift_k, speed_decelerate, queue))
    process.start()
    rows = None
    while rows is None and (process.is_alive() or not queue.empty()):
        try:
            rows = queue.get(timeout=5)
        except Exception:  # queue.Empty
            pass
    process.join()
    if rows is None:
        return [{"setting": setting, "error": f"process exited with code {process.exitcode}"}]
    return rows


def summarise(df):
    keys = ["setting", "rules"]
    df = df.assign(not_frozen=df["n_safe"] > 0)
    by_set = df.groupby(keys, sort=False).agg(
        scenarios=("scenario", "nunique"), not_frozen_pct=("not_frozen", "mean"), mean_safe=("n_safe", "mean"),
        mean_available=("available", "mean"), verify_s=("verify_mean_s", "mean")).reset_index()
    by_set["not_frozen_pct"] *= 100
    # pairs each rule removes (relative to no rules), per setting
    blocked = []
    for setting, g in df.groupby("setting", sort=False):
        base = g[g["rules"] == "none"].set_index("scenario")["n_safe"]
        for name in ["RIN_1", "RIN_2", "RIN_3", "RIN_4", "RIN_5"] + [n for n in g["rules"].unique() if "+" in n]:
            with_rule = g[g["rules"] == name].set_index("scenario")["n_safe"]
            total = base.sum()
            blocked.append({"setting": setting, "rules": name,
                            "safe_pairs_removed_pct": 100 * (total - with_rule.reindex(base.index).sum()) / max(total, 1),
                            "scenarios_frozen_by_rules_pct": 100 * ((base > 0) & (with_rule.reindex(base.index) == 0)).mean()})
    # rule priority relaxation: first set of the relaxation path with a safe pair
    path = relaxation_path()
    relax = []
    for (setting, scenario), g in df.groupby(["setting", "scenario"], sort=False):
        n_safe = g.set_index("rules")["n_safe"]
        level = next((i for i, name in enumerate(path) if n_safe.get(name, 0) > 0), None)
        relax.append({"setting": setting, "scenario": scenario, "level": level})
    relax = pd.DataFrame(relax)
    order = [r.name for r in relaxation_order(INDIAN_RULES)]
    relax_rows = []
    for setting, g in relax.groupby("setting", sort=False):
        n = len(g)
        row = {"setting": setting, "scenarios": n,
               "all_rules_kept_pct": 100 * (g["level"] == 0).mean(),
               "frozen_without_rules_pct": 100 * g["level"].isna().mean()}
        for i, rule in enumerate(order):  # rule dropped when the level is beyond its position
            row[f"{rule}_dropped_pct"] = 100 * (g["level"] > i).sum() / n
        relax_rows.append(row)
    return by_set, pd.DataFrame(blocked), pd.DataFrame(relax_rows), order


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--scenarios", default=os.path.join(PROJECT_ROOT, "data", "scenarios", "india"))
    parser.add_argument("--site", nargs="+", default=["DEL2", "DEL3", "DEL4", "DEL5", "NDA1", "NDA2"])
    parser.add_argument("--per-site", type=int, default=10)
    parser.add_argument("--strip-width", default="1")
    parser.add_argument("--settings", nargs="+", default=list(SETTINGS), choices=list(SETTINGS))
    parser.add_argument("--max-shift-k", type=int, default=2)
    parser.add_argument("--strict-speed", action="store_true",
                        help="R_IN3 violated whenever the initial speed is above the limit "
                             "(india_speed_decelerate = False)")
    parser.add_argument("--limits", default=os.path.join(PROJECT_ROOT, "data", "calibration", "limits.json"))
    parser.add_argument("--csv", default=None)
    parser.add_argument("--table", default=None)
    parser.add_argument("--from-csv", nargs="+", default=None,
                        help="build the table from these CSVs (e.g. runs split by site) instead of running")
    args = parser.parse_args()

    strip_dir = f"strips-{args.strip_width}"
    chosen = [] if args.from_csv else select_scenarios(args.scenarios, load_limits(args.limits), args.site,
                                                       args.per_site, strip_dir)
    if not args.from_csv:
        print(f"{len(chosen)} held-out scenarios ({strip_dir}), settings {args.settings}", flush=True)
    rows = []
    for i, (path, meta) in enumerate(chosen):
        for setting in args.settings:
            try:
                new = run_isolated(path, setting, args.max_shift_k, not args.strict_speed)
            except Exception as exc:  # recorded, the batch goes on
                new = [{"setting": setting, "error": f"{type(exc).__name__}: {exc}"}]
            for row in new:
                row.update(scenario=meta["scenario_id"], site=meta["site"])
            rows += new
        print(f"  {i + 1}/{len(chosen)} {meta['scenario_id']}", flush=True)
        if args.csv:  # partial results
            os.makedirs(os.path.dirname(os.path.abspath(args.csv)), exist_ok=True)
            pd.DataFrame(rows).to_csv(args.csv, index=False)

    df = pd.concat([pd.read_csv(f) for f in args.from_csv], ignore_index=True) if args.from_csv \
        else pd.DataFrame(rows)
    n_scenarios = int(df["scenario"].nunique())
    errors = int(df["error"].notna().sum()) if "error" in df else 0
    ok = df.dropna(subset=["rules"])
    by_set, blocked, relax, order = summarise(ok)
    first = ok[ok["rules"] == "none"].drop_duplicates("scenario")
    text = [f"Held-out scenarios: {n_scenarios} ({strip_dir}), strip actions, {errors} errors; R_IN3 above the "
            f"limit: {'violated' if args.strict_speed else 'kept by decelerating'}",
            f"Initial speed: median {first['v0'].median():.1f} m/s, above the R_IN3 limit "
            f"({SanDRAConfiguration().india_speed_limit:.1f} m/s) in "
            f"{100 * (first['v0'] > SanDRAConfiguration().india_speed_limit).mean():.0f} %; "
            f"leader in {100 * first['leader'].mean():.0f} %, a vehicle to pass in "
            f"{100 * (first['to_pass'] > 0).mean():.0f} %, mean followers {first['followers'].mean():.1f}", "",
            markdown(by_set, ["setting", "rules", "scenarios", "not_frozen_pct", "mean_safe", "mean_available",
                              "verify_s"], 2), "",
            markdown(blocked, ["setting", "rules", "safe_pairs_removed_pct", "scenarios_frozen_by_rules_pct"], 1), "",
            "Rule priority relaxation (all available pairs as candidates; drop order " + ", ".join(order) + "):", "",
            markdown(relax, ["setting", "scenarios", "all_rules_kept_pct"] + [f"{r}_dropped_pct" for r in order]
                     + ["frozen_without_rules_pct"], 1)]
    print("\n".join(text))
    if args.table:
        os.makedirs(os.path.dirname(os.path.abspath(args.table)), exist_ok=True)
        with open(args.table, "w") as handle:
            handle.write("\n".join(text) + "\n")


if __name__ == "__main__":
    main()
