"""
Strip actions against lane actions on converted IIT Delhi scenarios (Phase 4, C1).

For held-out scenarios (as in ``tools/coverage_test.py``) the pipeline of
``sandra/india/pipeline.py`` is built per map and prediction, and every
available (longitudinal, lateral) pair is verified:

* lateral actions: original SanDRA's lane actions (follow lane, left,
  right) and the strip actions (KEEP_STRIPS, SHIFT_LEFT/RIGHT_k up to
  ``max_shift_k``, ENTER_GAP);
* prediction: most-likely (recorded trajectories, h = 15) and per-type set
  based (``spot_per_type``, h = 8);
* maps: the strip map (``--strip-width``) and the lane map (lane actions).

Reported per configuration: share of scenarios with at least one safe pair
(not frozen), safe and available pairs, verifier build time and
verification time per pair, number of strips and obstacles, and the share
of each strip action among the safe pairs.

Example:
    python tools/strip_eval.py --per-site 10 --csv outputs/phase4/strip_eval.csv \
        --table docs/india/tables/phase4_strip_eval.md
"""

import argparse
import contextlib
import io
import itertools
import os
import sys
import time

import matplotlib

matplotlib.use("Agg")
import pandas as pd

from sandra.actions import LateralAction, LongitudinalAction, StripLateralAction
from sandra.config import PROJECT_ROOT, SanDRAConfiguration
from sandra.india.pipeline import build_pipeline
from sandra.india.spot_limits import load_limits

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from coverage_test import markdown, select_scenarios  # noqa: E402

LONGITUDINAL = [LongitudinalAction.KEEP, LongitudinalAction.ACCELERATE, LongitudinalAction.DECELERATE]
LANE_ACTIONS = [LateralAction.FOLLOW_LANE, LateralAction.CHANGE_LEFT, LateralAction.CHANGE_RIGHT]
PREDICTIONS = {"most_likely": (False, 15), "per_type": (True, 8)}


def verify_pairs(verifier, laterals):
    safe, available, seconds = [], 0, []
    for long_act, lat_act in itertools.product(LONGITUDINAL, laterals):
        start = time.perf_counter()
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                status = verifier.verify([long_act, lat_act]).value
        except AssertionError:  # action not available here
            continue
        seconds.append(time.perf_counter() - start)
        available += 1
        if status == "safe":
            safe.append(f"{long_act.value}|{lat_act.value}")
    return safe, available, seconds


def run_scenario(path, prediction, map_kind, max_shift_k):
    use_sonia, h = PREDICTIONS[prediction]
    config = SanDRAConfiguration()
    config.use_sonia, config.spot_per_type, config.h = use_sonia, use_sonia, h
    config.use_strips = map_kind == "strips"
    config.max_shift_k = max_shift_k
    start = time.perf_counter()
    with contextlib.redirect_stdout(io.StringIO()):
        _, verifier, net = build_pipeline(path, config)
    build = time.perf_counter() - start
    rows = []
    sets = [("lane", LANE_ACTIONS)]
    if net is not None:
        sets.append(("strip", list(StripLateralAction)))
    for actions, laterals in sets:
        safe, available, seconds = verify_pairs(verifier, laterals)
        rows.append({
            "map": map_kind, "actions": actions, "prediction": prediction,
            "build_s": build, "available": available, "n_safe": len(safe), "safe": ";".join(safe),
            "verify_mean_s": sum(seconds) / len(seconds) if seconds else float("nan"),
            "strips": len(net.strip_ids) if net else None,
            "obstacles": len(verifier.reach_config.scenario.dynamic_obstacles),
        })
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--scenarios", default=os.path.join(PROJECT_ROOT, "data", "scenarios", "india"))
    parser.add_argument("--site", nargs="+", default=["DEL2", "DEL3", "DEL4", "DEL5", "NDA1", "NDA2"])
    parser.add_argument("--per-site", type=int, default=10)
    parser.add_argument("--strip-width", default="1", help="strip map folder strips-<w>")
    parser.add_argument("--maps", nargs="+", default=["strips", "lanes"], choices=["strips", "lanes"])
    parser.add_argument("--predictions", nargs="+", default=list(PREDICTIONS), choices=list(PREDICTIONS))
    parser.add_argument("--max-shift-k", type=int, default=2)
    parser.add_argument("--limits", default=os.path.join(PROJECT_ROOT, "data", "calibration", "limits.json"))
    parser.add_argument("--csv", default=None)
    parser.add_argument("--table", default=None)
    parser.add_argument("--slice", default=None, help="start:stop of the selected scenarios (split a run)")
    parser.add_argument("--from-csv", nargs="+", default=None,
                        help="build the table from these CSVs (e.g. runs split by site) instead of running")
    args = parser.parse_args()

    strip_dir = f"strips-{args.strip_width}"
    chosen = [] if args.from_csv else select_scenarios(args.scenarios, load_limits(args.limits), args.site,
                                                       args.per_site, strip_dir)
    if args.slice:
        start, stop = (int(x) if x else None for x in args.slice.split(":"))
        chosen = chosen[start:stop]
    if not args.from_csv:
        print(f"{len(chosen)} held-out scenarios ({strip_dir}), maps {args.maps}, predictions {args.predictions}",
              flush=True)
    rows = []
    for i, (strip_path, meta) in enumerate(chosen):
        for map_kind, prediction in itertools.product(args.maps, args.predictions):
            folder = strip_dir if map_kind == "strips" else "lanes"
            path = os.path.join(os.path.dirname(os.path.dirname(strip_path)), folder, os.path.basename(strip_path))
            try:
                new = run_scenario(path, prediction, map_kind, args.max_shift_k)
            except Exception as exc:  # recorded, the batch goes on
                new = [{"map": map_kind, "prediction": prediction, "error": f"{type(exc).__name__}: {exc}"}]
            for row in new:
                row.update(scenario=meta["scenario_id"], site=meta["site"], road_users=len(meta["obstacle_classes"]) - 1)
            rows += new
        print(f"  {i + 1}/{len(chosen)} {meta['scenario_id']}", flush=True)

    df = pd.concat([pd.read_csv(f) for f in args.from_csv], ignore_index=True) if args.from_csv \
        else pd.DataFrame(rows)
    if args.csv and not args.from_csv:
        os.makedirs(os.path.dirname(os.path.abspath(args.csv)), exist_ok=True)
        df.to_csv(args.csv, index=False)
    n_scenarios = int(df["scenario"].nunique())
    df["not_frozen"] = df["n_safe"] > 0
    keys = ["map", "actions", "prediction"]
    summary = []
    for key, g in df.dropna(subset=["actions"]).groupby(keys, sort=False):
        safe = [s for cell in g["safe"].fillna("") for s in cell.split(";") if s]
        lateral = pd.Series([s.split("|")[1] for s in safe]).value_counts(normalize=True) if safe else pd.Series()
        summary.append({**dict(zip(keys, key)), "scenarios": len(g),
                        "not_frozen_%": 100 * g["not_frozen"].mean(), "mean_safe": g["n_safe"].mean(),
                        "mean_available": g["available"].mean(), "build_s": g["build_s"].mean(),
                        "verify_s": g["verify_mean_s"].mean(),
                        "strips": g["strips"].mean() if g["strips"].notna().any() else "–",
                        "obstacles": g["obstacles"].mean(),
                        "safe_lateral_mix": ", ".join(f"{k} {100 * v:.0f}%" for k, v in lateral.items())})
    summary = pd.DataFrame(summary)
    errors = int(df["error"].notna().sum()) if "error" in df else 0
    text = [f"Held-out scenarios: {n_scenarios} ({strip_dir}), {errors} errors", "",
            markdown(summary, ["map", "actions", "prediction", "scenarios", "not_frozen_%", "mean_safe",
                               "mean_available", "build_s", "verify_s", "strips", "obstacles"], 2), "",
            markdown(summary, ["map", "actions", "prediction", "safe_lateral_mix"])]
    by_site = []
    for key, g in df.dropna(subset=["actions"]).groupby(keys + ["site"], sort=False):
        by_site.append({**dict(zip(keys + ["site"], key)), "not_frozen_%": 100 * g["not_frozen"].mean(),
                        "mean_safe": g["n_safe"].mean()})
    text += ["", markdown(pd.DataFrame(by_site), keys + ["site", "not_frozen_%", "mean_safe"], 1)]
    print("\n".join(text))
    if args.table:
        os.makedirs(os.path.dirname(os.path.abspath(args.table)), exist_ok=True)
        with open(args.table, "w") as handle:
            handle.write("\n".join(text) + "\n")


if __name__ == "__main__":
    main()
