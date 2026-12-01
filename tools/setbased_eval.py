"""
Set-based verification on converted IIT Delhi scenarios (Phase 3, C2).

For held-out scenarios (as in ``tools/coverage_test.py``) the original SanDRA
pipeline is built and all 9 action pairs are verified with set-based
prediction (h = 8) in each configuration:

* ``lanes_default``: lane map, original SanDRA SPOT setting (baseline E0);
* ``strips_default``: strip map, original SanDRA SPOT setting;
* ``strips_per_type``: strip map, ``spot_per_type`` (calibrated limits,
  no M3, entry phantoms, relevance filter);
* ``lanes_per_type``: lane map with ``spot_per_type``.

Reported per configuration and site: share of scenarios with at least one
safe pair (not frozen), mean number of safe pairs, verifier build time,
verification time per pair, and for per-type SPOT the obstacles predicted,
filtered and replaced by phantoms.

Example:
    python tools/setbased_eval.py --per-site 10 --csv outputs/phase3/setbased.csv \
        --table docs/india/tables/phase3_setbased.md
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

from sandra.config import PROJECT_ROOT, SanDRAConfiguration
from sandra.india.spot_limits import load_limits

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from coverage_test import markdown, select_scenarios  # noqa: E402
from golden_output import LATERAL, LONGITUDINAL, build_pipeline  # noqa: E402

CONFIGS = {
    "lanes_default": ("lanes", False),
    "strips_default": ("strips-1", False),
    "strips_per_type": ("strips-1", True),
    "lanes_per_type": ("lanes", True),
}


def run(path, per_type, h, overrides=None):
    config = SanDRAConfiguration()
    config.use_sonia, config.h, config.spot_per_type = True, h, per_type
    for key, value in (overrides or {}).items():
        setattr(config, key, value)
    start = time.perf_counter()
    with contextlib.redirect_stdout(io.StringIO()):
        _, verifier = build_pipeline(path, config)
    row = {"build_s": time.perf_counter() - start, "safe": [], "available": 0, "verify_s": []}
    for long_act, lat_act in itertools.product(LONGITUDINAL, LATERAL):
        start = time.perf_counter()
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                status = verifier.verify([long_act, lat_act]).value
        except AssertionError:  # no adjacent lane: SanDRA does not offer the action
            continue
        row["verify_s"].append(time.perf_counter() - start)
        row["available"] += 1
        if status == "safe":
            row["safe"].append(f"{long_act.value}|{lat_act.value}")
    if verifier.spot_log:
        row.update({f"spot_{k}": v for k, v in verifier.spot_log.items() if k != "level"})
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--scenarios", default=os.path.join(PROJECT_ROOT, "data", "scenarios", "india"))
    parser.add_argument("--site", nargs="+", default=["DEL2", "DEL3", "DEL4", "DEL5", "NDA1", "NDA2"])
    parser.add_argument("--per-site", type=int, default=10)
    parser.add_argument("--limits", default=os.path.join(PROJECT_ROOT, "data", "calibration", "limits.json"))
    parser.add_argument("--configs", nargs="+", default=list(CONFIGS)[:3], choices=list(CONFIGS))
    parser.add_argument("--horizon", type=int, default=8)
    parser.add_argument("--safe-distance", action="store_true", help="per-type: keep SPOT's M3 (ablation)")
    parser.add_argument("--entry-zone", type=float, default=None, help="per-type: override spot_entry_zone")
    parser.add_argument("--csv", default=None)
    parser.add_argument("--table", default=None)
    args = parser.parse_args()

    chosen = select_scenarios(args.scenarios, load_limits(args.limits), args.site, args.per_site, "strips-1")
    print(f"{len(chosen)} held-out scenarios, configs {args.configs}", flush=True)
    rows = []
    for i, (strip_path, meta) in enumerate(chosen):
        for name in args.configs:
            map_dir, per_type = CONFIGS[name]
            path = os.path.join(os.path.dirname(os.path.dirname(strip_path)), map_dir, os.path.basename(strip_path))
            try:
                overrides = {}
                if args.safe_distance:
                    overrides["spot_safe_distance"] = True
                if args.entry_zone is not None:
                    overrides["spot_entry_zone"] = args.entry_zone
                row = run(path, per_type, args.horizon, overrides if per_type else None)
            except Exception as exc:  # recorded, the batch goes on
                row = {"error": f"{type(exc).__name__}: {exc}"}
            row.update(config=name, scenario=meta["scenario_id"], site=meta["site"],
                       road_users=len(meta["obstacle_classes"]) - 1)
            rows.append(row)
        print(f"  {i + 1}/{len(chosen)} {meta['scenario_id']}: "
              + ", ".join(f"{r['config']} {len(r.get('safe', []))}" for r in rows[-len(args.configs):]), flush=True)

    df = pd.DataFrame(rows)
    df["n_safe"] = df["safe"].map(lambda s: len(s) if isinstance(s, list) else 0)
    df["not_frozen"] = df["n_safe"] > 0
    df["verify_mean_s"] = df["verify_s"].map(lambda s: sum(s) / len(s) if isinstance(s, list) and s else float("nan"))
    if args.csv:
        os.makedirs(os.path.dirname(os.path.abspath(args.csv)), exist_ok=True)
        out = df.copy()
        out["safe"] = out["safe"].map(lambda s: ";".join(s) if isinstance(s, list) else "")
        out.drop(columns=["verify_s"]).to_csv(args.csv, index=False)

    def block(g, keys):
        entry = dict(zip(keys, g.name if isinstance(g.name, tuple) else (g.name,)))
        entry.update({
            "scenarios": len(g),
            "errors": int(g["error"].notna().sum()) if "error" in g else 0,
            "not_frozen_%": 100 * g["not_frozen"].mean(),
            "mean_safe_pairs": g["n_safe"].mean(),
            "build_s": g["build_s"].mean(),
            "verify_s": g["verify_mean_s"].mean(),
        })
        for key in ("spot_present", "spot_relevant", "spot_filtered", "spot_late_replaced", "spot_late_kept",
                    "spot_phantoms"):
            if key in g and g[key].notna().any():
                entry[key.replace("spot_", "")] = g[key].mean()
        return entry

    overall = pd.DataFrame([block(g, ["config"]) for _, g in df.groupby("config", sort=False)
                            if not setattr(g, "name", g["config"].iloc[0])])
    by_site = pd.DataFrame([block(g, ["config", "site"]) for _, g in df.groupby(["config", "site"], sort=False)
                            if not setattr(g, "name", (g["config"].iloc[0], g["site"].iloc[0]))])
    columns = ["config", "scenarios", "errors", "not_frozen_%", "mean_safe_pairs", "build_s", "verify_s"]
    extra = [c for c in ("present", "relevant", "filtered", "late_replaced", "late_kept", "phantoms") if c in overall]
    variant = (" (per-type ablation: M3 " + ("on" if args.safe_distance else "off") + ", entry zone "
               + ("default" if args.entry_zone is None else f"{args.entry_zone:g} m") + ")")
    text = [f"Held-out scenarios: {len(chosen)}, set-based prediction, h = {args.horizon} (Δt = 0.2 s){variant}", "",
            markdown(overall.fillna("–"), columns + extra, 2), "",
            markdown(by_site, ["config", "site", "scenarios", "not_frozen_%", "mean_safe_pairs", "build_s"], 1)]
    print("\n".join(text))
    if args.table:
        os.makedirs(os.path.dirname(os.path.abspath(args.table)), exist_ok=True)
        with open(args.table, "w") as handle:
            handle.write("\n".join(text) + "\n")


if __name__ == "__main__":
    main()
