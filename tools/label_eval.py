"""
Strip action labels of the recorded ego trajectories and their verification
(Phase 6, C5).

For the held-out scenarios of ``tools/coverage_test.py`` the ego vehicle's
recorded trajectory is labelled with ``StripTrajectoryLabeler`` over the
verification horizon of each setting, and the labelled pair is verified:

* ``most_likely``: recorded trajectories of the others, h = 15, no rules;
* ``most_likely_rules``: as most_likely with R_IN1-R_IN5;
* ``per_type_follower``: per-type SPOT (strict), h = 8, follower
  responsibility, no rules.

The share of labels that verify is how often the verifier accepts what the
human driver did; labels are the ground truth for top-k accuracy (Phase 7).

Example:
    python tools/label_eval.py --csv outputs/phase6/label_eval.csv \
        --table docs/india/tables/phase6_labels.md
"""

import argparse
import contextlib
import io
import os
import sys

import pandas as pd

from sandra.actions import LateralAction, LongitudinalAction
from sandra.config import PROJECT_ROOT, SanDRAConfiguration
from sandra.india.pipeline import build_pipeline
from sandra.india.spot_limits import load_limits
from sandra.labeler import StripTrajectoryLabeler
from sandra.rules import INDIAN_RULES
from sandra.utility.general import extract_ego_vehicle
from sandra.verifier import VerificationStatus

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from coverage_test import markdown, select_scenarios  # noqa: E402

SETTINGS = {
    "most_likely": dict(use_sonia=False, spot_per_type=False, h=15, follower_responsible=False, rules=False),
    "most_likely_rules": dict(use_sonia=False, spot_per_type=False, h=15, follower_responsible=False, rules=True),
    "per_type_follower": dict(use_sonia=True, spot_per_type=True, h=8, follower_responsible=True, rules=False),
}


def run_scenario(path, setting, max_shift_k):
    spec = dict(SETTINGS[setting])
    rules = INDIAN_RULES if spec.pop("rules") else []
    config = SanDRAConfiguration()
    for key, value in spec.items():
        setattr(config, key, value)
    config.use_strips, config.rule_set, config.use_rules_in_reach = True, "india", True
    config.max_shift_k = max_shift_k
    with contextlib.redirect_stdout(io.StringIO()):
        describer, verifier, net = build_pipeline(path, config)
    ego = extract_ego_vehicle(describer.scenario, describer.planning_problem)
    labeler = StripTrajectoryLabeler(config, describer.scenario)
    longitudinal = labeler.longitudinal_label(ego)
    satisfied = labeler.satisfied_strip_actions(ego, net)
    lateral = satisfied[0] if satisfied else LateralAction.UNKNOWN
    status = None
    if lateral != LateralAction.UNKNOWN and longitudinal not in (LongitudinalAction.UNKNOWN,):
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                status = verifier.verify([longitudinal, lateral], rules=list(rules)).value
        except Exception as exc:  # e.g. STOP not verifiable here
            status = f"error: {type(exc).__name__}"
    return {"setting": setting, "longitudinal": longitudinal.value, "lateral": lateral.value,
            "satisfied": ";".join(a.value for a in satisfied), "n_satisfied": len(satisfied),
            "available": len(net.available_actions()), "status": status}


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--scenarios", default=os.path.join(PROJECT_ROOT, "data", "scenarios", "india"))
    parser.add_argument("--site", nargs="+", default=["DEL2", "DEL3", "DEL4", "DEL5", "NDA1", "NDA2"])
    parser.add_argument("--per-site", type=int, default=10)
    parser.add_argument("--strip-width", default="1")
    parser.add_argument("--settings", nargs="+", default=list(SETTINGS), choices=list(SETTINGS))
    parser.add_argument("--max-shift-k", type=int, default=2)
    parser.add_argument("--limits", default=os.path.join(PROJECT_ROOT, "data", "calibration", "limits.json"))
    parser.add_argument("--csv", default=None)
    parser.add_argument("--table", default=None)
    args = parser.parse_args()

    strip_dir = f"strips-{args.strip_width}"
    chosen = select_scenarios(args.scenarios, load_limits(args.limits), args.site, args.per_site, strip_dir)
    rows = []
    for i, (path, meta) in enumerate(chosen):
        for setting in args.settings:
            try:
                row = run_scenario(path, setting, args.max_shift_k)
            except Exception as exc:
                row = {"setting": setting, "error": f"{type(exc).__name__}: {exc}"}
            row.update(scenario=meta["scenario_id"], site=meta["site"])
            rows.append(row)
        print(f"  {i + 1}/{len(chosen)} {meta['scenario_id']}", flush=True)
    df = pd.DataFrame(rows)
    if args.csv:
        os.makedirs(os.path.dirname(os.path.abspath(args.csv)), exist_ok=True)
        df.to_csv(args.csv, index=False)

    errors = int(df["error"].notna().sum()) if "error" in df else 0
    ok = df.dropna(subset=["lateral"])
    summary = ok.groupby("setting", sort=False).agg(
        scenarios=("scenario", "nunique"),
        unknown_lateral_pct=("lateral", lambda s: 100 * (s == "unknown").mean()),
        several_actions_pct=("n_satisfied", lambda s: 100 * (s > 1).mean()),
        label_safe_pct=("status", lambda s: 100 * (s == VerificationStatus.SAFE.value).mean()),
        label_unsafe_pct=("status", lambda s: 100 * (s == VerificationStatus.UNSAFE.value).mean()),
    ).reset_index()
    lateral = (ok.groupby(["setting", "lateral"]).size() / ok.groupby("setting").size() * 100).rename("pct")
    longitudinal = (ok.groupby(["setting", "longitudinal"]).size() / ok.groupby("setting").size() * 100).rename("pct")
    text = [f"Held-out scenarios: {len(chosen)} ({strip_dir}), {errors} errors. Label = recorded ego trajectory "
            "over the setting's horizon; label_safe = the labelled pair verifies.", "",
            markdown(summary, list(summary.columns), 1), "",
            "Lateral labels [% of scenarios]:", "",
            markdown(lateral.reset_index(), ["setting", "lateral", "pct"], 1), "",
            "Longitudinal labels [% of scenarios]:", "",
            markdown(longitudinal.reset_index(), ["setting", "longitudinal", "pct"], 1)]
    print("\n".join(text))
    if args.table:
        os.makedirs(os.path.dirname(os.path.abspath(args.table)), exist_ok=True)
        with open(args.table, "w") as handle:
            handle.write("\n".join(text) + "\n")


if __name__ == "__main__":
    main()
