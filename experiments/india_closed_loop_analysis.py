"""
Metrics of the non-reactive closed-loop evaluation on Indian data
(Phase 7, Level 2), in the format of the paper's Table IV.

Reads the per-step logs (``steps/*.jsonl``) and ``runs.jsonl`` of
``tools/closed_loop_eval.py``. Per run: success (30 steps without
collision), collision-free steps, steps compliant with each rule (monitored
robustness >= 0, or no target), success steps (collision-free and all
rules compliant), travelled distance, fail-safe rate, runtime, and the
robustness of G(rule) (the minimum over the run). Reported as mean ± std
over the runs (5 egos per setting, 1 run each); success rates with 95 %
Wilson intervals. Hits from behind by recorded followers (which do not react
to the ego vehicle) are not at fault: they are counted separately and do not
end the run.

Example:
    python experiments/india_closed_loop_analysis.py results/phase7_closed_loop \
        --table docs/india/tables/phase7_closed_loop.md --figures docs/india/figures
"""

import argparse
import glob
import json
import os

import numpy as np
import pandas as pd

RULES = ["RIN_1", "RIN_2", "RIN_3", "RIN_4", "RIN_5"]
ORDER = ["E0", "E3", "E4", "E5", "B1", "B2"]
STEPS = 30


def wilson(k, n, z=1.96):
    if n == 0:
        return np.nan, np.nan
    p = k / n
    centre = (p + z * z / (2 * n)) / (1 + z * z / n)
    half = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return 100 * (centre - half), 100 * (centre + half)


def pm(series, digits=1):
    s = pd.Series(series).dropna()
    if not len(s):
        return "-"
    return f"{s.mean():.{digits}f} ± {s.std(ddof=1) if len(s) > 1 else 0:.{digits}f}"


def markdown(frame):
    columns = list(frame.columns)
    lines = ["| " + " | ".join(map(str, columns)) + " |", "|" + "---|" * len(columns)]
    for _, row in frame.iterrows():
        lines.append("| " + " | ".join(f"{v:.2f}" if isinstance(v, float) else str(v) for v in row) + " |")
    return "\n".join(lines)


def load(directory):
    steps = []
    for name in glob.glob(os.path.join(directory, "steps", "*.jsonl")):
        steps += [json.loads(line) for line in open(name)]
    runs = [json.loads(line) for line in open(os.path.join(directory, "runs.jsonl"))]
    return pd.DataFrame(steps), pd.DataFrame(runs)


def per_run(steps, runs):
    finished = runs[runs["error"].isna()] if "error" in runs else runs
    rows = []
    for run_id, g in steps.groupby("run_id"):
        if run_id not in set(finished["run_id"]):
            continue
        g = g.sort_values("t")
        collided = bool(g["collision"].astype(bool).any())  # at fault (ahead or beside)
        rear_hits = int(g["rear_hit"].fillna(False).astype(bool).sum()) if "rear_hit" in g else 0
        compliant = {r: (g[f"rob_{r}"].isna() | (g[f"rob_{r}"] >= -1e-6)) for r in RULES}
        all_ok = np.logical_and.reduce([compliant[r] for r in RULES])
        free = ~g["collision"].astype(bool)  # rear hits do not count as collisions of the ego vehicle
        row = {"run_id": run_id, "experiment": g["experiment"].iloc[0], "setting": g["setting"].iloc[0],
               "scenario": g["scenario"].iloc[0], "steps": len(g), "success": (not collided) and len(g) >= STEPS,
               "collision": collided, "rear_hits": rear_hits, "collision_free_steps": int(free.sum()),
               "success_steps": int((free & all_ok).sum()), "distance": float(g["distance"].iloc[-1]),
               "fail_safe_rate": 100 * g["fail_safe"].fillna(True).astype(bool).mean(),
               "emergency_rate": 100 * g.get("emergency_brake", pd.Series(dtype=float)).fillna(False).astype(bool).mean()
               if "emergency_brake" in g else 0.0,
               "off_road_steps": int(g["off_road"].astype(bool).sum()),
               "llm_s": g["llm_s"].mean() if "llm_s" in g else np.nan,
               "llm_errors": int(g["llm_error"].notna().sum()) if "llm_error" in g else 0,
               "verify_s": g["verify_s"].mean() if "verify_s" in g else np.nan,
               "obstacles": g["obstacles"].mean() if "obstacles" in g else np.nan,
               "step_errors": int(g["step_error"].notna().sum()) if "step_error" in g else 0,
               "v_mean": g["v"].mean()}
        for r in RULES:
            row[f"{r}_steps"] = int(compliant[r].sum())
            rob = g[f"rob_{r}"].dropna()
            row[f"{r}_rob"] = float(rob.min()) if len(rob) else np.nan
        # rule relaxation on the steps where a ranked action verified (on fail-safe steps every rule was dropped
        # without success; those are counted by the fail-safe rate)
        verified = g[g["verified_id"].notna()] if "verified_id" in g else g.iloc[:0]
        dropped = verified["dropped_rules"].fillna("") if "dropped_rules" in verified and len(verified) \
            else pd.Series([""])
        row["relaxed_steps_pct"] = 100 * (dropped != "").mean()
        for r in RULES:
            row[f"dropped_{r}_pct"] = 100 * dropped.str.contains(r).mean()
        rows.append(row)
    return pd.DataFrame(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("directory")
    parser.add_argument("--table", default=None)
    parser.add_argument("--figures", default=None)
    args = parser.parse_args()

    steps, runs = load(args.directory)
    df = per_run(steps, runs)
    experiments = [e for e in ORDER if e in set(df["experiment"])]
    crashed = runs[runs["error"].notna()] if "error" in runs else runs.iloc[:0]
    out = [f"Runs: {len(df)} finished, {len(crashed)} crashed (process error). dt = 0.2 s, {STEPS} decisions "
           "per run, h = 8 (set-based), k = 3, qwen3:8b. Mean ± std over runs (one run per ego vehicle; "
           "5 egos per setting). Success = 30 steps without an at-fault collision (with a road user ahead or "
           "beside). A recorded follower cannot react to the ego vehicle; when it runs into it from behind the "
           "hit is counted (rear hits), the follower is taken out of the replay and the run goes on."]

    out += ["", "### Table IV format", ""]
    rows = []
    for e in experiments:
        g = df[df["experiment"] == e]
        k = int(g["success"].sum())
        lo, hi = wilson(k, len(g))
        succ = g[g["success"]]
        rows.append({"experiment": e, "runs": len(g), "success_%": f"{100 * k / len(g):.1f} [{lo:.0f}, {hi:.0f}]",
                     "at-fault collisions": int(g["collision"].sum()),
                     "rear hits by followers (runs)": f"{int(g['rear_hits'].sum())} ({int((g['rear_hits'] > 0).sum())})",
                     "collision_free_steps": pm(g["collision_free_steps"]),
                     **{f"{r}_steps": pm(g[f"{r}_steps"]) for r in RULES},
                     "success_steps": pm(g["success_steps"]),
                     "distance_m (successful)": pm(succ["distance"]),
                     "fail_safe_%": pm(g["fail_safe_rate"])})
    out.append(markdown(pd.DataFrame(rows)))

    out += ["", "### Per setting (success %, fail-safe %, distance of successful runs)", ""]
    rows = []
    for (e, s), g in df.groupby(["experiment", "setting"]):
        succ = g[g["success"]]
        rows.append({"experiment": e, "setting": s, "runs": len(g), "success_%": f"{100 * g['success'].mean():.0f}",
                     "collisions": int(g["collision"].sum()), "rear_hits": int(g["rear_hits"].sum()), "fail_safe_%": pm(g["fail_safe_rate"]),
                     "distance_m": pm(succ["distance"]), "v_mean": pm(g["v_mean"], 2)})
    rows.sort(key=lambda r: (ORDER.index(r["experiment"]), r["setting"]))
    out.append(markdown(pd.DataFrame(rows)))

    out += ["", "### Rule robustness of G(rule) over a run (min over steps; > 0 satisfied) and rule relaxation "
            "(% of the steps with a verified action on which rules were dropped)", ""]
    rows = []
    for e in experiments:
        g = df[df["experiment"] == e]
        rows.append({"experiment": e, **{f"{r}_rob": pm(g[f"{r}_rob"], 2) for r in RULES},
                     "steps_with_dropped_rule_%": pm(g["relaxed_steps_pct"]),
                     **{f"drop_{r}_%": f"{g[f'dropped_{r}_pct'].mean():.1f}" for r in RULES}})
    out.append(markdown(pd.DataFrame(rows)))

    out += ["", "### Runtime and robustness of the runner", ""]
    rows = []
    for e in experiments:
        g = df[df["experiment"] == e]
        sub = steps[steps["experiment"] == e]
        rows.append({"experiment": e, "llm_s": pm(sub["llm_s"], 2) if "llm_s" in sub else "-",
                     "verify_s (all candidates of a step)": pm(sub["verify_s"], 3),
                     "emergency_stop_%": pm(g["emergency_rate"]), "off_road_steps": int(g["off_road_steps"].sum()),
                     "llm_errors": int(g["llm_errors"].sum()), "step_errors": int(g["step_errors"].sum())})
    out.append(markdown(pd.DataFrame(rows)))

    # action distribution
    out += ["", "### Executed actions (% of steps)", ""]
    rows = []
    for e in experiments:
        sub = steps[steps["experiment"] == e]
        top = sub["executed"].value_counts(normalize=True) * 100
        rows += [{"experiment": e, "action": a, "pct": round(p, 1)} for a, p in top.head(6).items()]
    out.append(markdown(pd.DataFrame(rows)))

    # hypotheses
    out += ["", "### Hypotheses", ""]

    def get(e, col):
        g = df[df["experiment"] == e]
        return g[col].mean() if len(g) else np.nan

    lines = []
    if {"E0", "E3", "E5"} <= set(experiments):
        lines.append(f"- H2: fail-safe rate E0 {get('E0', 'fail_safe_rate'):.1f} %, E3 {get('E3', 'fail_safe_rate'):.1f} %, "
                     f"E5 {get('E5', 'fail_safe_rate'):.1f} %; distance E0 {get('E0', 'distance'):.1f} m, "
                     f"E3 {get('E3', 'distance'):.1f} m, E5 {get('E5', 'distance'):.1f} m (all runs); collisions "
                     f"E3 {int(df[df.experiment == 'E3'].collision.sum())}, E5 {int(df[df.experiment == 'E5'].collision.sum())}.")
    if {"E4", "E5"} <= set(experiments):
        s3 = df[df["setting"] == "S3"]
        lines.append(f"- H4 (S3): fail-safe rate E4 {s3[s3.experiment == 'E4'].fail_safe_rate.mean():.1f} %, "
                     f"E5 {s3[s3.experiment == 'E5'].fail_safe_rate.mean():.1f} %.")
    if {"B1", "E5"} <= set(experiments):
        lines.append(f"- H5: collisions B1 {int(df[df.experiment == 'B1'].collision.sum())} "
                     f"vs E5 {int(df[df.experiment == 'E5'].collision.sum())}; success steps B1 "
                     f"{get('B1', 'success_steps'):.1f} vs E5 {get('E5', 'success_steps'):.1f}.")
    out += lines

    text = "\n".join(out)
    print(text)
    if args.table:
        os.makedirs(os.path.dirname(os.path.abspath(args.table)), exist_ok=True)
        with open(args.table, "w") as handle:
            handle.write(text + "\n")
        df.to_csv(os.path.splitext(args.table)[0] + "_runs.csv", index=False)
    if args.figures:
        plot(df, steps, experiments, args.figures)


def plot(df, steps, experiments, directory):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    os.makedirs(directory, exist_ok=True)
    settings = ["S1", "S2", "S3"]
    colors = {"S1": "#257de0", "S2": "#f47230", "S3": "#00b894"}
    fig, ax = plt.subplots(figsize=(7, 3.6))
    width = 0.26
    x = np.arange(len(experiments))
    for i, s in enumerate(settings):
        means = [df[(df.experiment == e) & (df.setting == s)]["fail_safe_rate"].mean() for e in experiments]
        ax.bar(x + (i - 1) * width, means, width - 0.02, color=colors[s], label=s)
    ax.set_xticks(x, experiments)
    ax.set_ylabel("fail-safe steps [%]")
    ax.set_ylim(0, 100)
    ax.set_title("Closed loop: fail-safe rate per experiment and setting", fontsize=10)
    ax.grid(axis="y", alpha=0.3)
    ax.legend(frameon=False, fontsize=8, ncol=3)
    fig.tight_layout()
    fig.savefig(os.path.join(directory, "phase7_fail_safe_rate.png"), dpi=150)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(6, 3.6))
    sub = steps[steps["experiment"].isin(["E3", "E4", "E5", "B2"])]
    ax.scatter(sub["obstacles"], sub["verify_s"], s=6, alpha=0.5, color="#257de0")
    ax.set_xlabel("road users in the scenario at the decision step")
    ax.set_ylabel("verification time of a step [s]")
    ax.set_title("Closed loop: verification time vs road users (per-type SPOT, h = 8)", fontsize=10)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(directory, "phase7_runtime_vs_obstacles.png"), dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    main()
