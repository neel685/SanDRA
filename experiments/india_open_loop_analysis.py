"""
Metrics of the open-loop evaluation on Indian data (Phase 7, Level 1).

Reads ``open_loop.csv`` of ``tools/open_loop_eval.py`` (one row per
scenario, experiment, prompt variant and LLM repetition; columns as in
``mona_analysis.py``) and writes markdown tables: the main experiments
(rates with 95 % Wilson intervals), per setting, the prompt ablations, the
LLM variance over repetitions, B1/B2, the rule relaxation statistics, the
action distribution and the verification time against the number of road
users.

Example:
    python experiments/india_open_loop_analysis.py results/phase7_open_loop/open_loop.csv \
        --table docs/india/tables/phase7_open_loop.md --figures docs/india/figures
"""

import argparse
import os

import numpy as np
import pandas as pd

METRICS = ["Safe_Top1", "Safe_TopK", "Safe_TopK_FS", "Match_Top1", "Match_TopK"]
MAIN = ["E0", "E1", "E4", "E5", "B1", "B2"]


def wilson(k, n, z=1.96):
    if n == 0:
        return np.nan, np.nan
    p = k / n
    centre = (p + z * z / (2 * n)) / (1 + z * z / n)
    half = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return 100 * (centre - half), 100 * (centre + half)


def rate(series):
    s = series.dropna().astype(bool)
    lo, hi = wilson(int(s.sum()), len(s))
    return f"{100 * s.mean():.1f} [{lo:.0f}, {hi:.0f}]" if len(s) else "-"


def markdown(frame):
    columns = list(frame.columns)
    lines = ["| " + " | ".join(map(str, columns)) + " |", "|" + "---|" * len(columns)]
    for _, row in frame.iterrows():
        lines.append("| " + " | ".join(f"{v:.2f}" if isinstance(v, float) else str(v) for v in row) + " |")
    return "\n".join(lines)


def to_bool(df):
    for column in METRICS + ["label_safe", "label_safe_rules", "collision", "rule_violation"]:
        if column in df:
            df[column] = df[column].map(lambda x: None if pd.isna(x) else str(x).strip().lower() in ("true", "1"))
    return df


def table_rates(df, keys):
    rows = []
    for key, g in df.groupby(keys, sort=False):
        key = key if isinstance(key, tuple) else (key,)
        rows.append({**dict(zip(keys, key)), "n": len(g), **{m: rate(g[m]) for m in METRICS}})
    return pd.DataFrame(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("csv")
    parser.add_argument("--table", default=None)
    parser.add_argument("--figures", default=None)
    args = parser.parse_args()

    df = to_bool(pd.read_csv(args.csv))
    errors = df[df["experiment"] == "error"]
    df = df[df["experiment"] != "error"]
    df["rep"] = df["rep"].astype(int)
    first = df[df["rep"] == 0]
    out = []
    n_scen = first["scenario"].nunique()
    out.append(f"Scenarios: {n_scen} (held-out, dt = 0.04 s, h = 25, k = 3, qwen3:8b), {len(errors)} with errors. "
               "Rates in % with 95 % Wilson intervals. Safe_* uses the recorded trajectories as most-likely "
               "prediction; Match_* compares with the trajectory label (E0: lane label, others: strip label).")

    out += ["", "### Main experiments", ""]
    main_df = first[first["experiment"].isin(MAIN)]
    main_df = main_df.assign(experiment=pd.Categorical(main_df["experiment"], MAIN, ordered=True))
    out.append(markdown(table_rates(main_df.sort_values("experiment"), ["experiment"])))

    out += ["", "### Per setting", ""]
    out.append(markdown(table_rates(main_df.sort_values(["experiment", "setting"]), ["experiment", "setting"])))

    # labels
    out += ["", "### Labels", ""]
    strip = first[first["experiment"] == "E1"]
    lane = first[first["experiment"] == "E0"]
    out.append(markdown(pd.DataFrame([
        {"map": "strip", "n": len(strip), "label_safe": rate(strip["label_safe"]),
         "label_safe_rules": rate(strip["label_safe_rules"]),
         "label_unknown_%": f"{100 * strip['label'].str.contains('unknown').mean():.1f}"},
        {"map": "lane", "n": len(lane), "label_safe": rate(lane["label_safe"]), "label_safe_rules": "-",
         "label_unknown_%": f"{100 * lane['label'].str.contains('unknown').mean():.1f}"}])))

    # B1 and E5 details
    out += ["", "### B1 (unverified top-1), E5 rule relaxation", ""]
    b1 = first[first["experiment"] == "B1"]
    e5 = first[first["experiment"] == "E5"]
    b2 = first[first["experiment"] == "B2"]
    out.append(markdown(pd.DataFrame([
        {"quantity": "B1 top-1 collides with a recorded trajectory", "value": rate(b1["collision"])},
        {"quantity": "B1 top-1 collision-free but violates a rule", "value": rate(b1["rule_violation"])},
        {"quantity": "B2 random top-1 collides", "value": rate(b2["collision"])},
        {"quantity": "E5 scenarios with a dropped rule", "value": rate(e5["rules_kept"] < 5)},
        {"quantity": "E5 mean rules kept (of 5)", "value": f"{e5['rules_kept'].mean():.2f}"},
        {"quantity": "B2 mean rules kept (of 5)", "value": f"{b2['rules_kept'].mean():.2f}"}])))
    dropped = e5["dropped_rules"].dropna()
    counts = pd.Series([r for item in dropped for r in str(item).split(";") if r]).value_counts()
    if len(counts):
        out += ["", "Rules dropped by E5 relaxation [% of scenarios]: " +
                ", ".join(f"{r} {100 * c / len(e5):.1f}" for r, c in counts.items())]

    # ablations
    ablations = first[first["experiment"].str.startswith("A_")]
    if len(ablations):
        subset = ablations["scenario"].unique()
        base = first[first["scenario"].isin(subset) & first["experiment"].isin(["E1", "E4"])]
        base = base.assign(experiment="A_strip_" + base["experiment"])
        both = pd.concat([base, ablations])
        both = both.assign(prompt=both["experiment"].str.extract(r"A_(.*)_E\d")[0],
                           verification=both["experiment"].str.extract(r"_(E\d)$")[0])
        out += ["", f"### Prompt ablations ({len(subset)} scenarios; verification E1 = no rules, E4 = R_IN1-5)", ""]
        out.append(markdown(table_rates(both.sort_values(["verification", "prompt"]), ["verification", "prompt"])))

    # LLM variance
    reps = df[(df["experiment"] == "E1")]
    counts = reps.groupby("scenario")["rep"].nunique()
    repeated = counts[counts > 1].index
    if len(repeated):
        r = reps[reps["scenario"].isin(repeated)]
        per_rep = r.groupby("rep")[METRICS].mean() * 100
        out += ["", f"### LLM variance (strip prompt, E1, {len(repeated)} scenarios x {r['rep'].nunique()} runs)", ""]
        stats = pd.DataFrame({m: [f"{per_rep[m].mean():.1f} ± {per_rep[m].std(ddof=1):.1f}"] for m in METRICS})
        out.append(markdown(stats))
        top1 = r.assign(top1=r["Longitudinal_1"] + "|" + r["Lateral_1"]).groupby("scenario")["top1"].nunique()
        out += ["", f"Same top-1 action in all repetitions: {100 * (top1 == 1).mean():.1f} % of the scenarios."]

    # action distribution
    out += ["", "### Action distribution (top-1, % of scenarios)", ""]
    rows = []
    for experiment in ["E0", "E1", "B2"]:
        g = first[first["experiment"] == experiment]
        top = (g["Longitudinal_1"] + "|" + g["Lateral_1"]).value_counts(normalize=True) * 100
        rows += [{"experiment": experiment, "action": a, "pct": round(p, 1)} for a, p in top.head(8).items()]
    labels = strip["label"].value_counts(normalize=True) * 100
    rows += [{"experiment": "label (strip)", "action": a, "pct": round(p, 1)} for a, p in labels.head(6).items()]
    out.append(markdown(pd.DataFrame(rows)))

    # runtime
    out += ["", "### Runtime", ""]
    e1 = first[first["experiment"] == "E1"]
    e1 = e1.assign(obstacle_bin=pd.cut(e1["obstacles"], [0, 10, 20, 30, 50, 200]))
    timing = e1.groupby("obstacle_bin", observed=True).agg(n=("scenario", "size"), verify_s=("verify_s", "mean"),
                                                           strips=("strips", "mean"), build_s=("build_s", "mean"))
    out.append(markdown(timing.reset_index().astype({"obstacle_bin": str})))
    llm = first.groupby("variant")["llm_s"].agg(["mean", "std"]).dropna().reset_index()
    out += ["", "LLM query time [s] (up to 6 requests sharing one GPU, see the single-request latency): " +
            ", ".join(f"{r.variant} {r['mean']:.1f} ± {r['std']:.1f}" for _, r in llm.iterrows())]
    e0 = first[first["experiment"] == "E0"]
    out += [f"Verification time per pair [s]: lane map {e0['verify_s'].mean():.3f} ± {e0['verify_s'].std():.3f}, "
            f"strip map {e1['verify_s'].mean():.3f} ± {e1['verify_s'].std():.3f}."]

    text = "\n".join(out)
    print(text)
    if args.table:
        os.makedirs(os.path.dirname(os.path.abspath(args.table)), exist_ok=True)
        with open(args.table, "w") as handle:
            handle.write(text + "\n")
    if args.figures:
        plot(first, args.figures)


def plot(first, directory):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    os.makedirs(directory, exist_ok=True)
    e1 = first[first["experiment"] == "E1"]
    e0 = first[first["experiment"] == "E0"]
    fig, ax = plt.subplots(figsize=(6, 3.6))
    ax.scatter(e1["obstacles"], e1["verify_s"], s=12, color="#257de0", label="strip map (E1/E4/E5)")
    ax.scatter(e0["obstacles"], e0["verify_s"], s=12, color="#f47230", marker="s", label="lane map (E0)")
    ax.set_xlabel("road users in the scenario")
    ax.set_ylabel("mean verification time per pair [s]")
    ax.set_title("Open loop: verification time vs road users (h = 25, dt = 0.04 s)", fontsize=10)
    ax.grid(alpha=0.3)
    ax.legend(frameon=False, fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(directory, "phase7_open_loop_runtime.png"), dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    main()
