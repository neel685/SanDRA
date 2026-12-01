"""
Figure of the SPOT coverage test: step coverage and mean occupancy area per
vehicle class, for selected configurations of ``tools/coverage_test.py``.

Example:
    python tools/plot_coverage.py --csv outputs/coverage/strips_p99.csv \
        --out docs/india/figures/phase2_coverage.png
"""

import argparse
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

# categorical slots 1-3 of the reference palette, with marker shapes as a
# second encoding
STYLE = {
    "default": ("#257de0", "o", "SanDRA default (a_max 12, v_max 30)"),
    "per_type": ("#f47230", "s", "per-type p99, M3 on"),
    "per_type_free": ("#00b894", "^", "per-type p99, M3 off, lane changes allowed"),
}
CLASSES = ["M2W", "M3W", "Car", "LCV", "Bus", "HCV", "Bicycle", "Pedestrian"]
TEXT, MUTED, GRID = "#191919", "#666666", "#e5e5e5"


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--csv", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--configs", nargs="+", default=list(STYLE))
    args = parser.parse_args()

    df = pd.read_csv(args.csv)
    df = df[df["config"].isin(args.configs)]
    stats = df.groupby(["config", "class"]).agg(
        steps=("steps", "sum"), covered=("covered_steps", "sum"), area=("mean_area", "mean"),
        vehicles=("obstacle", "size")).reset_index()
    stats["coverage"] = 100 * stats["covered"] / stats["steps"]
    classes = [c for c in CLASSES if c in set(stats["class"])]
    x = np.arange(len(classes))

    plt.rcParams.update({"font.size": 9, "text.color": TEXT, "axes.labelcolor": TEXT,
                         "xtick.color": MUTED, "ytick.color": MUTED, "axes.edgecolor": GRID})
    fig, (top, bottom) = plt.subplots(2, 1, figsize=(10, 6.4), sharex=True)
    width = 0.8 / len(args.configs)
    for i, config in enumerate(args.configs):
        colour, marker, label = STYLE[config]
        s = stats[stats["config"] == config].set_index("class").reindex(classes)
        offset = (i - (len(args.configs) - 1) / 2) * width
        top.plot(x + offset, s["coverage"], linestyle="none", marker=marker, markersize=8, color=colour,
                 markeredgecolor="white", markeredgewidth=1.5, label=label, zorder=3)
        bottom.bar(x + offset, s["area"], width=width - 0.03, color=colour, label=label, zorder=3)
    top.axhline(99, color=MUTED, linewidth=1, linestyle=(0, (4, 3)), zorder=2)
    top.text(len(classes) - 0.5, 99.05, "target 99 %", ha="right", va="bottom", color=MUTED, fontsize=8)
    top.set_ylabel("steps covered [%]")
    top.set_ylim(min(93.0, stats["coverage"].min() - 0.5), 100.4)
    bottom.set_ylabel("mean occupancy area [m²]")
    counts = stats.groupby("class")["vehicles"].max().reindex(classes)
    bottom.set_xticks(x, [f"{c}\n(n = {int(n)})" for c, n in counts.items()])
    for ax in (top, bottom):
        ax.grid(axis="y", color=GRID, linewidth=0.8, zorder=0)
        ax.spines[["top", "right"]].set_visible(False)
        ax.tick_params(length=0)
    top.legend(loc="lower left", frameon=False, ncol=1)
    top.set_title("SPOT occupancy on held-out IIT Delhi data, strip map, h = 8 (1.6 s)", loc="left", fontsize=10)
    fig.text(0.01, 0.005, "Bicycle and pedestrian limits are uncalibrated cautious defaults (too few tracks).",
             color=MUTED, fontsize=8)
    fig.tight_layout(rect=(0, 0.02, 1, 1))
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    fig.savefig(args.out, dpi=130)
    print(f"written {args.out}")


if __name__ == "__main__":
    main()
