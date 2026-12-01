"""
Lateral clearance d(v, type) from the IIT Delhi trajectories (Phase 5, R_IN2).

For every sampled frame, each subject vehicle (``--subjects``, default
cars, the class of the converted scenarios' ego vehicles) is paired with its
nearest neighbour on the left and on the right among the road users that
overlap it longitudinally (their x intervals intersect). The lateral gap is
the distance between the two footprints. Negative gaps (overlapping boxes,
17 % of the car pairs) come from the axis-aligned, partly class-default
footprints and tracking noise, not from real clearances, and are dropped
(``--keep-overlaps`` keeps them). Gaps are grouped by the subject's speed bin
and the neighbour's class, and a low percentile (``--percentile``, default
5) is the clearance drivers keep in practice: d(v, type).

Samples as in ``tools/calibrate_limits.py``: trimmed pieces of the first
``--train-fraction`` of every recording, every ``--frame-step``-th frame
(default 5, i.e. 0.5 s, to reduce correlated samples). Cells with fewer than
``--min-samples`` gaps fall back to the class pooled over speeds, then to all
classes.

Only the ``lateral_clearance`` entry of the limits file is written; the rest
is kept.

Example:
    python tools/calibrate_clearance.py --table docs/india/tables/phase5_clearance.md
"""

import argparse
import json
import os
import time

import numpy as np
import pandas as pd

from sandra.config import PROJECT_ROOT
from sandra.india.iitd import SITES_FILE, CarriagewayData, ClassMap, load_sites, read_csv

DEFAULT_CLASS_MAP = os.path.join(PROJECT_ROOT, "data", "calibration", "class_map.yaml")
DEFAULT_LIMITS = os.path.join(PROJECT_ROOT, "data", "calibration", "limits.json")
SPEED_BINS = (0.0, 3.0, 6.0, 9.0, 12.0)  # [m/s] lower edges; the last bin is open


def nearest_side_gaps(frame: pd.DataFrame) -> pd.DataFrame:
    """Nearest left and right neighbour gap of every road user in one frame."""
    x, y = frame["x"].to_numpy(), frame["y"].to_numpy()
    half_l, half_w = frame["l"].to_numpy() / 2, frame["w"].to_numpy() / 2
    overlap = np.abs(x[:, None] - x[None, :]) < (half_l[:, None] + half_l[None, :])
    np.fill_diagonal(overlap, False)
    dy = y[None, :] - y[:, None]  # > 0: neighbour on the left
    gap = np.abs(dy) - (half_w[:, None] + half_w[None, :])
    rows = []
    for side, mask in (("left", dy > 0), ("right", dy <= 0)):
        candidates = np.where(overlap & mask, np.abs(dy), np.inf)
        j = candidates.argmin(axis=1)
        found = np.isfinite(candidates[np.arange(len(x)), j])
        i = np.nonzero(found)[0]
        rows.append(pd.DataFrame({"subject": i, "neighbour": j[i], "side": side, "gap": gap[i, j[i]]}))
    pairs = pd.concat(rows, ignore_index=True)
    pairs["v"] = frame["v"].to_numpy()[pairs["subject"]]
    pairs["subject_code"] = frame["code"].to_numpy()[pairs["subject"]]
    pairs["neighbour_code"] = frame["code"].to_numpy()[pairs["neighbour"]]
    return pairs.drop(columns=["subject", "neighbour"])


def site_gaps(site, spec, args, class_map, subjects):
    df = read_csv(os.path.join(args.raw_dir, spec["file"]))
    t_split = df["time"].min() + args.train_fraction * (df["time"].max() - df["time"].min())
    parts = []
    for carriageway, cw in spec["carriageways"].items():
        data = CarriagewayData.from_dataframe(df, site, carriageway, cw["direction"], tuple(cw["y_band"]),
                                              class_map, trim=args.trim)
        tracks = data.tracks[data.tracks["time"] < t_split].copy()
        tracks["code"] = tracks["type"].map(lambda t: class_map.get(t).code)
        tracks["frame"] = np.round(tracks["time"] * 10).astype(int)
        frames = np.sort(tracks["frame"].unique())[::args.frame_step]
        tracks = tracks[tracks["frame"].isin(set(frames))]
        for _, frame in tracks.groupby("frame"):
            if len(frame) > 1:
                parts.append(nearest_side_gaps(frame))
    gaps = pd.concat(parts, ignore_index=True)
    gaps["site"] = site
    return gaps[gaps["subject_code"].isin(subjects)], t_split


def speed_bin(v: np.ndarray) -> np.ndarray:
    return np.searchsorted(SPEED_BINS, v, side="right") - 1


def clearance_table(gaps: pd.DataFrame, percentile: float, min_samples: int) -> dict:
    gaps = gaps.assign(bin=speed_bin(gaps["v"].to_numpy()))
    q = percentile / 100
    overall = max(float(gaps["gap"].quantile(q)), 0.0)
    by_class = {}
    for code, g in gaps.groupby("neighbour_code"):
        pooled = max(float(g["gap"].quantile(q)), 0.0) if len(g) >= min_samples else overall
        d, n, source = [], [], []
        for b in range(len(SPEED_BINS)):
            cell = g.loc[g["bin"] == b, "gap"]
            n.append(int(len(cell)))
            if len(cell) >= min_samples:
                d.append(round(max(float(cell.quantile(q)), 0.0), 3))
                source.append("cell")
            else:
                d.append(round(pooled, 3))
                source.append("class" if len(g) >= min_samples else "all")
        by_class[code] = {"d": d, "n": n, "source": source,
                          "median": round(float(g["gap"].median()), 3)}
    return {"overall": round(overall, 3), "by_class": by_class}


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--site", nargs="+", default=None, help="default: all sites")
    parser.add_argument("--raw-dir", default=os.path.join(PROJECT_ROOT, "data", "raw", "iitd"))
    parser.add_argument("--sites-file", default=SITES_FILE)
    parser.add_argument("--class-map", default=DEFAULT_CLASS_MAP)
    parser.add_argument("--limits", default=DEFAULT_LIMITS, help="limits file to update")
    parser.add_argument("--train-fraction", type=float, default=0.7)
    parser.add_argument("--trim", type=int, default=7)
    parser.add_argument("--frame-step", type=int, default=5)
    parser.add_argument("--percentile", type=float, default=5.0)
    parser.add_argument("--min-samples", type=int, default=200)
    parser.add_argument("--subjects", nargs="+", default=["Car"], help="subject classes (codes)")
    parser.add_argument("--keep-overlaps", action="store_true", help="keep negative gaps")
    parser.add_argument("--table", default=None, help="Markdown summary")
    args = parser.parse_args()

    start = time.time()
    sites = load_sites(args.sites_file)
    class_map = ClassMap.load(args.class_map)
    names = args.site or list(sites)
    all_gaps = []
    for site in names:
        gaps, _ = site_gaps(site, sites[site], args, class_map, args.subjects)
        all_gaps.append(gaps)
        print(f"[{site}] {len(gaps)} side gaps", flush=True)
    gaps = pd.concat(all_gaps, ignore_index=True)
    overlapping = float((gaps["gap"] < 0).mean())
    if not args.keep_overlaps:
        gaps = gaps[gaps["gap"] >= 0]

    table = clearance_table(gaps, args.percentile, args.min_samples)
    entry = {
        "meta": {
            "generated_by": "tools/calibrate_clearance.py",
            "sites": names,
            "train_fraction": args.train_fraction,
            "trim_samples": args.trim,
            "frame_step": args.frame_step,
            "percentile": args.percentile,
            "min_samples": args.min_samples,
            "speed_bins_lower_mps": list(SPEED_BINS),
            "subjects": args.subjects,
            "overlapping_share": round(overlapping, 3),
            "overlaps_dropped": not args.keep_overlaps,
            "definition": "nearest left/right neighbour with longitudinal overlap; gap between footprints; "
                          "d = max(0, percentile) per subject speed bin and neighbour class; "
                          "d[i] applies from speed_bins_lower_mps[i]",
            "regulation": "no clause of the Motor Vehicles (Driving) Regulations, 2017 sets a lateral clearance",
        },
        **table,
    }
    with open(args.limits) as handle:
        limits = json.load(handle)
    limits["lateral_clearance"] = entry
    with open(args.limits, "w") as handle:
        json.dump(limits, handle, indent=1)
    print(f"updated {args.limits} ({len(gaps)} gaps) in {time.time() - start:.0f} s")

    lines = [f"Lateral clearance d(v, type): p{args.percentile:g} of the nearest side gap [m], "
             f"{len(gaps)} gaps (subjects {', '.join(args.subjects)}; overlapping boxes, "
             f"{100 * overlapping:.0f} %, {'kept' if args.keep_overlaps else 'dropped'}), "
             f"sites {', '.join(names)}", "",
             "| Neighbour class | " + " | ".join(
                 f"v ≥ {lo:g}" if i == len(SPEED_BINS) - 1 else f"{lo:g}–{SPEED_BINS[i + 1]:g} m/s"
                 for i, lo in enumerate(SPEED_BINS)) + " | Median gap | Samples |",
             "|" + "---|" * (len(SPEED_BINS) + 3)]
    for code, e in table["by_class"].items():
        cells = [f"{d:.2f}" + ("" if s == "cell" else "*") for d, s in zip(e["d"], e["source"])]
        lines.append(f"| {code} | " + " | ".join(cells) + f" | {e['median']:.2f} | {sum(e['n'])} |")
    lines += ["", f"\\* fewer than {args.min_samples} gaps in the cell: class (or overall, "
              f"{table['overall']:.2f} m) value."]
    print("\n".join(lines))
    if args.table:
        os.makedirs(os.path.dirname(os.path.abspath(args.table)), exist_ok=True)
        with open(args.table, "w") as handle:
            handle.write("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
