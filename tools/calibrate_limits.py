"""
Per-class motion limits from the IIT Delhi trajectories (Phase 2, C2).

For every vehicle class of ``data/calibration/class_map.yaml`` this pools the
smoothed tracks of all given sites (processing as in ``tools/convert_iitd.py``)
and computes, at the 95th, 99th and 99.5th percentile:

* speed ``v``,
* positive longitudinal acceleration ``a_lon_pos`` (percentile of the samples
  with a_lon > 0) and braking ``a_lon_neg`` (percentile of |a_lon| for
  a_lon < 0),
* ``a_lat_abs`` = |lateral acceleration| and ``a_abs`` = |total acceleration|,

plus the footprint. The SPOT limits per level are v_max = v, a_max = a_abs,
a_max_long = a_lon_pos, a_min_long = -a_lon_neg. SPOT has no lateral limit;
``a_lat_abs`` is reported for that reason.

Only the first ``--train-fraction`` of each recording is used, so that
``tools/coverage_test.py`` can test the limits on the rest. The first and last
``--trim`` samples of every track piece are dropped (Savitzky–Golay is least
reliable at the ends), and pieces shorter than ``--min-duration`` are skipped.

A class with fewer than ``--min-tracks`` tracks is flagged
(``calibrated: false``) and gets cautious defaults: the shared limits of
original SanDRA's SPOT setting for vehicles, SPOT's own defaults for
pedestrians, each raised to the observed 99.5th percentile where the few
tracks exceed it (SPOT's pedestrian speed of 2 m/s is below what the data
shows). Classes of the class map that are not in the data get the plain
defaults.

Example:
    python tools/calibrate_limits.py --out data/calibration/limits.json \
        --table docs/india/tables/phase2_calibration.md \
        --site-csv docs/india/tables/phase2_calibration_sites.csv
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
LEVELS = (95.0, 99.0, 99.5)
SIGNALS = ("v", "a_lon_pos", "a_lon_neg", "a_lat_abs", "a_abs")
# cautious defaults for classes without enough data
SANDRA_SPOT_DEFAULT = {"v_max": 30.0, "a_max": 12.0, "a_max_long": 12.0, "a_min_long": -12.0}
SPOT_PEDESTRIAN_DEFAULT = {"v_max": 2.0, "a_max": 0.6}


def site_samples(site, spec, args, class_map):
    """Trimmed training samples of one site, with class codes."""
    df = read_csv(os.path.join(args.raw_dir, spec["file"]))
    t_split = df["time"].min() + args.train_fraction * (df["time"].max() - df["time"].min())
    parts = []
    for carriageway, cw in spec["carriageways"].items():
        data = CarriagewayData.from_dataframe(df, site, carriageway, cw["direction"], tuple(cw["y_band"]),
                                              class_map, window=args.smooth_window, polyorder=args.polyorder)
        tracks = data.tracks
        position = tracks.groupby("piece").cumcount()
        length = tracks.groupby("piece")["piece"].transform("size")
        keep = (position >= args.trim) & (position < length - args.trim)
        keep &= length * 0.1 >= args.min_duration
        keep &= tracks["time"] < t_split
        part = tracks.loc[keep, ["track_id", "type", "w", "l", "v", "a_lon", "a_lat"]].copy()
        part["site"] = site
        parts.append(part)
    samples = pd.concat(parts, ignore_index=True)
    samples["code"] = samples["type"].map(lambda t: class_map.get(t).code)
    samples["a_abs"] = np.hypot(samples["a_lon"], samples["a_lat"])
    samples["a_lat_abs"] = samples["a_lat"].abs()
    return samples, t_split


def quantiles(g: pd.DataFrame) -> dict:
    pos = g.loc[g["a_lon"] > 0, "a_lon"]
    neg = -g.loc[g["a_lon"] < 0, "a_lon"]
    out = {}
    for level in LEVELS:
        q = level / 100
        out[f"{level:g}"] = {
            "v": float(g["v"].quantile(q)),
            "a_lon_pos": float(pos.quantile(q)) if len(pos) else None,
            "a_lon_neg": float(neg.quantile(q)) if len(neg) else None,
            "a_lat_abs": float(g["a_lat_abs"].quantile(q)),
            "a_abs": float(g["a_abs"].quantile(q)),
        }
    return out


def spot_limits(q: dict) -> dict:
    return {"v_max": q["v"], "a_max": q["a_abs"], "a_max_long": q["a_lon_pos"], "a_min_long": -q["a_lon_neg"]}


def cautious_defaults(spot_class, observed_quantiles=None) -> dict:
    """Defaults for a class without enough data, never below the observed p99.5."""
    default = dict(SPOT_PEDESTRIAN_DEFAULT if spot_class == "Pedestrian" else SANDRA_SPOT_DEFAULT)
    if observed_quantiles:
        observed = spot_limits(observed_quantiles["99.5"])
        for key in default:
            if observed.get(key) is not None:
                default[key] = min(default[key], observed[key]) if key == "a_min_long" else max(default[key], observed[key])
    return default


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--site", nargs="+", default=None, help="default: all sites")
    parser.add_argument("--raw-dir", default=os.path.join(PROJECT_ROOT, "data", "raw", "iitd"))
    parser.add_argument("--sites-file", default=SITES_FILE)
    parser.add_argument("--class-map", default=DEFAULT_CLASS_MAP)
    parser.add_argument("--train-fraction", type=float, default=0.7)
    parser.add_argument("--trim", type=int, default=7, help="samples dropped at each end of a piece")
    parser.add_argument("--min-duration", type=float, default=3.0, help="[s] per piece")
    parser.add_argument("--min-tracks", type=int, default=50, help="tracks needed to calibrate a class")
    parser.add_argument("--smooth-window", type=int, default=15)
    parser.add_argument("--polyorder", type=int, default=3)
    parser.add_argument("--out", default=os.path.join(PROJECT_ROOT, "data", "calibration", "limits.json"))
    parser.add_argument("--table", default=None, help="Markdown summary")
    parser.add_argument("--site-csv", default=None, help="per-site, per-class values")
    args = parser.parse_args()

    start = time.time()
    sites = load_sites(args.sites_file)
    class_map = ClassMap.load(args.class_map)
    names = args.site or list(sites)
    all_samples, splits = [], {}
    for site in names:
        samples, t_split = site_samples(site, sites[site], args, class_map)
        splits[site] = t_split
        all_samples.append(samples)
        print(f"[{site}] {len(samples)} training samples (t < {t_split:.0f} s)", flush=True)
    samples = pd.concat(all_samples, ignore_index=True)
    samples["track_key"] = samples["site"] + ":" + samples["track_id"].astype(str)

    classes = {}
    for vehicle_class in class_map.classes.values():
        if vehicle_class.code in classes:
            continue
        g = samples[samples["code"] == vehicle_class.code]
        n_tracks = int(g["track_key"].nunique())
        entry = {
            "type_names": [t for t, c in class_map.classes.items() if c.code == vehicle_class.code],
            "spot_class": vehicle_class.spot_class,
            "source": vehicle_class.source,
            "n_tracks": n_tracks,
            "n_samples": int(len(g)),
            "tracks_per_site": {s: int(n) for s, n in g.groupby("site")["track_key"].nunique().items()},
        }
        calibrated = n_tracks >= args.min_tracks
        entry["calibrated"] = calibrated
        if len(g):
            entry["quantiles"] = quantiles(g)
            entry["footprint"] = {"width": float(g["w"].quantile(0.99)), "length": float(g["l"].quantile(0.99)),
                                  "distinct_sizes": int(g.groupby(["w", "l"]).ngroups)}
        if calibrated:
            entry["spot"] = {level: spot_limits(q) for level, q in entry["quantiles"].items()}
        else:
            default = cautious_defaults(vehicle_class.spot_class, entry.get("quantiles"))
            entry["spot"] = {f"{level:g}": dict(default) for level in LEVELS}
            entry["flag"] = (f"only {n_tracks} tracks (< {args.min_tracks}): cautious defaults"
                             if len(g) else "not in the data: cautious defaults")
        classes[vehicle_class.code] = entry

    result = {
        "meta": {
            "generated_by": "tools/calibrate_limits.py",
            "source": "IIT Delhi UAV MVT data, Zenodo 10.5281/zenodo.17745347 (CC-BY-4.0)",
            "sites": names,
            "train_fraction": args.train_fraction,
            "train_until_s": splits,
            "trim_samples": args.trim,
            "min_duration_s": args.min_duration,
            "min_tracks": args.min_tracks,
            "smoothing": {"method": "savgol", "window": args.smooth_window, "polyorder": args.polyorder},
            "levels": [f"{level:g}" for level in LEVELS],
            "default_level": "99",
            "spot_mapping": "v_max = v, a_max = a_abs, a_max_long = a_lon_pos, a_min_long = -a_lon_neg",
            "note": "SPOT has no lateral-acceleration limit; a_lat_abs is reported only",
        },
        "classes": classes,
    }
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, "w") as handle:
        json.dump(result, handle, indent=1)
    print(f"written {args.out} in {time.time() - start:.0f} s")

    if args.site_csv:
        rows = []
        for (site, code), g in samples.groupby(["site", "code"]):
            q = quantiles(g)["99"]
            rows.append({"site": site, "class": code, "tracks": g["track_key"].nunique(), "samples": len(g),
                         **{f"{k}_p99": v for k, v in q.items()}})
        os.makedirs(os.path.dirname(os.path.abspath(args.site_csv)), exist_ok=True)
        pd.DataFrame(rows).round(3).to_csv(args.site_csv, index=False)

    if args.table:
        def cell(entry, level, key):
            value = entry.get("quantiles", {}).get(level, {}).get(key)
            return "–" if value is None else f"{value:.2f}"

        lines = ["| Class | Tracks | Samples | Calibrated | v p95/p99/p99.5 [m/s] | a_lon+ p99 | a_lon− p99 | "
                 "\\|a_lat\\| p99 | \\|a\\| p95/p99/p99.5 [m/s²] | Footprint [m] |",
                 "|" + "---|" * 10]
        for code, entry in classes.items():
            fp = entry.get("footprint")
            lines.append(
                f"| {code} | {entry['n_tracks']} | {entry['n_samples']} | "
                f"{'yes' if entry['calibrated'] else 'no: ' + entry['flag']} | "
                + "/".join(cell(entry, l, "v") for l in ("95", "99", "99.5")) + " | "
                + f"{cell(entry, '99', 'a_lon_pos')} | {cell(entry, '99', 'a_lon_neg')} | "
                + f"{cell(entry, '99', 'a_lat_abs')} | "
                + "/".join(cell(entry, l, "a_abs") for l in ("95", "99", "99.5")) + " | "
                + (f"{fp['width']:g} × {fp['length']:g}" if fp else "–") + " |")
        os.makedirs(os.path.dirname(os.path.abspath(args.table)), exist_ok=True)
        with open(args.table, "w") as handle:
            handle.write("\n".join(lines) + "\n")
        print("\n".join(lines))


if __name__ == "__main__":
    main()
