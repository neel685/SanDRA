"""
Convert IIT Delhi UAV trajectories to lane-less CommonRoad scenarios.

For every selected site and carriageway (``sandra/india/iitd_sites.yaml``)
this writes, for start times every ``--stride`` seconds, one scenario per
chosen ego vehicle on a strip map and/or a lane map of the same road:

    <out>/<site>/dt<dt>/strips-<w>/IND_<site>-<carriageway>_<ego track>_T-<frame>.xml
    <out>/<site>/dt<dt>/lanes/IND_<site>-<carriageway>_<ego track>_T-<frame>.xml

``<frame>`` is the 10 Hz recording frame of the start time, counted from 1
(CommonRoad prediction ids start at 1). Next to each
scenario, ``<id>.meta.json`` holds the dataset class of every obstacle, the
side table of auto-rickshaw IDs, the coordinate transform and the settings.
``<out>/<site>/dt<dt>/carriageway-<n>.json`` summarises the carriageway estimate.

The processing steps are described in ``sandra/india/iitd.py``.

Examples:
    # closed-loop scenarios (dt = 0.2 s, 30 decision steps + horizon 15)
    python tools/convert_iitd.py --site DEL2 --dt 0.2 --steps 45 --goal-step 30
    # open-loop scenarios as for MONA (dt = 0.04 s, h = 25)
    python tools/convert_iitd.py --site DEL2 --dt 0.04 --steps 25 --goal-step 25
"""

import argparse
import json
import os
import sys
import time

import numpy as np

from commonroad.common.file_writer import CommonRoadFileWriter, OverwriteExistingFile
from commonroad.scenario.scenario import Tag

from sandra.config import PROJECT_ROOT
from sandra.india.iitd import SITES_FILE, CarriagewayData, ClassMap, load_sites, read_csv, write_meta

DEFAULT_CLASS_MAP = os.path.join(PROJECT_ROOT, "data", "calibration", "class_map.yaml")


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--site", nargs="+", default=["DEL2"], help="site keys of the sites file")
    parser.add_argument("--carriageway", type=int, nargs="+", default=None, help="default: all")
    parser.add_argument("--raw-dir", default=os.path.join(PROJECT_ROOT, "data", "raw", "iitd"))
    parser.add_argument("--csv", default=None, help="read this CSV instead of the site's file (one site only)")
    parser.add_argument("--out", default=os.path.join(PROJECT_ROOT, "data", "scenarios", "india"))
    parser.add_argument("--sites-file", default=SITES_FILE)
    parser.add_argument("--class-map", default=DEFAULT_CLASS_MAP)
    parser.add_argument("--obstacle-type", action="append", default=[], metavar="TYPE=OBSTACLE_TYPE",
                        help='override a class, e.g. "Medium Vehicle=truck"')
    parser.add_argument("--dt", type=float, default=0.2, help="scenario time step [s]")
    parser.add_argument("--steps", type=int, default=45, help="time steps per scenario")
    parser.add_argument("--goal-step", type=int, default=30, help="step of the ego state used as goal")
    parser.add_argument("--maps", nargs="+", default=["strips", "lanes"], choices=["strips", "lanes"])
    parser.add_argument("--strip-width", type=float, default=1.0, help="[m]")
    parser.add_argument("--lane-width", type=float, default=3.5, help="[m], lane map")
    parser.add_argument("--stride", type=float, default=10.0, help="seconds between start times")
    parser.add_argument("--start", type=float, default=None, help="first start time [s]")
    parser.add_argument("--end", type=float, default=None, help="last start time [s]")
    parser.add_argument("--egos-per-time", type=int, default=1)
    parser.add_argument("--ego-classes", nargs="+", default=["Car"],
                        help="dataset types allowed as ego, in order of preference")
    parser.add_argument("--min-ego-speed", type=float, default=1.0, help="[m/s] at t0")
    parser.add_argument("--edge-margin", type=float, default=0.1,
                        help="[m] between the ego footprint and the road edges")
    parser.add_argument("--max-scenarios", type=int, default=None, help="per carriageway")
    parser.add_argument("--smooth-window", type=int, default=15, help="Savitzky-Golay window [samples]")
    parser.add_argument("--polyorder", type=int, default=3)
    parser.add_argument("--trim", type=int, default=7, help="samples dropped at both ends of each track piece")
    parser.add_argument("--road-width", type=float, default=None, help="override the estimated width [m]")
    parser.add_argument("--seed", type=int, default=0)
    return parser.parse_args(argv)


def convert_carriageway(data: CarriagewayData, args, class_map: ClassMap, out_dir: str) -> dict:
    rng = np.random.default_rng(args.seed)
    t_min, t_max = data.pieces["t_start"].min(), data.pieces["t_end"].max()
    first = t_min if args.start is None else args.start
    last = t_max - args.steps * args.dt if args.end is None else args.end
    written, skipped = [], 0
    map_dirs = {
        kind: os.path.join(out_dir, f"strips-{args.strip_width:g}" if kind == "strips" else "lanes")
        for kind in args.maps
    }
    for directory in map_dirs.values():
        os.makedirs(directory, exist_ok=True)

    for t0 in np.arange(first, last + 1e-9, args.stride):
        t0 = round(float(t0), 1)
        candidates = data.ego_candidates(t0, args.dt, args.goal_step, args.ego_classes, args.min_ego_speed,
                                         args.edge_margin)
        if not candidates:
            skipped += 1
            continue
        # keep the class preference: pick within the most preferred class present
        preferred = data.pieces.loc[candidates, "type"].iloc[0]
        pool = [c for c in candidates if data.pieces.at[c, "type"] == preferred]
        chosen = rng.choice(pool, size=min(args.egos_per_time, len(pool)), replace=False)
        for ego in chosen:
            for kind, directory in map_dirs.items():
                scenario, problems, meta = data.scenario(
                    t0, int(ego), class_map, dt=args.dt, steps=args.steps, goal_step=args.goal_step,
                    map_kind=kind, strip_width=args.strip_width, lane_width=args.lane_width,
                )
                name = meta["scenario_id"]
                writer = CommonRoadFileWriter(
                    scenario, problems, author="tools/convert_iitd.py", affiliation="",
                    source=meta["source"], tags={Tag.URBAN, Tag.MULTI_LANE},
                )
                writer.write_to_file(os.path.join(directory, name + ".xml"), OverwriteExistingFile.ALWAYS)
                write_meta(os.path.join(directory, name + ".meta.json"), meta)
            written.append({"scenario_id": name, "t0": t0, "ego_track": meta["ego"]["track_id"],
                            "obstacles": len(meta["obstacle_classes"])})
            if args.max_scenarios and len(written) >= args.max_scenarios:
                return {"written": written, "start_times_without_ego": skipped}
    return {"written": written, "start_times_without_ego": skipped}


def main(argv=None):
    args = parse_args(argv)
    sites = load_sites(args.sites_file)
    class_map = ClassMap.load(args.class_map)
    for override in args.obstacle_type:
        type_name, obstacle_type = override.split("=", 1)
        class_map.set_obstacle_type(type_name.strip(), obstacle_type.strip())
    if args.csv and len(args.site) != 1:
        sys.exit("--csv needs exactly one --site")

    for site in args.site:
        spec = sites[site]
        path = args.csv or os.path.join(args.raw_dir, spec["file"])
        start = time.time()
        df = read_csv(path)
        print(f"[{site}] {len(df)} rows, {df['track_id'].nunique()} tracks from {path}", flush=True)
        for carriageway, cw in spec["carriageways"].items():
            if args.carriageway and carriageway not in args.carriageway:
                continue
            data = CarriagewayData.from_dataframe(
                df, site, carriageway, cw["direction"], tuple(cw["y_band"]), class_map,
                road_width=args.road_width or cw.get("road_width"), nominal_width=cw.get("nominal"),
                window=args.smooth_window, polyorder=args.polyorder, trim=args.trim,
            )
            out_dir = os.path.join(args.out, site, f"dt{args.dt:g}")
            os.makedirs(out_dir, exist_ok=True)
            print(f"[{site}/{carriageway}] road {data.road.width:.2f} m x {data.road.length:.1f} m "
                  f"(nominal {cw.get('nominal')} m), axis {np.degrees(data.axis_angle):.2f} deg, "
                  f"edge deviation {data.straightness:.2f} m, {len(data.pieces)} pieces", flush=True)
            result = convert_carriageway(data, args, class_map, out_dir)
            classes = data.pieces["type"].value_counts().to_dict()
            summary = {
                "site": site, "carriageway": carriageway, "csv": os.path.relpath(path, PROJECT_ROOT),
                "road_width": data.road.width, "road_length": data.road.length,
                "nominal_width": cw.get("nominal"), "axis_angle_deg": float(np.degrees(data.axis_angle)),
                "edge_deviation": data.straightness, "pieces": len(data.pieces), "classes": classes,
                "smoothing": data.smoothing, "dt": args.dt, "steps": args.steps,
                "goal_step": args.goal_step, "strip_width": args.strip_width, "maps": args.maps,
                "scenarios": len(result["written"]),
                "start_times_without_ego": result["start_times_without_ego"],
                "seconds": round(time.time() - start, 1),
                "written": result["written"],
            }
            with open(os.path.join(out_dir, f"carriageway-{carriageway}.json"), "w") as handle:
                json.dump(summary, handle, indent=1)
            print(f"[{site}/{carriageway}] wrote {len(result['written'])} scenarios to {out_dir} "
                  f"in {summary['seconds']} s", flush=True)


if __name__ == "__main__":
    main()
