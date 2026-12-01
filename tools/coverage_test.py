"""
Coverage of SPOT occupancy predictions on held-out IIT Delhi data (Phase 2, C2).

For converted scenarios whose start time lies in the held-out part of each
recording (after ``train_until_s`` of ``limits.json``), SPOT predicts the
occupancy of every road user present at t = 0 over ``--horizon`` steps, with
each configuration:

* ``default``:  original SanDRA's shared setting (a_max = 12 m/s²,
  v_max = 30 m/s, onlyInLane off; SPOT forbids lane changes by default);
* ``default_lc``: the same with lane changes allowed (lane constraints off);
* ``per_type``: calibrated per-class limits (``--level``), lane changes
  allowed for two-wheelers and autos only (the Phase 3 setting);
* ``per_type_lc``: calibrated limits, lane changes allowed for every class;
* ``per_type_free``: as ``per_type_lc`` and without SPOT's safe-distance
  abstraction M3 (no assumption that others keep a safe distance to the ego).

A recorded footprint is *covered* at step k if at most ``--tolerance`` of its
area on the road map lies outside the predicted occupancy at step k. SPOT
clips occupancy to the lanelets, and the verifier only reasons on the map,
so only the part of a footprint on the map counts; steps where less than
half of a footprint is on the map (vehicles leaving the drone view at the
road end) are skipped and counted as ``off_map_steps``. Reported per
configuration, class and site: covered steps, vehicles covered at every step,
mean occupancy area and SPOT runtime. The ego vehicle is removed first, as in
the verifier.

Example:
    python tools/coverage_test.py --per-site 20 \
        --csv docs/india/tables/phase2_coverage.csv \
        --table docs/india/tables/phase2_coverage.md
"""

import argparse
import contextlib
import copy
import glob
import io
import json
import logging
import os
import time
import warnings

import numpy as np
import pandas as pd
from shapely.geometry import Polygon as ShapelyPolygon
from shapely.ops import unary_union

from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.geometry.shape import ShapeGroup
from commonroad.scenario.obstacle import ObstacleType
from commonroad_spot.spot_interface import SPOTInterface

from sandra.config import PROJECT_ROOT
from sandra.india.spot_limits import load_limits, per_type_update, sandra_default_update

CONFIGS = ("default", "default_lc", "per_type", "per_type_lc", "per_type_free")


class _WarningCatcher(logging.Handler):
    def __init__(self):
        super().__init__(logging.WARNING)
        self.messages = []

    def emit(self, record):
        self.messages.append(record.getMessage())


def update_map(config, limits, classes, pedestrians, level):
    if config == "default":
        return sandra_default_update()
    if config == "default_lc":
        return sandra_default_update(lane_change=True)
    relaxed = ("M2W", "M3W") if config == "per_type" else tuple(c for c in limits["classes"])
    return per_type_update(limits, classes, pedestrians, level=level, relaxed=relaxed,
                           safe_distance=config != "per_type_free")


def shapes(shape):
    if isinstance(shape, ShapeGroup):
        return [p for s in shape.shapes for p in shapes(s)]
    return [shape]


def to_shapely(shape):
    if hasattr(shape, "shapely_object"):
        return shape.shapely_object
    return ShapelyPolygon(shape.vertices)


def predict(scenario, problem, update, horizon):
    """SPOT occupancy per obstacle id and step; raises if the update map is rejected."""
    catcher = _WarningCatcher()
    logger = logging.getLogger("commonroad_spot.spot_interface")
    logger.addHandler(catcher)
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            spot = SPOTInterface(scenario=scenario, planning_problem=problem)
            start = time.perf_counter()
            prediction, step, _, _ = spot.do_occupancy_prediction(prediction_horizon=horizon + 1,
                                                                  update_dict=update)
            seconds = time.perf_counter() - start
            result = spot.postprocess_results(step, prediction, increment=1e-2)
            spot.update_scenario_with_results(result, scenario_to_update=scenario)
    finally:
        logger.removeHandler(catcher)
    failed = [m for m in catcher.messages if "could not update" in m]
    if failed:
        raise RuntimeError(f"SPOT rejected the update map: {failed[0]}")
    return seconds


def evaluate(path, meta, limits, config, level, horizon, tolerance):
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        scenario, problems = CommonRoadFileReader(path).open(lanelet_assignment=False)
    problem = next(iter(problems.planning_problem_dict.values()))
    recorded = copy.deepcopy(scenario)
    scenario.remove_obstacle(scenario.obstacle_by_id(meta["ego"]["obstacle_id"]))
    present = [o for o in scenario.dynamic_obstacles if o.initial_state.time_step == 0]
    classes = {o.obstacle_id: meta["obstacle_classes"][str(o.obstacle_id)] for o in present}
    pedestrians = [o.obstacle_id for o in present if o.obstacle_type == ObstacleType.PEDESTRIAN]
    update = update_map(config, limits, classes, pedestrians, level)
    seconds = predict(scenario, problem, update, horizon)

    road = unary_union([lanelet.polygon.shapely_object for lanelet in recorded.lanelet_network.lanelets])
    rows = []
    for obstacle in present:
        predicted = scenario.obstacle_by_id(obstacle.obstacle_id)
        truth = recorded.obstacle_by_id(obstacle.obstacle_id)
        covered, steps, areas, outside, off_map = 0, 0, [], [], 0
        for k in range(1, horizon + 1):
            footprint = truth.occupancy_at_time(k)
            occupancy = predicted.occupancy_at_time(k)
            if footprint is None:
                continue  # left the drone view
            full = to_shapely(footprint.shape)
            box = full.intersection(road)
            if box.area < 0.5 * full.area:
                off_map += 1
                continue
            steps += 1
            if occupancy is None:
                outside.append(1.0)
                areas.append(0.0)
                continue
            region = unary_union([to_shapely(s).buffer(0) for s in shapes(occupancy.shape)])
            share = box.difference(region).area / box.area
            outside.append(share)
            areas.append(region.area)
            covered += share <= tolerance
        if steps:
            rows.append({
                "scenario": meta["scenario_id"], "site": meta["site"], "config": config,
                "class": classes[obstacle.obstacle_id], "obstacle": obstacle.obstacle_id,
                "steps": steps, "off_map_steps": off_map, "covered_steps": covered, "all_covered": covered == steps,
                "max_outside_share": max(outside), "mean_area": float(np.mean(areas)),
                "spot_seconds": seconds, "spot_obstacles": len(present),
            })
    return rows


def select_scenarios(root, limits, sites, per_site, map_dir):
    chosen = []
    for site in sites:
        paths = sorted(glob.glob(os.path.join(root, site, "dt0.2", map_dir, "*.xml")))
        held_out = []
        for path in paths:
            with open(path[:-4] + ".meta.json") as handle:
                meta = json.load(handle)
            if meta["t0"] >= limits["meta"]["train_until_s"][site]:
                held_out.append((path, meta))
        if per_site and len(held_out) > per_site:
            index = np.linspace(0, len(held_out) - 1, per_site).round().astype(int)
            held_out = [held_out[i] for i in index]
        chosen += held_out
    return chosen


def summarise(df):
    def block(g):
        return pd.Series({
            "vehicles": len(g),
            "steps": g["steps"].sum(),
            "off_map_steps": g["off_map_steps"].sum(),
            "step_coverage_%": 100 * g["covered_steps"].sum() / g["steps"].sum(),
            "vehicle_coverage_%": 100 * g["all_covered"].mean(),
            "mean_area_m2": g["mean_area"].mean(),
        })

    def grouped(keys):
        return pd.DataFrame([{**dict(zip(keys, key if isinstance(key, tuple) else (key,))), **block(g)}
                             for key, g in df.groupby(keys)])

    by_class, by_site, overall = grouped(["config", "class"]), grouped(["config", "site"]), grouped(["config"])
    runtime = df.drop_duplicates(["config", "scenario"]).groupby("config").agg(
        spot_s_per_scenario=("spot_seconds", "mean"), obstacles=("spot_obstacles", "mean")).reset_index()
    overall = overall.merge(runtime, on="config")
    overall["spot_ms_per_obstacle"] = 1000 * overall["spot_s_per_scenario"] / overall["obstacles"]
    return overall, by_class, by_site


def markdown(frame, columns, floats=1):
    lines = ["| " + " | ".join(columns) + " |", "|" + "---|" * len(columns)]
    for _, row in frame.iterrows():
        cells = []
        for c in columns:
            v = row[c]
            cells.append(f"{v:.{floats}f}" if isinstance(v, (float, np.floating)) else str(v))
        lines.append("| " + " | ".join(cells) + " |")
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--scenarios", default=os.path.join(PROJECT_ROOT, "data", "scenarios", "india"))
    parser.add_argument("--map", default="strips-1", help="map folder below <site>/dt0.2/")
    parser.add_argument("--site", nargs="+", default=["DEL2", "DEL3", "DEL4", "DEL5", "NDA1", "NDA2"])
    parser.add_argument("--per-site", type=int, default=20, help="held-out scenarios per site (0 = all)")
    parser.add_argument("--limits", default=os.path.join(PROJECT_ROOT, "data", "calibration", "limits.json"))
    parser.add_argument("--configs", nargs="+", default=list(CONFIGS), choices=CONFIGS)
    parser.add_argument("--level", default="99", help="percentile level of the calibrated limits")
    parser.add_argument("--horizon", type=int, default=8, help="steps (SanDRA set-based: h = 8)")
    parser.add_argument("--tolerance", type=float, default=0.01, help="share of a footprint allowed outside")
    parser.add_argument("--csv", default=None, help="per-vehicle rows")
    parser.add_argument("--table", default=None, help="Markdown summary")
    args = parser.parse_args()

    limits = load_limits(args.limits)
    chosen = select_scenarios(args.scenarios, limits, args.site, args.per_site, args.map)
    print(f"{len(chosen)} held-out scenarios, configs {args.configs}, level p{args.level}", flush=True)
    rows = []
    for i, (path, meta) in enumerate(chosen):
        for config in args.configs:
            rows += evaluate(path, meta, limits, config, args.level, args.horizon, args.tolerance)
        if (i + 1) % 10 == 0:
            print(f"  {i + 1}/{len(chosen)} scenarios", flush=True)
    df = pd.DataFrame(rows)
    if args.csv:
        os.makedirs(os.path.dirname(os.path.abspath(args.csv)), exist_ok=True)
        df.to_csv(args.csv, index=False)
    overall, by_class, by_site = summarise(df)
    text = [
        f"Held-out scenarios: {len(chosen)} ({args.map}, h = {args.horizon}, Δt = 0.2 s, "
        f"limits p{args.level}, tolerance {args.tolerance:g})", "",
        markdown(overall, ["config", "vehicles", "steps", "off_map_steps", "step_coverage_%", "vehicle_coverage_%", "mean_area_m2",
                           "spot_s_per_scenario", "spot_ms_per_obstacle"], 2), "",
        markdown(by_class, ["config", "class", "vehicles", "step_coverage_%", "vehicle_coverage_%",
                            "mean_area_m2"]), "",
        markdown(by_site, ["config", "site", "vehicles", "step_coverage_%", "vehicle_coverage_%",
                           "mean_area_m2"]),
    ]
    print("\n".join(text))
    if args.table:
        os.makedirs(os.path.dirname(os.path.abspath(args.table)), exist_ok=True)
        with open(args.table, "w") as handle:
            handle.write("\n".join(text) + "\n")


if __name__ == "__main__":
    main()
