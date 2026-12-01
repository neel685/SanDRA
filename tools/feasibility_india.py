"""
Phase 1 feasibility check: run the original SanDRA verifier on a converted
IIT Delhi scenario.

For the given scenario (strip map, and the lane map of the same road if it
exists) the pipeline is built as in ``commonroad_run.py`` and every
(longitudinal, lateral) action pair of original SanDRA is verified with
most-likely prediction (h = 15) and with set-based SPOT prediction (h = 8).
Strips are plain lanelets, so the lane actions act on single strips here;
strip actions follow in Phase 4.

Recorded per mode: pipeline build time, and per action pair the result, the
verification time and the number of reachable-set nodes per step after
reach-semantic's pruning (pruning removes every node from which step h cannot
be reached, so an unsafe action has no nodes at any step). A figure
shows the strip map with the vehicles by class, the reachable set of
(keep, follow lane) under most-likely prediction, and the SPOT occupancy sets.

Example:
    python tools/feasibility_india.py \
        --scenario data/scenarios/india/DEL2/dt0.2/strips-1/IND_DEL2-1_3025_T-6000.xml \
        --json docs/india/tables/phase1_feasibility.json \
        --figure docs/india/figures/phase1_feasibility_DEL2.png
"""

import argparse
import contextlib
import io
import json
import os
import sys
import time

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Polygon as PolygonPatch

from commonroad.geometry.shape import Polygon, ShapeGroup
from commonroad.prediction.prediction import SetBasedPrediction
from commonroad_reach.utility import coordinate_system as util_cs

from sandra.config import SanDRAConfiguration

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from golden_output import LATERAL, LONGITUDINAL, build_pipeline  # noqa: E402

MODES = {"most_likely": (False, 15), "set_based": (True, 8)}
CLASS_COLOURS = {
    "M2W": "#e6194b", "M3W": "#f58231", "Car": "#4363d8", "LCV": "#911eb4",
    "Bus": "#3cb44b", "HCV": "#808000", "Bicycle": "#42d4f4", "Pedestrian": "#000000",
}


def reach_nodes(verifier, h):
    sets = verifier.reach_interface.reachable_set
    return [list(sets[t]) if t < len(sets) else [] for t in range(h + 1)]


def run_mode(scenario_path, use_sonia, h):
    config = SanDRAConfiguration()
    config.use_sonia, config.h = use_sonia, h
    start = time.perf_counter()
    with contextlib.redirect_stdout(io.StringIO()):
        _, verifier = build_pipeline(scenario_path, config)
    result = {"h": h, "build_seconds": round(time.perf_counter() - start, 2), "pairs": {}}
    keep_follow_nodes = None
    for long_act in LONGITUDINAL:
        for lat_act in LATERAL:
            key = f"{long_act.value}|{lat_act.value}"
            start = time.perf_counter()
            entry = {}
            try:
                with contextlib.redirect_stdout(io.StringIO()):
                    entry["status"] = verifier.verify([long_act, lat_act]).value
                nodes = reach_nodes(verifier, h)
                sizes = [len(n) for n in nodes]
                entry["nodes_per_step"] = sizes  # after pruning
                if key == "keep|follow_lane":
                    keep_follow_nodes = nodes
            except AssertionError as exc:  # no adjacent lane/strip: SanDRA does not offer the action
                entry["status"] = "not_available"
                entry["reason"] = str(exc)
            except Exception as exc:
                entry["status"] = f"error:{type(exc).__name__}: {exc}"
            entry["seconds"] = round(time.perf_counter() - start, 3)
            result["pairs"][key] = entry
    scenario = verifier.reach_config.scenario
    result["obstacles"] = len(scenario.dynamic_obstacles)
    result["set_based_obstacles"] = sum(
        isinstance(o.prediction, SetBasedPrediction) for o in scenario.dynamic_obstacles)
    return result, verifier, keep_follow_nodes


def _patch_vertices(shape):
    if isinstance(shape, ShapeGroup):
        out = []
        for s in shape.shapes:
            out += _patch_vertices(s)
        return out
    return [np.asarray(shape.vertices)] if hasattr(shape, "vertices") else []


def _draw_road(ax, lanelet_network, meta):
    for lanelet in lanelet_network.lanelets:
        for side in (lanelet.left_vertices, lanelet.right_vertices):
            ax.plot(side[:, 0], side[:, 1], color="0.75", lw=0.6, zorder=1)
    edge = [l.right_vertices for l in lanelet_network.lanelets if l.adj_right is None]
    edge += [l.left_vertices for l in lanelet_network.lanelets if l.adj_left is None]
    for vertices in edge:
        ax.plot(vertices[:, 0], vertices[:, 1], color="0.2", lw=1.2, zorder=1)


def _draw_vehicles(ax, scenario, meta, step, alpha=0.9):
    classes = meta["obstacle_classes"]
    ego_id = meta["ego"]["obstacle_id"]
    for obstacle in scenario.dynamic_obstacles:
        occupancy = obstacle.occupancy_at_time(step)
        if occupancy is None:
            continue
        for vertices in _patch_vertices(occupancy.shape):
            is_ego = obstacle.obstacle_id == ego_id
            colour = "gold" if is_ego else CLASS_COLOURS.get(classes.get(str(obstacle.obstacle_id)), "grey")
            ax.add_patch(PolygonPatch(vertices, closed=True, fc=colour, ec="k", lw=0.8 if is_ego else 0.3,
                                      alpha=alpha, zorder=4 if is_ego else 3))


def _draw_reach(ax, nodes, config, colour):
    for t, step_nodes in enumerate(nodes):
        for node in step_nodes:
            for polygon in util_cs.convert_to_cartesian_polygons(node.position_rectangle, config.planning.CLCS, True):
                ax.add_patch(PolygonPatch(np.asarray(polygon.vertices), closed=True, fc=colour, ec=colour,
                                          lw=0.3, alpha=0.25, zorder=5))


def make_figure(path, scenario, meta, ml, spot):
    ego = next(o for o in scenario.dynamic_obstacles if o.obstacle_id == meta["ego"]["obstacle_id"])
    x0 = float(ego.initial_state.position[0])
    width = meta["road"]["width"]
    fig, axes = plt.subplots(3, 1, figsize=(13, 9.5))
    titles = [
        f"{meta['scenario_id']}: {meta['map']['count']} strips of {meta['map']['strip_width']:.2f} m, "
        f"{len(meta['obstacle_classes']) - 1} other road users, t = 0",
        "Most-likely prediction (recorded trajectories), h = 15: reachable set of (keep, follow strip), "
        f"vehicles at t = 15 · {ml['result']['pairs']['keep|follow_lane']['status'].upper()}",
        "Set-based prediction (default SanDRA SPOT, a_max = 12 m/s², v_max = 30 m/s), h = 8: occupancy at t = 8"
        f" · keep|follow {spot['result']['pairs']['keep|follow_lane']['status'].upper()}"
        f" ({sum(v['status'] == 'safe' for v in spot['result']['pairs'].values())} of "
        f"{sum(v['status'] != 'not_available' for v in spot['result']['pairs'].values())} action pairs safe)",
    ]
    for ax, title in zip(axes, titles):
        _draw_road(ax, scenario.lanelet_network, meta)
        ax.set_title(title, fontsize=9, loc="left")
        ax.set_xlim(x0 - 35, x0 + 75)
        ax.set_ylim(-1.5, width + 1.5)
        ax.set_aspect("equal")
        ax.set_ylabel("y [m]")
    _draw_vehicles(axes[0], scenario, meta, 0)
    _draw_vehicles(axes[1], scenario, meta, 15, alpha=0.6)
    if ml["nodes"]:
        _draw_reach(axes[1], ml["nodes"], ml["verifier"].reach_config, "tab:green")
    spot_scenario = spot["verifier"].reach_config.scenario
    for obstacle in spot_scenario.dynamic_obstacles:
        if isinstance(obstacle.prediction, SetBasedPrediction):
            occupancy = obstacle.occupancy_at_time(8)
            if occupancy is not None:
                for vertices in _patch_vertices(occupancy.shape):
                    axes[2].add_patch(PolygonPatch(vertices, closed=True, fc="tab:red", ec="none", alpha=0.08, zorder=2))
    _draw_vehicles(axes[2], scenario, meta, 0, alpha=0.9)
    if spot["nodes"]:
        _draw_reach(axes[2], spot["nodes"], spot["verifier"].reach_config, "tab:green")
    axes[-1].set_xlabel("x [m] (road frame, traffic moves in +x)")
    handles = [plt.Rectangle((0, 0), 1, 1, fc=c) for c in list(CLASS_COLOURS.values()) + ["gold"]]
    axes[0].legend(handles, list(CLASS_COLOURS) + ["ego"], ncol=9, fontsize=7, loc="upper left",
                   bbox_to_anchor=(0, -0.12))
    fig.tight_layout()
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    fig.savefig(path, dpi=130)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--scenario", required=True, help="strip-map scenario (.xml)")
    parser.add_argument("--lanes", default=None, help="lane-map scenario; default: ../lanes/<same name>")
    parser.add_argument("--json", default=None)
    parser.add_argument("--figure", default=None)
    args = parser.parse_args()

    scenario_path = os.path.abspath(args.scenario)
    name = os.path.basename(scenario_path)
    lanes_path = args.lanes or os.path.join(os.path.dirname(os.path.dirname(scenario_path)), "lanes", name)
    with open(scenario_path[:-4] + ".meta.json") as handle:
        meta = json.load(handle)

    record = {"scenario": meta["scenario_id"], "map": meta["map"], "road": meta["road"],
              "obstacles": len(meta["obstacle_classes"]), "maps": {}}
    kept = {}
    for map_kind, path in (("strips", scenario_path), ("lanes", lanes_path)):
        if not os.path.exists(path):
            continue
        record["maps"][map_kind] = {}
        for mode, (use_sonia, h) in MODES.items():
            print(f"[{map_kind}/{mode}] verifying all action pairs ...", flush=True)
            result, verifier, nodes = run_mode(path, use_sonia, h)
            record["maps"][map_kind][mode] = result
            statuses = {k: v["status"] for k, v in result["pairs"].items()}
            print(f"[{map_kind}/{mode}] build {result['build_seconds']} s, {json.dumps(statuses)}", flush=True)
            if map_kind == "strips":
                kept[mode] = {"result": result, "verifier": verifier, "nodes": nodes}

    if args.json:
        os.makedirs(os.path.dirname(os.path.abspath(args.json)), exist_ok=True)
        with open(args.json, "w") as handle:
            json.dump(record, handle, indent=1)
    if args.figure:
        from sandra.utility.general import extract_scenario_and_planning_problem
        scenario, _ = extract_scenario_and_planning_problem(scenario_path)
        make_figure(args.figure, scenario, meta, kept["most_likely"], kept["set_based"])
        print(f"figure written to {args.figure}")


if __name__ == "__main__":
    main()
