"""
Figure of a strip map with the reachable sets of strip actions (Phase 7;
like the paper's Fig. 1 / Fig. 5).

For one converted scenario the strip-map pipeline (per-type SPOT, h = 8,
follower responsibility) verifies a few (longitudinal, strip) pairs; the
figure shows the strips, the road users at t = 0 with their predicted
occupancy at the horizon, and the reachable sets over the horizon of every
pair that verifies.

Example:
    python tools/plot_reach_example.py --scenario \
        data/scenarios/india/DEL4/dt0.2/strips-1/IND_DEL4-1_4358_T-28108.xml \
        --out docs/india/figures/phase7_reach_example.png
"""

import argparse
import contextlib
import io
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Polygon as MplPolygon

from sandra.actions import LongitudinalAction, StripLateralAction
from sandra.config import SanDRAConfiguration
from sandra.india.pipeline import build_pipeline
from sandra.verifier import VerificationStatus

COLORS = ["#257de0", "#f47230", "#00b894", "#8e5bd6"]
TEXT, MUTED, GRID = "#191919", "#666666", "#c8c8c8"


def cartesian(rect, clcs):
    from commonroad_reach.utility import coordinate_system as util_coordinate_system

    return [np.asarray(p.vertices) for p in util_coordinate_system.convert_to_cartesian_polygons(rect, clcs, True)]


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--scenario", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--actions", nargs="+", default=["keep|keep_strips", "decelerate|shift_left_1",
                                                          "accelerate|shift_right_1", "keep|enter_gap"])
    args = parser.parse_args()

    config = SanDRAConfiguration()
    config.use_strips, config.use_sonia, config.spot_per_type, config.h = True, True, True, 8
    config.follower_responsible, config.rule_set = True, "india"
    with contextlib.redirect_stdout(io.StringIO()):
        describer, verifier, net = build_pipeline(args.scenario, config)
    scenario = describer.scenario
    ego_state = describer.planning_problem.initial_state

    results = []
    for name in args.actions:
        lon, lat = name.split("|")
        pair = [LongitudinalAction(lon), StripLateralAction(lat)]
        if pair[1] not in net.available_actions():
            continue
        with contextlib.redirect_stdout(io.StringIO()):
            status = verifier.verify(pair, rules=[])
        polygons = []
        if status == VerificationStatus.SAFE:
            clcs = verifier.reach_config.planning.CLCS
            for step, nodes in verifier.reach_interface.reachable_set.items():
                polygons += [(step, v) for node in nodes for v in cartesian(node.position_rectangle, clcs)]
        results.append((name, status == VerificationStatus.SAFE, polygons))

    fig, axes = plt.subplots(len(results), 1, figsize=(10, 1.9 * len(results) + 0.6), sharex=True, squeeze=False)
    reach_scenario = verifier.reach_config.scenario
    ego = describer.ego_vehicle
    x0 = ego_state.position[0]
    ys = np.concatenate([lanelet.left_vertices[:, 1] for lanelet in scenario.lanelet_network.lanelets] +
                        [lanelet.right_vertices[:, 1] for lanelet in scenario.lanelet_network.lanelets])
    for ax, (color, (name, safe, polygons)) in zip(axes[:, 0], zip(COLORS, results)):
        for lanelet in scenario.lanelet_network.lanelets:
            ax.plot(*lanelet.left_vertices.T, color=GRID, lw=0.6, zorder=1)
            ax.plot(*lanelet.right_vertices.T, color=GRID, lw=0.6, zorder=1)
        for step, vertices in polygons:
            ax.add_patch(MplPolygon(vertices, closed=True, facecolor=color, edgecolor="none",
                                    alpha=0.12 + 0.6 * step / config.h, zorder=3))
        # road users at t = 0 and their predicted occupancy at the horizon (dashed)
        for obstacle in reach_scenario.dynamic_obstacles:
            if obstacle.initial_state.time_step != 0:
                continue
            occupancy = obstacle.occupancy_at_time(config.h)
            if occupancy is not None:
                for shape in getattr(occupancy.shape, "shapes", [occupancy.shape]):
                    if hasattr(shape, "vertices"):
                        ax.add_patch(MplPolygon(shape.vertices, closed=True, facecolor="none", edgecolor=MUTED,
                                                lw=0.5, ls="--", zorder=2))
            shape = obstacle.obstacle_shape.rotate_translate_local(obstacle.initial_state.position,
                                                                   obstacle.initial_state.orientation)
            if hasattr(shape, "vertices"):
                ax.add_patch(MplPolygon(shape.vertices, closed=True, facecolor="#9a9a9a", edgecolor=TEXT, lw=0.5,
                                        zorder=4))
        shape = ego.obstacle_shape.rotate_translate_local(ego_state.position, ego_state.orientation)
        ax.add_patch(MplPolygon(shape.vertices, closed=True, facecolor="none", edgecolor=TEXT, lw=1.4, zorder=5))
        ax.set_xlim(x0 - 20, x0 + 45)
        ax.set_ylim(ys.min() - 0.5, ys.max() + 0.5)
        ax.set_aspect("equal")
        ax.set_ylabel("y [m]", color=MUTED, fontsize=8)
        ax.set_title(f"{name}: {'safe' if safe else 'unsafe (empty reachable set)'}", fontsize=8, color=TEXT,
                     loc="left")
    axes[-1, 0].set_xlabel("x [m]", color=MUTED)
    fig.suptitle(f"{os.path.basename(args.scenario)[:-4]}: {len(net.strip_ids)} strips of {config.strip_width:g} m, "
                 f"ego (outlined) in strips {net.occupied[0]}-{net.occupied[-1]}; reachable sets over h = {config.h} "
                 "(darker = later); per-type SPOT occupancy at the horizon dashed", fontsize=8, color=TEXT)
    legend = [(None, f"{n}: {'safe' if s else 'unsafe'}") for n, s, _ in results]
    fig.tight_layout()
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    fig.savefig(args.out, dpi=160)
    print(args.out, [t for _, t in legend])


if __name__ == "__main__":
    main()
