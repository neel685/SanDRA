"""
Record the deterministic part of a SanDRA decision step for one CommonRoad
scenario, so that later changes can be checked against it.

For the given scenario this stores:
  * the describer's system prompt, user prompt and response schema,
  * the verification result of every (longitudinal, lateral) action pair,
    for most-likely prediction and for set-based (SPOT) prediction.

The pipeline is built exactly as in ``commonroad_run.py``. No LLM is queried,
so the output does not depend on model randomness.

Usage:
    python tools/golden_output.py --scenario DEU_Goeppingen-37_1_T-4 \
        --out test/india/golden/DEU_Goeppingen-37_1_T-4.json
"""

import argparse
import contextlib
import io
import itertools
import json
import os
import time

import matplotlib

matplotlib.use("Agg")

from sandra.actions import LateralAction, LongitudinalAction
from sandra.commonroad.describer import CommonRoadDescriber
from sandra.commonroad.reach import ReachVerifier
from sandra.config import PROJECT_ROOT, SanDRAConfiguration
from sandra.utility.general import extract_scenario_and_planning_problem
from sandra.utility.road_network import EgoLaneNetwork, RoadNetwork

LONGITUDINAL = [
    LongitudinalAction.KEEP,
    LongitudinalAction.ACCELERATE,
    LongitudinalAction.DECELERATE,
]
LATERAL = [
    LateralAction.FOLLOW_LANE,
    LateralAction.CHANGE_LEFT,
    LateralAction.CHANGE_RIGHT,
]


def build_pipeline(scenario_path: str, config: SanDRAConfiguration):
    """Build describer and verifier as commonroad_run.py does."""
    scenario, planning_problem = extract_scenario_and_planning_problem(scenario_path)
    describer = CommonRoadDescriber(
        scenario,
        planning_problem,
        0,
        config,
        role="Don't change the lanes too often. ",
        scenario_type="highway",
    )
    road_network = RoadNetwork.from_lanelet_network_and_position(
        scenario.lanelet_network,
        planning_problem.initial_state.position,
        consider_reversed=True,
        consider_incoming=True,
    )
    ego_lane_network = EgoLaneNetwork.from_route_planner(
        scenario.lanelet_network,
        planning_problem,
        road_network,
    )
    scenario_folder = os.path.dirname(os.path.abspath(scenario_path)) + "/"
    verifier = ReachVerifier(
        scenario,
        planning_problem,
        config,
        ego_lane_network=ego_lane_network,
        highenv=True,
        scenario_folder=scenario_folder,
        verbose=False,
    )
    return describer, verifier


def verify_all_pairs(verifier: ReachVerifier) -> dict:
    """Verify every action pair; exceptions are recorded, not raised."""
    results = {}
    for long_act, lat_act in itertools.product(LONGITUDINAL, LATERAL):
        key = f"{long_act.value}|{lat_act.value}"
        start = time.perf_counter()
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                status = verifier.verify([long_act, lat_act]).value
        except Exception as exc:  # recorded so the golden file is complete
            status = f"error:{type(exc).__name__}"
        results[key] = {
            "status": status,
            "seconds": round(time.perf_counter() - start, 4),
        }
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--scenario", default="DEU_Goeppingen-37_1_T-4")
    parser.add_argument("--scenario-dir", default=os.path.join(PROJECT_ROOT, "scenarios"))
    parser.add_argument("--out", required=True)
    args = parser.parse_args()

    scenario_path = os.path.join(args.scenario_dir, args.scenario + ".xml")
    record = {"scenario": args.scenario, "modes": {}}

    for mode, use_sonia, horizon in [("most_likely", False, 15), ("set_based", True, 8)]:
        config = SanDRAConfiguration()
        config.use_sonia = use_sonia
        config.h = horizon
        describer, verifier = build_pipeline(scenario_path, config)
        record["modes"][mode] = {
            "h": horizon,
            "prompts": {
                "system": describer.system_prompt(),
                "user": describer.user_prompt(),
                "schema": describer.schema(),
            },
            "verification": verify_all_pairs(verifier),
        }

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, "w") as handle:
        json.dump(record, handle, indent=2, sort_keys=True)
    for mode, data in record["modes"].items():
        summary = {k: v["status"] for k, v in data["verification"].items()}
        print(mode, json.dumps(summary))


if __name__ == "__main__":
    main()
