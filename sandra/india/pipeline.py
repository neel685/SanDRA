"""
Build the SanDRA pipeline for a converted lane-less scenario.

As in ``commonroad_run.py`` (describer, road network, ego lane network,
``ReachVerifier`` with the highway settings); with
``SanDRAConfiguration.use_strips`` it also builds the ``EgoStripNetwork``
that the strip actions need. With the flags off the pipeline is the original
one.
"""

import os
from typing import Optional, Tuple

from sandra.commonroad.describer import CommonRoadDescriber
from sandra.commonroad.reach import ReachVerifier
from sandra.config import SanDRAConfiguration
from sandra.utility.general import extract_ego_vehicle, extract_scenario_and_planning_problem
from sandra.utility.road_network import EgoLaneNetwork, EgoStripNetwork, RoadNetwork


def build_strip_network(scenario, planning_problem, config: SanDRAConfiguration) -> EgoStripNetwork:
    ego = extract_ego_vehicle(scenario, planning_problem)
    length, width = ((ego.obstacle_shape.length, ego.obstacle_shape.width) if ego
                     else (config.length, config.width))
    others = [o for o in scenario.dynamic_obstacles if ego is None or o.obstacle_id != ego.obstacle_id]
    return EgoStripNetwork.from_scenario(scenario.lanelet_network, planning_problem.initial_state, length, width,
                                         others, max_shift_k=config.max_shift_k,
                                         containment=config.strip_containment)


def build_pipeline(
    scenario_path: str, config: SanDRAConfiguration, verbose: bool = False
) -> Tuple[CommonRoadDescriber, ReachVerifier, Optional[EgoStripNetwork]]:
    scenario, planning_problem = extract_scenario_and_planning_problem(scenario_path)
    if config.describer_mode == "strip":
        from sandra.india import set_based
        from sandra.india.describer import StripDescriber

        describer = StripDescriber(scenario, planning_problem, 0, config, role="Don't shift strips too often. ",
                                   scenario_meta=set_based.load_meta(scenario_path))
    else:
        describer = CommonRoadDescriber(scenario, planning_problem, 0, config,
                                        role="Don't change the lanes too often. ", scenario_type="highway")
    road_network = RoadNetwork.from_lanelet_network_and_position(
        scenario.lanelet_network, planning_problem.initial_state.position,
        consider_reversed=True, consider_incoming=True)
    ego_lane_network = EgoLaneNetwork.from_route_planner(scenario.lanelet_network, planning_problem, road_network)
    strip_network = build_strip_network(scenario, planning_problem, config) if config.use_strips else None
    verifier = ReachVerifier(scenario, planning_problem, config, ego_lane_network=ego_lane_network, highenv=True,
                             scenario_folder=os.path.dirname(os.path.abspath(scenario_path)) + "/",
                             verbose=verbose, ego_strip_network=strip_network)
    return describer, verifier, strip_network
