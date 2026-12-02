import copy
import os
from typing import Optional, Union, List
import numpy as np
from commonroad.scenario.scenario import Scenario

from commonroad_reach_semantic.data_structure.config.semantic_configuration_builder import (
    SemanticConfigurationBuilder,
)
from commonroad_reach_semantic.data_structure.config.semantic_configuration import (
    SemanticConfiguration,
)
from commonroad_reach_semantic.data_structure.environment_model.semantic_model import (
    SemanticModel,
)
from commonroad_reach_semantic.data_structure.reach.semantic_reach_interface import (
    SemanticReachableSetInterface,
)
from commonroad_reach_semantic.data_structure.rule.traffic_rule_interface import (
    TrafficRuleInterface,
)
from commonroad_reach_semantic.utility import visualization as util_visual

from crpred.basic_models.constant_velocity_predictor import (
    ConstantVelocityCurvilinearPredictor,
)
from crpred.utility.config import PredictorParams

from sandra.actions import LongitudinalAction, LateralAction, StripLateralAction
from sandra.config import (
    SanDRAConfiguration,
    COMMONROAD_REACH_SEMANTIC_ROOT,
    PROJECT_ROOT,
)
from sandra.utility.general import extract_ego_vehicle
from sandra.utility.road_network import EgoLaneNetwork, EgoStripNetwork, Lane
from sandra.verifier import ActionLTL, VerifierBase, VerificationStatus
from sandra.rules import INDIAN_RULES, IndianRule, InterstateRule, relaxation_order

from commonroad_spot.spot_interface import SPOTInterface


class ReachVerifier(VerifierBase):
    """Verifier using reachability analysis"""

    def __init__(
        self,
        scenario: Scenario,
        planning_problem,
        sandra_config: SanDRAConfiguration,
        ego_lane_network: EgoLaneNetwork = None,
        verbose: bool = True,
        scenario_folder: str = None,
        highenv: bool = False,
        ego_strip_network: "EgoStripNetwork" = None,
    ):

        # basic elements
        super().__init__()
        self.verbose = verbose
        self.scenario = scenario
        self.initial_state = planning_problem.initial_state
        self.sandra_config = sandra_config
        self.ego_lane_network = ego_lane_network
        self.ego_strip_network = ego_strip_network  # strip actions (use_strips)

        # reachability analysis configurations
        self.reach_config: Optional[SemanticConfiguration] = (
            SemanticConfigurationBuilder(
                COMMONROAD_REACH_SEMANTIC_ROOT
            ).build_configuration(str(scenario.scenario_id))
        )
        self.reach_config.traffic_rule.activated_rules = []
        if scenario_folder is None:
            scenario_folder = PROJECT_ROOT + "/scenarios/"
        self.reach_config.general.path_scenarios = scenario_folder
        self.reach_config.general.path_scenario = (
            scenario_folder + str(scenario.scenario_id) + ".xml"
        )
        self.reach_config.vehicle.ego.v_lon_min = 0.
        self.reach_config.vehicle.ego.t_react = 0.4
        self.reach_config.reachable_set.mode_computation = 8

        self.reach_config.planning.dt = scenario.dt
        if highenv:
            self.reach_config.vehicle.ego.v_lat_max = 12.
            self.reach_config.vehicle.ego.v_lat_min = -12.
            self.reach_config.vehicle.ego.a_lat_max = 4.
            self.reach_config.vehicle.ego.a_lat_min = -4.

            self.reach_config.vehicle.ego.a_lon_max = 6.
            self.reach_config.vehicle.ego.a_lon_min = -6.

            self.reach_config.vehicle.other.a_lon_min = -12.
            self.reach_config.vehicle.other.a_lon_max = 12.
        self.reach_config.planning.steps_computation = self.sandra_config.h
        self.reach_config.update()

        # remove ego vehicle if existed
        ego_vehicle = extract_ego_vehicle(scenario, planning_problem)
        if ego_vehicle:
            if ego_in_sce := self.reach_config.scenario.obstacle_by_id(
                ego_vehicle.obstacle_id
            ):
                self.reach_config.scenario.remove_obstacle(ego_in_sce)
                self.reset(
                    ego_lane_network=ego_lane_network,
                    scenario=self.reach_config.scenario,
                )
            self.reach_config.vehicle.ego.length = ego_vehicle.obstacle_shape.length
            self.reach_config.vehicle.ego.width = ego_vehicle.obstacle_shape.width
        else:
            self.reach_config.vehicle.ego.length = sandra_config.length
            self.reach_config.vehicle.ego.width = sandra_config.width

        # initialize semantic model and traffic rule interface
        if self.sandra_config.use_strips:
            # reach-semantic shrinks every lanelet region by 5 cm so that they do not
            # overlap; on 1 m strips the regions are 0.5-1 m wide and the 10 cm holes
            # between them can contain the ego vehicle's initial position, which then
            # lies in no lanelet and fails every lateral formula
            self.reach_config.semantic_model.buffer_polygon = 0.0
        # Indian rules (rule_set = "india"): targets and rule ghosts must exist before the semantic model
        self.india_rules = None
        if self.sandra_config.rule_set == "india" or self.sandra_config.follower_responsible:
            self.india_rules = self._build_india_rules()
        self.semantic_model = SemanticModel(self.reach_config)
        rule_interface = TrafficRuleInterface(self.reach_config, self.semantic_model)
        self.reach_interface = SemanticReachableSetInterface(
            self.reach_config, self.semantic_model, rule_interface
        )

        # default params to be stored
        self._default_a_lon_max = self.reach_config.vehicle.ego.a_lon_max
        self._default_a_lon_min = self.reach_config.vehicle.ego.a_lon_min

        # vehicle id for the preceding vehicle
        self._preceding_veh_id = None
        self._other_a_max = 12. # m/s^2

        # per-type set-based prediction (spot_per_type): computed once per verifier
        self._per_type_predicted = False
        self.spot_log = None

    def reset(
        self,
        reach_config: SemanticConfiguration = None,
        actions: List[Union[LongitudinalAction, LateralAction]] = None,
        rules: List[Union[InterstateRule]] = None,
        ego_lane_network: EgoLaneNetwork = None,
        scenario: Scenario = None,
    ):
        """resets configs"""
        if reach_config:
            self.reach_config = reach_config

            # update the config in the reach interface
            self.reach_interface.reset(
                config=self.reach_config,
            )

        if ego_lane_network:
            self.ego_lane_network = ego_lane_network
            if scenario:
                self.reach_config.update(
                    planning_problem=self.reach_config.planning_problem,
                    scenario=scenario,
                    CLCS=self.ego_lane_network.lane.clcs,
                )

        if actions:
            ltl_list = []
            if self.india_rules is not None:  # R_IN2 / R_IN3 change the configuration
                self.india_rules.apply(self.reach_config, list(rules or []))

            # reset the specification list within the rule interface
            for action in actions:
                if type(action) is LateralAction and EgoLaneNetwork is None:
                    AssertionError("For lateral actions, the lane network is needed!")
                action_ltl = self.parse_action(action)
                if action_ltl:
                    ltl_list.append(action_ltl)

            # including the formalized traffic rules
            if rules:
                for rule in rules:
                    rule_ltl = self.parse_traffic_rule(rule)
                    if rule_ltl:
                        ltl_list.append(rule_ltl)

            self.reach_config.traffic_rule.list_traffic_rules_activated = ltl_list

            rule_interface = TrafficRuleInterface(
                self.reach_config, self.semantic_model
            )
            for item in self.reach_config.traffic_rule.list_traffic_rules_activated:
                rule_interface._parse_traffic_rule(item, allow_abstract_rules=True)

            rule_interface.print_summary()
            self.reach_config.print_configuration_summary()

            # reset the interface
            self.reach_interface.reset(
                config=self.reach_config, rule_interface=rule_interface
            )

    def parse_action(
        self, action: Union[LongitudinalAction, LateralAction, None]
    ) -> str:
        """
        Parses the given action into an appropriate LTL formula or modifies reachability configuration.

        Returns:
            A string representing the corresponding LTL formula, or an empty string if handled by reach config.
        """
        if action == LongitudinalAction.ACCELERATE:
            self.reach_config.vehicle.ego.a_lon_min = self.sandra_config.a_lim
            self.reach_config.vehicle.ego.a_lon_max = self._default_a_lon_max
            return ""

        elif action == LongitudinalAction.DECELERATE:
            self.reach_config.vehicle.ego.a_lon_max = -self.sandra_config.a_lim
            self.reach_config.vehicle.ego.a_lon_min = self._default_a_lon_min
            return ""

        elif action == LongitudinalAction.KEEP:
            self.reach_config.vehicle.ego.a_lon_max = self.sandra_config.a_lim
            self.reach_config.vehicle.ego.a_lon_min = -self.sandra_config.a_lim
            return ""

        elif action == LateralAction.CHANGE_LEFT:
            if not self.ego_lane_network.lane_left_adjacent:
                raise AssertionError(f"No left adjacent lane for action {action}")
            clause = self._format_lane_clause(self.ego_lane_network.lane_left_adjacent)
            return ActionLTL.from_action(action).replace("InLeftAdjacentLane", clause)

        elif action == LateralAction.CHANGE_RIGHT:
            if not self.ego_lane_network.lane_right_adjacent:
                raise AssertionError(f"No right adjacent lane for action {action}")
            clause = self._format_lane_clause(self.ego_lane_network.lane_right_adjacent)
            return ActionLTL.from_action(action).replace("InRightAdjacentLane", clause)

        elif action == LateralAction.FOLLOW_LANE:
            if not self.ego_lane_network.lane:
                raise AssertionError(
                    f"No current lane assigned to ego for action {action}"
                )
            if not self.ego_lane_network.lane_left_adjacent and not self.ego_lane_network.lane_right_adjacent:
                return "LTL true"
            clause = self._format_lane_clause([self.ego_lane_network.lane])
            return ActionLTL.from_action(action).replace("InCurrentLane", clause)

        elif isinstance(action, StripLateralAction):
            if self.ego_strip_network is None:
                raise AssertionError(f"Strip action {action} needs an ego strip network")
            net = self.ego_strip_network
            strip_ids = net.footprint_strips_for(action) if net.containment else net.strips_for(action)
            if not strip_ids:
                raise AssertionError(f"Strip action {action} is not available here")
            placeholder = ActionLTL[action.name].value.split("(")[1].rstrip(")")
            if net.containment:  # footprint within the set: no other strip touched
                outside = net.complement(strip_ids)
                if not outside:
                    return "LTL true"
                clause = " & ".join(f"!InLanelet_{lid}" for lid in outside)
            else:
                clause = self._format_lanelet_clause(strip_ids)
            return ActionLTL.from_action(action).replace(placeholder, clause)

        elif action is None:
            return "LTL true"
        else:
            return ActionLTL.from_action(action)

    def parse_traffic_rule(
            self, traffic_rule: Union[InterstateRule, None]
    ) -> str:
        """
        Parses the given traffic rule into its corresponding LTL formula or applies
        modifications to the reachability configuration.
        """
        if isinstance(traffic_rule, IndianRule):
            return self.india_rules.formula(traffic_rule)
        if traffic_rule == InterstateRule.RG_1:
            initial_lanelet = self.scenario.lanelet_network.find_most_likely_lanelet_by_state(
                [self.initial_state]
            )[0]

            distance_min = np.inf
            self._preceding_veh_id = None

            for obstacle in self.scenario.dynamic_obstacles:
                # Get the lanelets the obstacle occupies
                obstacle_lanelets = self.scenario.lanelet_network.find_lanelet_by_position(
                    [obstacle.initial_state.position]
                )[0]

                # Only consider if ego and obstacle share a lanelet
                if initial_lanelet not in obstacle_lanelets:
                    continue

                # Check whether obstacle is in front of ego
                if is_in_front(self.initial_state, obstacle.initial_state, threshold=0.0):
                    distance = np.linalg.norm(
                        np.array(self.initial_state.position) - np.array(obstacle.initial_state.position)
                    )
                    if distance < distance_min:
                        distance_min = distance
                        self._preceding_veh_id = obstacle.obstacle_id

            if self._preceding_veh_id is not None and not self.sandra_config.use_sonia:
                return f"LTL G (SafeDistance_V{self._preceding_veh_id})"
            elif self.sandra_config.use_rules_in_reach and self.sandra_config.use_sonia and self._preceding_veh_id is not None:
                phantom_obs = self.reach_config.scenario.obstacle_by_id(85748)

                # --- most likely prediction
                predict_config = PredictorParams(
                    num_steps_prediction=self.sandra_config.h + 1, dt=self.sandra_config.dt
                )
                predictor = ConstantVelocityCurvilinearPredictor(predict_config)
                scenario_to_be_predicted = copy.deepcopy(self.reach_config.scenario)
                for obstacle in scenario_to_be_predicted.dynamic_obstacles:
                    obstacle.prediction = None
                predicted_scenario = predictor.predict(scenario_to_be_predicted, initial_time_step=1)
                phantom_obs.prediction = predicted_scenario.obstacle_by_id(85748).prediction

                return f"LTL G (!Behind_V{phantom_obs.obstacle_id} | SafeDistance_V{phantom_obs.obstacle_id})"
            else:
                return ""
        elif traffic_rule == InterstateRule.RG_3:
            return  "LTL G (KeepsBrakeSpeedLimit & KeepsFovSpeedLimit & KeepsTypeSpeedLimit & KeepsLaneSpeedLimit)"
        elif traffic_rule == InterstateRule.RG_2:
            self.reach_config.vehicle.ego.a_lon_min = -2.0
            return ""
        else:
            raise NotImplementedError(f"The rule {traffic_rule} is not supported.")

    @staticmethod
    def _format_lanelet_clause(lanelet_ids: List[int]) -> str:
        """Disjunctive clause over lanelet IDs (strip sets)."""
        return " | ".join(f"InLanelet_{lid}" for lid in lanelet_ids)

    def _format_lane_clause(self, lanes: List[Lane]) -> str:
        """
        Converts a list of lanes to a disjunctive clause over lanelet IDs.
        """
        lanelet_ids = []
        for lane in lanes:
            lanelet_ids.extend(lane.contained_ids)
        return " | ".join(f"InLanelet_{lid}" for lid in lanelet_ids)

    def verify(
        self,
        actions: List[Union[LongitudinalAction, LateralAction]],
        rules: List[Union[InterstateRule]] = None,
        only_in_lane: bool = False,
    ) -> VerificationStatus:
        if self.sandra_config.use_rules_in_reach and rules is None:
            rules = self.default_rules()

        if self.sandra_config.follower_responsible and not self.sandra_config.use_sonia:
            self._clip_followers()
        if self.sandra_config.use_sonia:
            return self.verify_sonia(actions, rules, only_in_lane)
        else:
            return self.verify_base(actions, rules)

    def verify_base(
        self,
        actions: List[Union[LongitudinalAction, LateralAction]],
        rules: List[Union[InterstateRule]],
    ) -> VerificationStatus:
        """
        verifies the given actions (in a list)
        """
        print("[Verifier] Resetting with given actions...")
        self.reset(
            actions=actions,
            rules=rules,
        )

        if self.india_rules is not None and self.india_rules.speed_infeasible(
                self.reach_config, self.sandra_config.h * self.reach_config.planning.dt):
            print("[Verifier] Result: UNSAFE – the action cannot keep the speed limit (R_IN3).")
            return VerificationStatus.UNSAFE

        print("[Verifier] Computing reachable sets...")
        try:
            # the formulas corresponding to all actions are conjunctively combined.
            self.reach_interface.compute_reachable_sets(
                step_end=self.sandra_config.h, verbose=self.verbose
            )
        except Exception as e:
            print("[Error] Exception during reachable set computation:", str(e))
            return VerificationStatus.UNSAFE

        # plot
        if self.sandra_config.visualize_reach:
            util_visual.plot_scenario_with_reachable_sets(
                self.reach_interface, save_gif=True
            )
            util_visual.plot_scenario_with_regions(self.semantic_model, "CVLN")

        # Checks whether the last time step in the horizon is reachable, i.e., whether the reachable set is empty
        if self.sandra_config.h >= len(self.reach_interface.reachable_set):
            print("[Verifier] Result: UNSAFE – Horizon index out of range.")
            return VerificationStatus.UNSAFE
        elif not self.reach_interface.reachable_set[self.sandra_config.h]:
            print("[Verifier] Result: UNSAFE – Final reachable set is empty.")
            return VerificationStatus.UNSAFE
        else:
            print("[Verifier] Result: SAFE")
            return VerificationStatus.SAFE

    def verify_sonia(
        self,
        actions: List[Union[LongitudinalAction, LateralAction]],
        rules: List[Union[InterstateRule]],
        only_in_lane: bool = False,
    ) -> VerificationStatus:
        if self.sandra_config.spot_per_type:
            return self.verify_sonia_per_type(actions, rules)
        update_dict = {
            "Vehicle": {
                0: {  # 0 means that all vehicles will be changed
                    "a_max": self._other_a_max,
                    "v_max": 30.0,
                    "compute_occ_m1": True,
                    "compute_occ_m2": True,
                    "compute_occ_m3": True,
                    "onlyInLane": only_in_lane,
                }
            },
            "EgoVehicle": {
                0: {  # ID is ignored for ego vehicle (which is created based on cr_planning problem)
                    "a_max": 6.0,
                    "length": 5.0,
                    "width": 2.0,
                }
            },
        }
        sonia_interface = SPOTInterface(
            scenario=self.reach_config.scenario,
            planning_problem=self.reach_config.planning_problem,
        )
        sonia_interface.set_logging_mode(True)
        sonia_interface.update_properties(update_dict)
        prediction_dict, scenario_time_step, occ_poly_list_dict, vel_interval_dict = (
            sonia_interface.do_occupancy_prediction(
                prediction_horizon=self.sandra_config.h + 1, update_dict=update_dict
            )
        )
        set_based_prediction_dict = sonia_interface.postprocess_results(
            scenario_time_step, prediction_dict, increment=1e-2
        )
        sonia_interface.update_scenario_with_results(
            set_based_prediction_dict, scenario_to_update=self.reach_config.scenario
        )

        return self.verify_base(
            actions=actions,
            rules=rules,
        )

    def verify_sonia_per_type(
        self,
        actions: List[Union[LongitudinalAction, LateralAction]],
        rules: List[Union[InterstateRule]],
    ) -> VerificationStatus:
        """Set-based verification with calibrated per-class SPOT limits.

        The occupancy prediction does not depend on the action, so it is
        computed once per verifier (original verify_sonia re-runs SPOT, which
        then finds no obstacle left to predict)."""
        if not self._per_type_predicted:
            self.spot_log = self._predict_per_type()
            self._per_type_predicted = True
            log = self.spot_log
            print(f"[Verifier] per-type SPOT: {log['relevant']} of {log['present'] + log['phantoms']} "
                  f"obstacles predicted ({log['filtered']} filtered as unreachable), "
                  f"{log['late_replaced']} late entrants replaced by {log['phantoms']} phantoms, "
                  f"{log['late_kept']} kept with recorded trajectory, {log['spot_seconds']:.2f} s")
        return self.verify_base(actions=actions, rules=rules)

    def _predict_per_type(self) -> dict:
        """Write per-type SPOT occupancy into the reach scenario; returns a log entry."""
        import time

        from sandra.india import set_based
        from sandra.india.spot_limits import (
            class_limits, fail_on_rejected_update, load_limits, per_type_update, vehicle_entry,
        )

        config = self.sandra_config
        path = config.limits_file
        limits = load_limits(path if os.path.isabs(path) else os.path.join(PROJECT_ROOT, path))
        level = config.spot_limit_level
        scenario = self.reach_config.scenario
        ego = self.reach_config.vehicle.ego
        ego_state = self.reach_config.planning_problem.initial_state
        horizon = (config.h + 1) * scenario.dt

        classes = set_based.obstacle_classes(scenario, set_based.load_meta(self.reach_config.general.path_scenario))
        from sandra.india.rules import is_ghost
        present = [o for o in scenario.dynamic_obstacles
                   if o.initial_state.time_step == 0 and classes.get(o.obstacle_id) in limits["classes"]
                   and not is_ghost(o.obstacle_id)]  # rule ghosts lie inside their obstacle's occupancy
        late = [o for o in scenario.dynamic_obstacles if o.initial_state.time_step > 0]

        # vehicles appearing later: phantoms over the unobserved entry zones
        phantoms, replaced, plim = [], [], set_based.phantom_limits(limits, level)
        if config.spot_entry_zone > 0:
            zones = set_based.entry_zones(scenario, config.spot_entry_zone, ego_state, ego.length)
            replaced = [o for o in late
                        if any(set_based.in_zone(o.initial_state.position, z) for z in zones)]
            for obstacle in replaced:
                scenario.remove_obstacle(obstacle)
            phantoms = set_based.make_phantoms(zones, plim["v_max"], uncertain=True)

        limits_by_id = {o.obstacle_id: class_limits(limits, classes[o.obstacle_id], level) for o in present}
        limits_by_id.update({p.obstacle_id: plim for p in phantoms})
        relevant, filtered = set_based.relevant_obstacles(
            present + phantoms, ego_state, (ego.length, ego.width), ego.a_lon_max, limits_by_id, horizon)

        spot_seconds = 0.0
        if relevant:
            spot_scenario = copy.deepcopy(scenario)
            relevant_ids = {o.obstacle_id for o in relevant}
            for phantom in phantoms:
                if phantom.obstacle_id in relevant_ids:
                    spot_scenario.add_objects(copy.deepcopy(phantom))
            real = {o.obstacle_id: classes[o.obstacle_id] for o in relevant if o.obstacle_id < set_based.PHANTOM_ID_START}
            pedestrians = [i for i in real if scenario.obstacle_by_id(i).obstacle_type.value == "pedestrian"]
            update = per_type_update(limits, real, pedestrians, level=level, relaxed=list(limits["classes"]),
                                     safe_distance=config.spot_safe_distance)
            update.setdefault("Vehicle", {})
            for phantom in phantoms:
                if phantom.obstacle_id in relevant_ids:
                    update["Vehicle"][phantom.obstacle_id] = vehicle_entry(plim, True, config.spot_safe_distance)
            sonia_interface = SPOTInterface(scenario=spot_scenario,
                                            planning_problem=self.reach_config.planning_problem)
            sonia_interface.set_logging_mode(True)
            start = time.perf_counter()
            with fail_on_rejected_update():
                prediction_dict, step, _, _ = sonia_interface.do_occupancy_prediction(
                    prediction_horizon=config.h + 1, update_dict=update,
                    for_obstacles=[spot_scenario.obstacle_by_id(i) for i in relevant_ids])
            spot_seconds = time.perf_counter() - start
            result = sonia_interface.postprocess_results(step, prediction_dict, increment=1e-2)
            sonia_interface.update_scenario_with_results(result, scenario_to_update=spot_scenario)
            for obstacle_id in relevant_ids:
                predicted = spot_scenario.obstacle_by_id(obstacle_id)
                if obstacle_id >= set_based.PHANTOM_ID_START:
                    state = copy.deepcopy(predicted.initial_state)
                    state.velocity = plim["v_max"] / 2  # point value for the reach scenario
                    scenario.add_objects(type(predicted)(obstacle_id, predicted.obstacle_type,
                                                         predicted.obstacle_shape, state, predicted.prediction))
                else:
                    scenario.obstacle_by_id(obstacle_id).prediction = predicted.prediction
        clipped = {}
        if config.follower_responsible:
            relevant_phantoms = [p.obstacle_id for p in phantoms
                                 if scenario.obstacle_by_id(p.obstacle_id) is not None]
            clipped = self._clip_followers(phantom_ids=relevant_phantoms)
        return {
            "obstacles": len(present) + len(late),
            "present": len(present),
            "late_replaced": len(replaced),
            "late_kept": len(late) - len(replaced),
            "phantoms": len(phantoms),
            "relevant": len(relevant),
            "filtered": len(filtered),
            "level": level,
            "spot_seconds": spot_seconds,
            "followers_clipped": len(clipped),
        }

    # ------------------------------------------------------------------ #
    # Indian rules and rule priority (Phase 5, C3/C4)
    def default_rules(self) -> list:
        if self.sandra_config.rule_set == "india":
            return list(INDIAN_RULES)
        return [InterstateRule.RG_1, InterstateRule.RG_2, InterstateRule.RG_3]

    def _build_india_rules(self):
        from sandra.india import set_based
        from sandra.india.rules import IndiaRuleContext

        config = self.sandra_config
        scenario = self.reach_config.scenario
        frame = self.ego_strip_network
        if frame is None:  # lane map: the lanes are the "strips" of the rule frame
            obstacles = list(scenario.dynamic_obstacles)
            frame = EgoStripNetwork.from_scenario(scenario.lanelet_network, self.initial_state,
                                                  self.reach_config.vehicle.ego.length,
                                                  self.reach_config.vehicle.ego.width, obstacles)
        path = config.limits_file
        limits_file = path if os.path.isabs(path) else os.path.join(PROJECT_ROOT, path)
        classes = set_based.obstacle_classes(scenario, set_based.load_meta(self.reach_config.general.path_scenario))
        use_ghosts = config.use_sonia and config.spot_per_type
        ego = self.reach_config.vehicle.ego
        return IndiaRuleContext.build(scenario, self.initial_state, ego.length, frame, config, classes,
                                      limits_file, use_ghosts, config.h + 1, ego.a_lon_min, ego.t_react)

    def _clip_followers(self, phantom_ids=()) -> dict:
        """Follower responsibility, once per verifier (after the prediction)."""
        if self.india_rules.followers_clipped is None:
            self.india_rules.clip_followers(self.reach_config.scenario, self.scenario.lanelet_network,
                                            self.sandra_config.h + 1, phantom_ids)
        return self.india_rules.followers_clipped

    def verify_with_priority(self, candidates: list, rules: list = None) -> dict:
        """Rule priority relaxation (rule_priority): verify all candidates with
        all rules; while none is safe, drop the next rule of
        sandra.rules.relaxation_order and verify again. Collision freedom is
        not a rule and is never dropped. Returns the statuses per candidate,
        the rules that were active for them and the drop log."""
        rules = list(self.default_rules() if rules is None else rules)
        active, log = list(rules), []
        order = relaxation_order(rules)
        while True:
            statuses = []
            for candidate in candidates:
                try:
                    statuses.append(self.verify(list(candidate), rules=active))
                except Exception:  # action not available here (as the decider's loop)
                    statuses.append(VerificationStatus.UNSAFE)
            safe = [i for i, status in enumerate(statuses) if status == VerificationStatus.SAFE]
            log.append({"active": [r.name for r in active], "safe": safe})
            if safe or not active:
                break
            dropped = next(r for r in order if r in active)
            active.remove(dropped)
            log[-1]["dropped_next"] = dropped.name
        return {"statuses": statuses, "active": active,
                "dropped": [r.name for r in rules if r not in active], "log": log}

    def extract_corridor(self):
        # todo: goal shape?
        return self.reach_interface.extract_driving_corridors(to_goal_region=False)[0]


def is_in_front(ego_state, obs_state, threshold=0.0):
    """
    Orientation check ensures that only obstacles in the driving direction of the ego
     are considered “in front, not just geometrically ahead along the lanelet.
     """
    # Ego position and heading
    ego_pos = np.array([ego_state.position[0], ego_state.position[1]])
    ego_heading = ego_state.orientation  # in radians
    ego_dir = np.array([np.cos(ego_heading), np.sin(ego_heading)])

    # Obstacle position
    obs_pos = np.array([obs_state.position[0], obs_state.position[1]])

    # Vector from ego to obstacle
    v = obs_pos - ego_pos

    # Projection of v onto ego's direction
    projection = np.dot(v, ego_dir)

    return projection > threshold