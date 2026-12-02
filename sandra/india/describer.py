"""
Scene description in strip and road-user-type terms (Phase 6, C5).

``StripDescriber`` (``describer_mode = "strip"``) describes a strip map the
way the strip actions see it: the ego vehicle's strips, the free gaps, and
every road user by its everyday type ("two-wheeler", "auto", "bus"), its
strips relative to the ego vehicle, the longitudinal gap and the closing
speed, e.g.

    Two-wheeler 1012: in strips 7-8, 2 strips to your left, 8.0 m ahead,
    closing at 2.1 m/s. ...

Only road users present at the current time step are described, nearest
first (``describer_max_road_users``). The time-to-collision is computed
along the road for road users that share a strip with the ego vehicle
(CriMe's lane-based TTC does not apply to strips and is not used). The
available lateral actions are the strip actions of ``EgoStripNetwork``,
each explained with its strips. The output schema (top-k ranked pairs and
the chain of thought) is the one of ``CommonRoadDescriber``.

``indian_rules_description`` is the traffic-rule prompt for ``rule_set =
"india"`` (R_IN1-R_IN5 with the speed limit and the calibrated clearances at
the ego vehicle's speed); ``CommonRoadDescriber`` uses it for both
describer modes.
"""

import os
from typing import Dict, List, Optional, Tuple

import numpy as np
from commonroad.scenario.obstacle import DynamicObstacle, ObstacleType

from sandra.actions import LongitudinalAction, StripLateralAction
from sandra.commonroad.describer import CommonRoadDescriber
from sandra.config import PROJECT_ROOT, SanDRAConfiguration
from sandra.rules import INDIAN_RULES, IndianRule
from sandra.utility.road_network import EgoStripNetwork

DEFAULT_CLASS_MAP = os.path.join(PROJECT_ROOT, "data", "calibration", "class_map.yaml")
DEFAULT_LIMITS = os.path.join(PROJECT_ROOT, "data", "calibration", "limits.json")

#: everyday names when the class map has no entry for an obstacle
TYPE_NAMES = {
    ObstacleType.CAR: "car", ObstacleType.MOTORCYCLE: "two-wheeler", ObstacleType.BUS: "bus",
    ObstacleType.TRUCK: "truck", ObstacleType.BICYCLE: "bicycle", ObstacleType.PEDESTRIAN: "pedestrian",
    ObstacleType.PRIORITY_VEHICLE: "vehicle",
}
#: classes listed with their clearance in the R_IN2 prompt, in this order
CLEARANCE_CLASSES = ["M2W", "M3W", "Car", "LCV", "Bus", "HCV", "Bicycle", "Pedestrian"]
SIDE_TOLERANCE = 1e-3  # [m] as EgoStripNetwork
TTC_MAX = 20.0  # [s] longer times to collision are not mentioned


def class_names(class_map_file: str = DEFAULT_CLASS_MAP) -> Dict[str, str]:
    """Class code -> everyday name from the class map."""
    from sandra.india.iitd import ClassMap

    if not os.path.exists(class_map_file):
        return {}
    return {c.code: c.name for c in ClassMap.load(class_map_file).classes.values()}


def strip_range(strips: List[int]) -> str:
    return f"strip {strips[0]}" if len(strips) == 1 else f"strips {strips[0]}–{strips[-1]}"


def indian_rules_description(config: SanDRAConfiguration, ego_velocity: float, class_name: Dict[str, str],
                             velocity_descr, limits_file: str = DEFAULT_LIMITS) -> str:
    """Traffic-rule prompt for rule_set = "india"."""
    from sandra.india.rules import clearance, load_clearance

    text = ("Please adhere to the traffic regulations in India (Motor Vehicles (Driving) Regulations, 2017); "
            "there are no lane markings, and positions are given in strips:")
    titles = {IndianRule.RIN_1: "Safe distance to the vehicle ahead", IndianRule.RIN_2: "Lateral clearance",
              IndianRule.RIN_3: "Speed limit", IndianRule.RIN_4: "Overtaking",
              IndianRule.RIN_5: "Keep left"}
    for i, rule in enumerate(INDIAN_RULES, start=1):
        text += f"\n{i}) {titles[rule]}: {rule.value}"
        if rule == IndianRule.RIN_2:
            table = load_clearance(limits_file) if os.path.exists(limits_file) else None
            if table:
                codes = [c for c in CLEARANCE_CLASSES if c in table.get("by_class", {})]
                parts = [f"{class_name.get(c, c.lower())} {clearance(table, c, ego_velocity):.2f} m" for c in codes]
                text += f" At your current speed keep at least: {', '.join(parts)}."
        elif rule == IndianRule.RIN_3:
            text += f" The speed limit is {velocity_descr(velocity=config.india_speed_limit)}."
            if config.india_speed_decelerate and ego_velocity > config.india_speed_limit:
                text += " You are above it: decelerate."
    return text


class StripDescriber(CommonRoadDescriber):
    """CommonRoadDescriber on a strip map with strip actions (describer_mode = "strip")."""

    def __init__(self, scenario, planning_problem, timestep: int, config: SanDRAConfiguration,
                 class_map_file: str = DEFAULT_CLASS_MAP, scenario_meta: Optional[dict] = None, **kwargs):
        from sandra.india import set_based

        self.strip_network: Optional[EgoStripNetwork] = None
        self.class_name = class_names(class_map_file)
        self.obstacle_class = set_based.obstacle_classes(scenario, scenario_meta)
        kwargs.setdefault("scenario_type", None)
        kwargs["describe_ttc"] = False  # see the module docstring
        super().__init__(scenario, planning_problem, timestep, config, **kwargs)

    # ------------------------------------------------------------------ #
    def update(self, timestep=None):
        super().update(timestep)
        others = [o for o in self.scenario.dynamic_obstacles
                  if not self.ego_vehicle or o.obstacle_id != self.ego_vehicle.obstacle_id]
        self.strip_network = EgoStripNetwork.from_scenario(
            self.scenario.lanelet_network, self.ego_state, self.config.length, self.config.width, others,
            max_shift_k=self.config.max_shift_k, containment=self.config.strip_containment)

    def name_of(self, obstacle: DynamicObstacle) -> str:
        code = self.obstacle_class.get(obstacle.obstacle_id)
        if code and code in self.class_name:
            return self.class_name[code]
        return TYPE_NAMES.get(obstacle.obstacle_type, obstacle.obstacle_type.value)

    def _state(self, obstacle: DynamicObstacle):
        """State at the current time step, None if the road user is not on the road then."""
        return obstacle.state_at_time(self.timestep)

    def _get_relevant_obstacles(self, perception_radius: float) -> list:
        """Road users present now within the radius, nearest first, at most describer_max_road_users."""
        centre = np.asarray(self.ego_state.position)
        present = []
        for obstacle in self.scenario.dynamic_obstacles:
            state = self._state(obstacle)
            if state is None:
                continue
            distance = float(np.linalg.norm(np.asarray(state.position) - centre))
            if distance < perception_radius:
                present.append((distance, obstacle))
        present.sort(key=lambda item: item[0])
        return [o for _, o in present][: self.config.describer_max_road_users + (1 if self.ego_vehicle else 0)]

    def _footprint_sd(self, obstacle: DynamicObstacle, state) -> Optional[np.ndarray]:
        shape = obstacle.obstacle_shape.rotate_translate_local(np.asarray(state.position),
                                                               getattr(state, "orientation", 0.0))
        sd = []
        for x, y in np.asarray(shape.vertices):
            try:
                sd.append(self.strip_network.lane.clcs.convert_to_curvilinear_coords(x, y))
            except Exception:  # outside the projection domain
                pass
        return np.asarray(sd) if sd else None

    def _strips_of(self, d_min: float, d_max: float) -> List[int]:
        net = self.strip_network
        first, last = net._index_range(net.bounds, d_min, d_max, SIDE_TOLERANCE)
        return net.strip_ids[first:last + 1]

    def _relative_strips(self, strips: List[int]) -> str:
        ego = self.strip_network.occupied
        if strips[-1] < ego[0]:
            n = ego[0] - strips[-1]
            return f"{n} strip{'s' if n > 1 else ''} to your right"
        if strips[0] > ego[-1]:
            n = strips[0] - ego[-1]
            return f"{n} strip{'s' if n > 1 else ''} to your left"
        shared = [s for s in strips if ego[0] <= s <= ego[-1]]
        return f"sharing {strip_range(shared)} with you"

    def _longitudinal(self, sd: np.ndarray, v_other: float) -> Tuple[str, Optional[str], Optional[float]]:
        """Where the road user is along the road, its relative motion, and the
        time until the gap closes (None if beside or not closing)."""
        ego_sd = self._footprint_sd(self.ego_vehicle, self.ego_state) if self.ego_vehicle else None
        s_ego = self.strip_network.lane.clcs.convert_to_curvilinear_coords(*np.asarray(self.ego_state.position))[0]
        half = self.config.length / 2
        ego_min, ego_max = (ego_sd[:, 0].min(), ego_sd[:, 0].max()) if ego_sd is not None else (s_ego - half,
                                                                                                   s_ego + half)
        v_ego = float(self.ego_state.velocity)
        if sd[:, 0].min() > ego_max:
            gap, closing = sd[:, 0].min() - ego_max, v_ego - v_other
            where = f"{gap:.1f} m ahead"
        elif sd[:, 0].max() < ego_min:
            gap, closing = ego_min - sd[:, 0].max(), v_other - v_ego
            where = f"{gap:.1f} m behind"
        else:
            diff = v_other - v_ego
            rel = (f"{abs(diff):.1f} m/s {'faster' if diff > 0 else 'slower'} than you" if abs(diff) >= 0.05
                   else "at your speed")
            return "beside you", rel, None
        if abs(closing) < 0.05:
            return where, "keeping the distance", None
        if closing > 0:
            return where, f"closing at {closing:.1f} m/s", gap / closing
        return where, f"moving away at {-closing:.1f} m/s", None

    # ------------------------------------------------------------------ #
    def _describe_vehicle(self, vehicle: DynamicObstacle) -> Optional[str]:
        state = self._state(vehicle)
        if state is None:
            return None
        sd = self._footprint_sd(vehicle, state)
        if sd is None:
            return None
        strips = self._strips_of(sd[:, 1].min(), sd[:, 1].max())
        v = float(getattr(state, "velocity", 0.0) or 0.0)
        where, relative, ttc = self._longitudinal(sd, v)
        text = f"in {strip_range(strips)}, {self._relative_strips(strips)}, {where}, {relative}. "
        text += f"Its velocity is {self.velocity_descr(velocity=v)}"
        a = getattr(state, "acceleration", None)
        if a is not None:
            text += f" and acceleration is {self.acceleration_descr(acceleration=float(a))}"
        text += "."
        ego = self.strip_network.occupied
        if (ttc is not None and ttc <= TTC_MAX
                and strips[0] <= ego[-1] and strips[-1] >= ego[0]):  # shares a strip with you
            text += f" The time-to-collision is {ttc:.1f} s."
        return text

    def _describe_obstacles(self) -> str:
        lines = []
        for obstacle in self._get_relevant_obstacles(self.config.perception_radius):
            if self.ego_vehicle and obstacle.obstacle_id == self.ego_vehicle.obstacle_id:
                continue
            description = self._describe_vehicle(obstacle)
            if description is None:
                continue
            name = self.name_of(obstacle)
            lines.append(f"    - {name[0].upper() + name[1:]} {obstacle.obstacle_id}: {description}")
        if not lines:
            return "There are no road users around you."
        return "Here is an overview of all road users around you:\n" + "\n".join(lines) + "\n"

    def _gap_side(self, gap) -> str:
        ego = self.strip_network.occupied
        if gap.strip_ids[0] > ego[-1]:
            return "on your left"
        if gap.strip_ids[-1] < ego[0]:
            return "on your right"
        return "around you"

    def _describe_ego_state(self) -> str:
        net = self.strip_network
        width = float(net.bounds[-1] - net.bounds[0])
        strip_width = width / len(net.strip_ids)
        text = (f"You are driving on a road without lane markings shared by cars, two-wheelers, autos, buses and "
                f"trucks. The road is {width:.1f} m wide and divided into {len(net.strip_ids)} strips of "
                f"{strip_width:.1f} m, numbered from 1 at the right edge to {len(net.strip_ids)} at the left edge. ")
        text += (f"You occupy {strip_range(net.occupied)}; there are {float(net.bounds[-1] - net.ego_d[1]):.1f} m "
                 f"of road on your left and {float(net.ego_d[0] - net.bounds[0]):.1f} m on your right. ")
        if net.gaps:
            parts = [f"{strip_range(g.strip_ids)} {self._gap_side(g)} ({g.width:.1f} m wide)" for g in net.gaps]
            text += "Free gaps ahead: " + "; ".join(parts) + ". "
        else:
            text += "There is no free gap wide enough for you ahead. "
        text += (f"\nYour velocity is {self.velocity_descr(self.ego_state)}, "
                 f"orientation is {self.orientation_descr(self.ego_state)}, "
                 f"and acceleration is {self.acceleration_descr(self.ego_state)}. ")
        if self.ego_past_action:
            text += f"Your last actions are: {', '.join(a.value for a in self.ego_past_action)}. "
        return text

    def _action_meaning(self, action: StripLateralAction) -> str:
        net = self.strip_network
        strips = net.footprint_strips_for(action) if net.containment else net.strips_for(action)
        if action == StripLateralAction.KEEP_STRIPS:
            return f"stay within your current {strip_range(strips)}"
        if action == StripLateralAction.ENTER_GAP:
            return f"move into the free gap at {strip_range(strips)}"
        side = "left" if action.shift > 0 else "right"
        k = abs(action.shift)
        return f"move {k} strip{'s' if k > 1 else ''} to the {side}, into {strip_range(strips)}"

    def _describe_schema(self) -> str:
        laterals, longitudinals = self._get_available_actions()
        lateral_lines = "\n".join(f"  - {a.value}: {self._action_meaning(a)}" for a in laterals)
        longitudinal_lines = "\n".join(f"  - {a.value}" for a in longitudinals)
        return (
            "First, carefully observe the environment.\n"
            "Then, reason through your decision step by step and present it in natural language.\n"
            f"Finally, return the top {self.k} advisable longitudinal–lateral action pairs, ranked from best to worst.\n"
            "Feasible longitudinal actions:\n"
            f"{longitudinal_lines}\n"
            "Feasible lateral actions:\n"
            f"{lateral_lines}\n"
        )

    def _get_available_actions(self) -> Tuple[list, List[LongitudinalAction]]:
        _, longitudinal = super()._get_available_actions()
        return self.strip_network.available_actions(), longitudinal


class LaneDescriber(CommonRoadDescriber):
    """``CommonRoadDescriber`` for the lane map of converted Indian scenarios
    (Phase 7, baseline E0): the original description, except that
    motorcycles, which the original rejects, are described like the other
    vehicles (as "motorcycle <id>"). Everything else is inherited."""

    VEHICLE_TYPES = (ObstacleType.CAR, ObstacleType.BUS, ObstacleType.BICYCLE, ObstacleType.TRUCK,
                     ObstacleType.MOTORCYCLE)

    def _describe_obstacles(self) -> str:
        description = "Here is an overview of all relevant obstacles surrounding you:\n"
        initial_len = len(description)
        for obstacle in self._get_relevant_obstacles(self.config.perception_radius):
            if obstacle.obstacle_type not in self.VEHICLE_TYPES:
                continue  # pedestrians are skipped, as in the original
            if self.ego_vehicle and obstacle.obstacle_id == self.ego_vehicle.obstacle_id:
                continue
            try:
                text = self._describe_vehicle(obstacle)
            except IndexError:
                continue
            if text is not None:
                description += f"    - {obstacle.obstacle_type.value} {obstacle.obstacle_id}: {text}\n"
        if len(description) == initial_len:
            return "There are no obstacles surrounding you."
        return description
