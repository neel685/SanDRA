"""
Python predicates for the Indian rules (Phase 5, C3), registered with
reach-semantic at run time.

reach-semantic's C++ position predicates (Behind_V, InFrontOf_V, LeftOf_V,
RightOf_V, SafeDistance_V) read the obstacles from the scenario file and
convert them with a curvilinear frame whose longitudinal origin differs
from the reach nodes' frame by the extension of the reference path (15 m
for SanDRA's ego lane frame, eps2 = 5 m). Behind_V of a leader a few metres
ahead is then false. SafeDistance_V moreover takes the ego vehicle's
braking ability from the current a_lon_min, which SanDRA's longitudinal
actions restrict (-0.2 or +0.2 m/s² for keep / accelerate), so it demands
gaps of hundreds of metres.

The predicates here use the semantic model's vehicle predictions, which are
in the reach nodes' frame (as reach-semantic's Python Beside_V does), and
the vehicles' physical braking limits:

* ``IndBehind_V{i}``: ego reference point behind the rear of vehicle i,
  inflated by half the ego length;
* ``IndLeftOf_V{i}`` / ``IndRightOf_V{i}``: ego footprint entirely left /
  right of vehicle i;
* ``IndSafeDistance_V{i}``: the ego vehicle can stop behind vehicle i if i
  brakes at its limit: gap >= max(0, v²/(2|a_ego|) - v_i²/(2|a_i|) + v t_react),
  with v the node's largest speed (conservative).

reach-semantic looks predicates up through the package attribute
``commonroad_reach_semantic.data_structure.reach.predicates.from_proposition``
(C++ factory fallback and Python splitter); ``register`` wraps it.
"""

import re
from typing import Dict, List, Optional, Set, Tuple

from commonroad_reach_semantic.data_structure.reach import predicates as _predicates
from commonroad_reach_semantic.data_structure.reach.predicates.position.behind_obstacle_predicate import \
    BehindObstaclePredicate
from commonroad_reach_semantic.data_structure.reach.predicates.position.left_of_obstacle_predicate import \
    LeftOfObstaclePredicate
from commonroad_reach_semantic.data_structure.reach.predicates.position.right_of_obstacle_predicate import \
    RightOfObstaclePredicate
from commonroad_reach_semantic.data_structure.reach.predicates.predicate import Predicate

#: obstacle id -> (ego deceleration, obstacle deceleration, ego reaction time) for IndSafeDistance_V
SAFE_DISTANCE_PARAMS: Dict[int, Tuple[float, float, float]] = {}

_PATTERN = re.compile(r"Ind(Behind|LeftOf|RightOf|SafeDistance)_V(\d+)")


class IndBehindPredicate(BehindObstaclePredicate):
    def to_proposition(self) -> str:
        return f"IndBehind_V{self.obstacle_id}"


class IndLeftOfPredicate(LeftOfObstaclePredicate):
    def to_proposition(self) -> str:
        return f"IndLeftOf_V{self.obstacle_id}"


class IndRightOfPredicate(RightOfObstaclePredicate):
    def to_proposition(self) -> str:
        return f"IndRightOf_V{self.obstacle_id}"


def safe_gap(v_ego: float, v_other: float, a_ego: float, a_other: float, t_react: float) -> float:
    return max(0.0, v_ego ** 2 / (2 * abs(a_ego)) - v_other ** 2 / (2 * abs(a_other)) + v_ego * t_react)


class IndSafeDistancePredicate(Predicate):
    def __init__(self, obstacle_id: int, negated: bool):
        super().__init__(negated)
        self.obstacle_id = obstacle_id

    def to_proposition(self) -> str:
        return f"IndSafeDistance_V{self.obstacle_id}"

    def _bound(self, step, semantic_model, v_ego: float) -> Optional[float]:
        """Largest safe position of the ego reference point at speed v_ego."""
        vehicle = semantic_model.vehicle_model.find_vehicle_by_id(self.obstacle_id)
        if vehicle is None:
            raise RuntimeError(f"Vehicle {self.obstacle_id} not found")
        if not vehicle.has_ref_prediction(step):
            return None
        a_ego, a_other, t_react = SAFE_DISTANCE_PARAMS[self.obstacle_id]
        rear = vehicle.p_lon_min_ref(step, semantic_model.config.vehicle.ego.length / 2)
        return rear - safe_gap(max(v_ego, 0.0), max(vehicle.v_lon_ref(step), 0.0), a_ego, a_other, t_react)

    def _restrict_reach_node_mandatory(self, step: int, reach_node, semantic_model,
                                       _node_lanelet_ids: Optional[Set[int]] = None) -> List:
        bound = self._bound(step, semantic_model, reach_node.polygon_lon.v_max)
        if bound is not None:
            reach_node.intersect_in_position_domain(p_lon_max=bound)
        return [reach_node]

    def _restrict_reach_node_forbidden(self, step: int, reach_node, semantic_model,
                                       _node_lanelet_ids: Optional[Set[int]] = None) -> List:
        # over-approximation of the violating states (slowest speed of the node)
        bound = self._bound(step, semantic_model, reach_node.polygon_lon.v_min)
        if bound is not None:
            reach_node.intersect_in_position_domain(p_lon_min=bound)
        return [reach_node]


_CLASSES = {"Behind": IndBehindPredicate, "LeftOf": IndLeftOfPredicate, "RightOf": IndRightOfPredicate,
            "SafeDistance": IndSafeDistancePredicate}


def register() -> None:
    """Make reach-semantic resolve the Ind* propositions (idempotent)."""
    original = _predicates.from_proposition
    if getattr(original, "_sandra_india", False):
        return

    def from_proposition(proposition: str, negated: bool):
        if matched := _PATTERN.fullmatch(proposition):
            return _CLASSES[matched.group(1)](int(matched.group(2)), negated)
        return original(proposition, negated)

    from_proposition._sandra_india = True
    _predicates.from_proposition = from_proposition
