"""
Formalisation of the Indian rules R_IN1-R_IN5 and of follower responsibility
(Phase 5, C3) for ``ReachVerifier`` with ``rule_set = "india"``.

Predicates are taken in the strip frame of ``EgoStripNetwork`` (on the lane
map the "strips" are the lanes):

* ``Ahead(o)``: o is in front of the ego vehicle and overlaps one of the
  ego vehicle's strips at the initial time (original R_G1 only looks at the
  ego vehicle's lanelet);
* ``Beside(o)``: reach-semantic's Beside_V (longitudinal overlap);
* ``Passing(o)``: o is slower than the ego vehicle (by ``PASS_MARGIN``),
  moving (14(2) allows passing a stationary vehicle on either side), ahead
  or beside, and Beside_V holds.

R_IN1  G(!IndBehind_V | IndLeftOf_V | IndRightOf_V | IndSafeDistance_V) for
       the leader: the safe distance (17(1): stop safely if it suddenly
       slows down or stops; the leader is assumed to brake at least as hard
       as the ego vehicle can, or harder if its class's calibrated braking
       limit is higher) is required while the
       ego vehicle is behind the leader and overlaps it laterally; it may
       pass beside it. The Ind* predicates are in sandra.india.predicates
       (reach-semantic's C++ Behind_V / SafeDistance_V are not usable here,
       see there).
R_IN2  Lateral clearance: while active, every road user's footprint is
       widened by d(v_ego, type) on both sides (``lateral_clearance`` in
       limits.json), so the collision check keeps that gap to vehicles
       beside the ego vehicle. Like original SanDRA's R_G2 this is a change of
       the reachability configuration, not an LTL formula.
R_IN3  v <= ``india_speed_limit`` through the ego vehicle's v_lon_max. An
       action that cannot keep the limit (a minimum acceleration that
       exceeds it within the horizon) is unsafe without a reachability run
       (``speed_infeasible``): reach-semantic aborts the process when the
       velocity bounds leave no state. An ego vehicle already above the
       limit at the initial time cannot keep v <= limit at all; with
       ``india_speed_decelerate`` (default) it keeps R_IN3 by decelerating
       (largest acceleration below 0, so the speed never rises and falls
       towards the limit; v_lon_max is then the initial speed), otherwise
       every action violates R_IN3.
R_IN4  G((!Beside_V(o) | IndRightOf_V(o)) & ...) over the vehicles to pass.
R_IN5  G((!InLanelet_j & ...) | Beside_V(o1) | ...): outside overtaking the
       ego vehicle does not enter the strips right of the left portion of
       the carriageway. The portion starts at ``india_left_portion`` of the
       road width from the left edge, or at the ego vehicle's right edge if
       that lies further right: an ego vehicle on the right may keep its
       position but must not move further right ("as far as possible to the
       left", 4(3)). InLanelet_j holds as soon as the footprint touches
       strip j, so the rule forbids the strips lying entirely right of the
       portion's start (``right_strips``).

Under set-based prediction (``spot_per_type``) the rule targets are "rule
ghosts", the target's constant-velocity prediction (as original SanDRA does
for R_G1 with SONIA), instead of its recorded future. A ghost lies inside
its obstacle's SPOT occupancy, so it adds nothing to the collision check.
All predicates used here read the semantic model's vehicle predictions;
the ghosts are added before the semantic model is built.

Follower responsibility (``follower_responsible``): a road user fully behind
the ego vehicle at the initial time is responsible for not hitting it
(17(1), 14(1)); its predicted occupancy is cut out of the band of the ego
vehicle's current strips. A strip or lane change into the follower's
possible positions remains unsafe.
"""

import copy
import json
import os
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np
from commonroad.geometry.shape import Circle, Polygon, Rectangle, ShapeGroup
from commonroad.prediction.prediction import Occupancy, SetBasedPrediction, TrajectoryPrediction
from commonroad.scenario.obstacle import DynamicObstacle, ObstacleType
from commonroad.scenario.state import CustomState
from commonroad.scenario.trajectory import Trajectory
from shapely.affinity import translate
from shapely.geometry import Polygon as ShapelyPolygon
from shapely.ops import unary_union

from sandra.rules import IndianRule

GHOST_ID_OFFSET = 700000  # rule ghosts: GHOST_ID_OFFSET + obstacle id (phantoms start at 900000)
PASS_MARGIN = 0.5  # [m/s] a vehicle to pass is at least this much slower than the ego vehicle
STANDSTILL = 0.5  # [m/s] below: stationary (may be passed on either side, 14(2))
PORTION_MARGIN = 0.05  # [m] the ego vehicle's own position never violates R_IN5
SLIVER = 1e-3  # [m] clipped parts thinner than 2 * SLIVER are dropped (the collision checker cannot buffer them)


def is_ghost(obstacle_id: int) -> bool:
    return GHOST_ID_OFFSET <= obstacle_id < GHOST_ID_OFFSET + 200000


def load_clearance(limits_file: str) -> Optional[dict]:
    if not os.path.exists(limits_file):
        return None
    with open(limits_file) as handle:
        return json.load(handle).get("lateral_clearance")


def clearance(table: Optional[dict], code: Optional[str], v: float) -> float:
    """d(v, type): calibrated clearance to a road user of class ``code`` at ego speed v."""
    if not table:
        return 0.0
    entry = table["by_class"].get(code)
    if entry is None:
        return float(table["overall"])
    bins = table["meta"]["speed_bins_lower_mps"]
    index = max(int(np.searchsorted(bins, v, side="right")) - 1, 0)
    return float(entry["d"][index])


# ---------------------------------------------------------------------- #
# geometry
def _shapely(shape):
    if isinstance(shape, ShapeGroup):
        return unary_union([_shapely(s) for s in shape.shapes])
    return shape.shapely_object


def _to_commonroad(geometry):
    """Polygons of a shapely geometry -> commonroad Polygon / ShapeGroup; None
    if empty. Slivers and spikes left by a difference (thinner than
    2 * SLIVER) are removed: reach-semantic's collision checker fails to buffer them."""
    if geometry.is_empty:
        return None

    def polygons(g):
        return [p for h in getattr(g, "geoms", [g]) for p in getattr(h, "geoms", [h]) if isinstance(p, ShapelyPolygon)]

    # opening (shrink, grow; mitre joins keep the corners): removes slivers and spikes
    parts = [q for p in polygons(geometry)
             for q in polygons(p.buffer(-SLIVER, join_style=2).buffer(SLIVER, join_style=2)) if not q.is_empty]
    if not parts:
        return None
    shapes = [Polygon(np.asarray(p.exterior.coords)[:-1]) for p in parts]
    return shapes[0] if len(shapes) == 1 else ShapeGroup(shapes)


def initial_footprint(obstacle) -> np.ndarray:
    """Vertices of the obstacle's footprint at its initial state."""
    state = obstacle.initial_state
    placed = obstacle.obstacle_shape.rotate_translate_local(np.asarray(state.position), state.orientation)
    geometry = _shapely(placed)
    return np.asarray(geometry.exterior.coords)


def footprint_sd(clcs, vertices: np.ndarray) -> Optional[Tuple[float, float, float, float]]:
    """(s_min, s_max, d_min, d_max) of a footprint in the curvilinear frame."""
    sd = []
    for x, y in vertices:
        try:
            sd.append(clcs.convert_to_curvilinear_coords(x, y))
        except Exception:  # outside the projection domain
            pass
    if not sd:
        return None
    sd = np.asarray(sd)
    return sd[:, 0].min(), sd[:, 0].max(), sd[:, 1].min(), sd[:, 1].max()


def widen(shape, d: float, normal: np.ndarray):
    """Footprint widened by d on both sides along ``normal`` (unit vector to the left)."""
    if d <= 0:
        return shape
    if isinstance(shape, Rectangle):
        return Rectangle(shape.length, shape.width + 2 * d, shape.center, shape.orientation)
    if isinstance(shape, Circle):
        return Circle(shape.radius + d, shape.center)
    pieces = list(shape.shapes) if isinstance(shape, ShapeGroup) else [shape]
    widened = []
    for piece in pieces:
        g = _shapely(piece)
        hull = unary_union([translate(g, *(d * normal)), translate(g, *(-d * normal)), g]).convex_hull
        widened.append(Polygon(np.asarray(hull.exterior.coords)[:-1]))
    return widened[0] if len(widened) == 1 else ShapeGroup(widened)


def clip_prediction(obstacle, band, steps: int) -> int:
    """Replace the obstacle's prediction by its occupancy outside ``band``
    (a shapely geometry) for time steps 1..steps; returns the number of
    steps whose occupancy was cut."""
    occupancies, cut = [], 0
    for t in range(1, steps + 1):
        occupancy = obstacle.occupancy_at_time(t)
        if occupancy is None:
            continue
        geometry = _shapely(occupancy.shape)
        if geometry.intersects(band):
            cut += 1
            shape = _to_commonroad(geometry.difference(band))
            if shape is None:
                continue
        else:
            shape = occupancy.shape
        occupancies.append(Occupancy(t, shape))
    # entirely inside the band: nothing left to avoid after the initial time
    obstacle.prediction = SetBasedPrediction(occupancies[0].time_step, occupancies) if occupancies else None
    return cut


def make_ghost(obstacle, steps: int, dt: float) -> DynamicObstacle:
    """Constant-velocity copy of an obstacle, for the rule predicates."""
    state = obstacle.initial_state
    v = float(getattr(state, "velocity", 0.0) or 0.0)
    heading = np.array([np.cos(state.orientation), np.sin(state.orientation)])
    states = [CustomState(time_step=state.time_step + k,
                          position=np.asarray(state.position) + v * k * dt * heading,
                          velocity=v, orientation=state.orientation, acceleration=0.0)
              for k in range(1, steps + 1)]
    shape = copy.deepcopy(obstacle.obstacle_shape)
    prediction = TrajectoryPrediction(Trajectory(state.time_step + 1, states), shape)
    initial = copy.deepcopy(state)
    return DynamicObstacle(GHOST_ID_OFFSET + obstacle.obstacle_id, obstacle.obstacle_type, shape, initial,
                           prediction)


# ---------------------------------------------------------------------- #
@dataclass
class RuleTargets:
    """Obstacles the rules refer to, selected at the initial time."""

    leader: Optional[int] = None  # real obstacle id
    to_pass: List[int] = field(default_factory=list)  # real ids, nearest first
    followers: List[int] = field(default_factory=list)  # real ids fully behind the ego vehicle
    right_strips: List[int] = field(default_factory=list)  # lanelet ids right of the left portion
    band: List[int] = field(default_factory=list)  # lanelet ids of the ego vehicle's strips


def select_targets(frame, ego_state, ego_length: float, obstacles, config) -> RuleTargets:
    clcs = frame.lane.clcs
    s_ego, _ = clcs.convert_to_curvilinear_coords(*np.asarray(ego_state.position))
    ego_rear, ego_front = s_ego - ego_length / 2, s_ego + ego_length / 2
    v_ego = float(getattr(ego_state, "velocity", 0.0) or 0.0)
    first, last = frame.occupied_index
    band_lo, band_hi = frame.bounds[first], frame.bounds[last + 1]

    leaders, passing, followers = [], [], []
    for obstacle in obstacles:
        if obstacle.initial_state.time_step != ego_state.time_step:
            continue
        sd = footprint_sd(clcs, initial_footprint(obstacle))
        if sd is None:
            continue
        s_min, s_max, d_min, d_max = sd
        if s_max < ego_rear:
            followers.append(obstacle.obstacle_id)
            continue
        if obstacle.obstacle_type == ObstacleType.PEDESTRIAN:
            continue
        if s_min - ego_front > config.rule_target_range:
            continue
        overlaps_band = d_max > band_lo + 1e-3 and d_min < band_hi - 1e-3
        if s_min > ego_front and overlaps_band:
            leaders.append((s_min - ego_front, obstacle.obstacle_id))
        v = float(getattr(obstacle.initial_state, "velocity", 0.0) or 0.0)
        if STANDSTILL <= v < v_ego - PASS_MARGIN:
            passing.append((max(s_min - ego_front, 0.0), obstacle.obstacle_id))

    width = frame.bounds[-1] - frame.bounds[0]
    start = min(frame.bounds[0] + (1 - config.india_left_portion) * width, frame.ego_d[0] - PORTION_MARGIN)
    return RuleTargets(
        leader=min(leaders)[1] if leaders else None,
        to_pass=[i for _, i in sorted(passing)[:config.rule_max_targets]],
        followers=followers,
        right_strips=[sid for sid, left in zip(frame.strip_ids, frame.bounds[1:]) if left <= start + 1e-6],
        band=frame.occupied,
    )


class IndiaRuleContext:
    """Rule targets, ghosts and the configuration changes of R_IN2/R_IN3 for one verifier."""

    def __init__(self, targets: RuleTargets, ghosts: Dict[int, int], clearance_table: Optional[dict],
                 classes: Dict[int, str], normal: np.ndarray, v_ego: float, speed_limit: float,
                 speed_decelerate: bool = True):
        self.targets = targets
        self.ghosts = ghosts  # real id -> id used in the formulas
        self.clearance_table = clearance_table
        self.classes = classes
        self.normal = normal
        self.v_ego = v_ego
        self.speed_limit = speed_limit
        self.speed_decelerate = speed_decelerate
        self._originals = None  # obstacle id -> (shape, prediction) while R_IN2 widens them
        self._default_v_lon_max = None
        self._speed_active = False
        self.followers_clipped = None

    @classmethod
    def build(cls, scenario, ego_state, ego_length: float, frame, config, classes: Dict[int, str],
              limits_file: str, use_ghosts: bool, steps: int, ego_braking: float,
              reaction_time: float) -> "IndiaRuleContext":
        from sandra.india import predicates
        from sandra.india.spot_limits import class_limits, load_limits

        predicates.register()
        targets = select_targets(frame, ego_state, ego_length, scenario.dynamic_obstacles, config)
        ghosts = {}
        for obstacle_id in ([targets.leader] if targets.leader is not None else []) + targets.to_pass:
            if obstacle_id in ghosts:
                continue
            if use_ghosts:
                ghost = make_ghost(scenario.obstacle_by_id(obstacle_id), steps, scenario.dt)
                scenario.add_objects(ghost)
                ghosts[obstacle_id] = ghost.obstacle_id
            else:
                ghosts[obstacle_id] = obstacle_id
        if targets.leader is not None:  # R_IN1: the leader brakes at its class's calibrated limit
            limits = load_limits(limits_file)
            code = classes.get(targets.leader)
            calibrated = (class_limits(limits, code, config.spot_limit_level)["a_min_long"]
                          if code in limits["classes"] else ego_braking)
            braking = -max(abs(calibrated), abs(ego_braking))
            predicates.SAFE_DISTANCE_PARAMS[ghosts[targets.leader]] = (ego_braking, braking, reaction_time)
        s_ego, _ = frame.lane.clcs.convert_to_curvilinear_coords(*np.asarray(ego_state.position))
        tangent = frame.lane.clcs.tangent(s_ego) if hasattr(frame.lane.clcs, "tangent") else np.array([1.0, 0.0])
        tangent = np.asarray(tangent, dtype=float) / np.linalg.norm(tangent)
        normal = np.array([-tangent[1], tangent[0]])
        v_ego = float(getattr(ego_state, "velocity", 0.0) or 0.0)
        return cls(targets, ghosts, load_clearance(limits_file), classes, normal, v_ego, config.india_speed_limit,
                   config.india_speed_decelerate)

    # ------------------------------------------------------------------ #
    def formula(self, rule: IndianRule) -> str:
        t = self.targets
        if rule == IndianRule.RIN_1:
            if t.leader is None:
                return ""
            i = self.ghosts[t.leader]
            return f"LTL G (!IndBehind_V{i} | IndLeftOf_V{i} | IndRightOf_V{i} | IndSafeDistance_V{i})"
        if rule == IndianRule.RIN_4:
            if not t.to_pass:
                return ""
            terms = " & ".join(f"(!Beside_V{self.ghosts[o]} | IndRightOf_V{self.ghosts[o]})" for o in t.to_pass)
            return f"LTL G ({terms})"
        if rule == IndianRule.RIN_5:
            if not t.right_strips:
                return ""
            keep_left = " & ".join(f"!InLanelet_{lid}" for lid in t.right_strips)
            overtaking = "".join(f" | Beside_V{self.ghosts[o]}" for o in t.to_pass)
            return f"LTL G (({keep_left}){overtaking})"
        return ""  # R_IN2, R_IN3: configuration (apply)

    def apply(self, reach_config, rules) -> None:
        """Set the configuration of R_IN2 and R_IN3 for the active rules."""
        ego = reach_config.vehicle.ego
        if self._default_v_lon_max is None:
            self._default_v_lon_max = ego.v_lon_max
        self._speed_active = IndianRule.RIN_3 in rules
        ego.v_lon_max = (min(self._default_v_lon_max, self.speed_cap()) if self._speed_active
                         else self._default_v_lon_max)
        scenario = reach_config.scenario
        if IndianRule.RIN_2 in rules and self._originals is None:
            self._originals = {}
            for obstacle in scenario.dynamic_obstacles:
                if obstacle.obstacle_id >= 900000:  # phantoms: class unknown
                    continue
                real = obstacle.obstacle_id - GHOST_ID_OFFSET if is_ghost(obstacle.obstacle_id) \
                    else obstacle.obstacle_id
                d = clearance(self.clearance_table, self.classes.get(real), self.v_ego)
                if d <= 0:
                    continue
                self._originals[obstacle.obstacle_id] = (obstacle.obstacle_shape, obstacle.prediction)
                self._widen(obstacle, d)
        elif IndianRule.RIN_2 not in rules and self._originals is not None:
            for obstacle_id, (shape, prediction) in self._originals.items():
                obstacle = scenario.obstacle_by_id(obstacle_id)
                obstacle.obstacle_shape = shape
                obstacle.prediction = prediction
            self._originals = None

    def above_limit(self) -> bool:
        """The ego vehicle exceeds the speed limit at the initial time."""
        return self.v_ego > self.speed_limit

    def speed_cap(self) -> float:
        """v_lon_max under R_IN3: the limit, or the initial speed while decelerating from above it."""
        if self.above_limit() and self.speed_decelerate:
            return self.v_ego + 1e-3
        return self.speed_limit

    def speed_infeasible(self, reach_config, horizon: float) -> bool:
        """R_IN3 active and the action cannot keep it: no state keeps v <= limit
        over the horizon [s], or (above the limit at the initial time) the
        action does not decelerate."""
        if not self._speed_active:
            return False
        ego = reach_config.vehicle.ego
        if self.above_limit():
            return not (self.speed_decelerate and ego.a_lon_max < 0)
        return self.v_ego + max(ego.a_lon_min, 0.0) * horizon > self.speed_limit - 1e-3

    def _widen(self, obstacle, d: float) -> None:
        obstacle.obstacle_shape = widen(obstacle.obstacle_shape, d, self.normal)
        prediction = obstacle.prediction
        if isinstance(prediction, TrajectoryPrediction):
            obstacle.prediction = TrajectoryPrediction(prediction.trajectory,
                                                       widen(prediction.shape, d, self.normal))
        elif isinstance(prediction, SetBasedPrediction):
            obstacle.prediction = SetBasedPrediction(
                prediction.initial_time_step,
                [Occupancy(o.time_step, widen(o.shape, d, self.normal)) for o in prediction.occupancy_set])

    def clip_followers(self, scenario, lanelet_network, steps: int, phantom_ids=()) -> Dict[int, int]:
        """Follower responsibility: cut the followers' occupancy out of the ego vehicle's strip band."""
        band = unary_union([lanelet_network.find_lanelet_by_id(lid).polygon.shapely_object
                            for lid in self.targets.band])
        clipped = {}
        for obstacle_id in list(self.targets.followers) + list(phantom_ids):
            obstacle = scenario.obstacle_by_id(obstacle_id)
            if obstacle is not None and obstacle.prediction is not None:
                clipped[obstacle_id] = clip_prediction(obstacle, band, steps)
        self.followers_clipped = clipped
        return clipped
