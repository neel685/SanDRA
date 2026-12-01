"""
Per-type set-based prediction for the verifier (Phase 3, C2).

Used by ``ReachVerifier.verify_sonia`` when ``spot_per_type`` is on:

* ``obstacle_classes``: class code of every obstacle, from the scenario's
  ``.meta.json`` side table (written by ``tools/convert_iitd.py``; this is
  how autos, which are CommonRoad cars, are recognised) or else from the
  CommonRoad obstacle type.
* ``relevant_obstacles``: obstacles whose reachable region can intersect the
  ego vehicle's within the horizon. Both are bounded by discs around the
  current positions (radius: the largest distance reachable with the speed
  and acceleration limits, plus the half diagonal); obstacles whose discs do
  not meet are not passed to SPOT.
* ``entry_phantoms``: vehicles that appear after t = 0 are unknown at
  decision time. The first ``entry_zone`` metres of every entry lanelet
  (lanelets without predecessor) are treated as unobserved: one phantom per
  lanelet covers that zone with speed in [0, v_max], using the largest
  calibrated limits of any class. Vehicles that first appear inside a zone
  are replaced by the phantoms; vehicles that first appear elsewhere (late
  tracking, ramps) keep their recorded trajectory, a known limitation.
"""

import json
import os
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import numpy as np
from commonroad.common.util import Interval
from commonroad.geometry.shape import Rectangle
from commonroad.scenario.obstacle import DynamicObstacle, ObstacleType
from commonroad.scenario.scenario import Scenario
from commonroad.scenario.state import InitialState

# class codes for obstacles without a side table (other datasets, highway-env)
TYPE_TO_CODE = {
    ObstacleType.CAR: "Car",
    ObstacleType.MOTORCYCLE: "M2W",
    ObstacleType.BUS: "Bus",
    ObstacleType.TRUCK: "HCV",
    ObstacleType.BICYCLE: "Bicycle",
    ObstacleType.PEDESTRIAN: "Pedestrian",
    ObstacleType.PRIORITY_VEHICLE: "Car",
}
PHANTOM_CODE = "Phantom"
PHANTOM_ID_START = 900000


def load_meta(scenario_path: str) -> Optional[dict]:
    path = os.path.splitext(scenario_path)[0] + ".meta.json"
    if not os.path.exists(path):
        return None
    with open(path) as handle:
        return json.load(handle)


def obstacle_classes(scenario: Scenario, meta: Optional[dict]) -> Dict[int, str]:
    table = (meta or {}).get("obstacle_classes", {})
    classes = {}
    for obstacle in scenario.dynamic_obstacles:
        code = table.get(str(obstacle.obstacle_id)) or TYPE_TO_CODE.get(obstacle.obstacle_type)
        if code is not None:
            classes[obstacle.obstacle_id] = code
    return classes


def phantom_limits(limits: dict, level: str) -> dict:
    """Element-wise most permissive limits over the calibrated vehicle classes."""
    out = {}
    for entry in limits["classes"].values():
        if not entry.get("calibrated") or entry.get("spot_class") in (None, "Pedestrian"):
            continue
        spot = entry["spot"][level]
        for key, value in spot.items():
            if value is None:
                continue
            out[key] = min(out.get(key, value), value) if key == "a_min_long" else max(out.get(key, value), value)
    return out


def reach_radius(v: float, a_max: float, v_max: float, horizon: float) -> float:
    """Upper bound on the distance travelled within ``horizon``."""
    return min(v * horizon + 0.5 * a_max * horizon ** 2, max(v, v_max) * horizon)


def _half_diagonal(shape) -> float:
    return 0.5 * float(np.hypot(shape.length, shape.width)) if isinstance(shape, Rectangle) else 1.0


def relevant_obstacles(
    obstacles: List[DynamicObstacle],
    ego_state,
    ego_shape: Tuple[float, float],
    ego_a_max: float,
    class_limits: Dict[int, dict],
    horizon: float,
    margin: float = 1.0,
) -> Tuple[List[DynamicObstacle], List[DynamicObstacle]]:
    """Split obstacles into those that can reach the ego vehicle's region and the rest."""
    ego_pos = np.asarray(ego_state.position, dtype=float)
    ego_v = float(getattr(ego_state, "velocity", 0.0) or 0.0)
    ego_radius = ego_v * horizon + 0.5 * ego_a_max * horizon ** 2 + 0.5 * float(np.hypot(*ego_shape))
    relevant, filtered = [], []
    for obstacle in obstacles:
        state = obstacle.initial_state
        limits = class_limits.get(obstacle.obstacle_id, {"v_max": 30.0, "a_max": 12.0})
        v = state.velocity.end if hasattr(state.velocity, "end") else float(state.velocity)
        radius = reach_radius(v, limits["a_max"], limits["v_max"], horizon) + _half_diagonal(obstacle.obstacle_shape)
        distance = float(np.linalg.norm(np.asarray(state.position, dtype=float) - ego_pos))
        (relevant if distance <= ego_radius + radius + margin else filtered).append(obstacle)
    return relevant, filtered


@dataclass
class EntryZone:
    lanelet_id: int
    start: np.ndarray  # centre of the lanelet start
    orientation: float
    width: float
    length: float


def entry_zones(scenario: Scenario, entry_zone: float, ego_state, ego_length: float) -> List[EntryZone]:
    """Unobserved zone at the start of every lanelet without predecessor, ending before the ego vehicle."""
    zones = []
    ego_pos = np.asarray(ego_state.position, dtype=float)
    for lanelet in scenario.lanelet_network.lanelets:
        if lanelet.predecessor:
            continue
        start = lanelet.center_vertices[0]
        direction = lanelet.center_vertices[1] - start
        orientation = float(np.arctan2(direction[1], direction[0]))
        unit = direction / np.linalg.norm(direction)
        # keep the zone behind the ego vehicle's rear (it is observed there)
        ego_rear = float(np.dot(ego_pos - start, unit)) - ego_length / 2
        length = min(entry_zone, ego_rear - 0.5) if ego_rear > 0 else entry_zone
        if length <= 0.5:
            continue
        width = float(np.linalg.norm(lanelet.left_vertices[0] - lanelet.right_vertices[0]))
        zones.append(EntryZone(lanelet.lanelet_id, start, orientation, width, length))
    return zones


def make_phantoms(zones: List[EntryZone], v_max: float, uncertain: bool) -> List[DynamicObstacle]:
    """One phantom per zone; ``uncertain`` gives SPOT the speed interval [0, v_max]."""
    phantoms = []
    for i, zone in enumerate(zones):
        unit = np.array([np.cos(zone.orientation), np.sin(zone.orientation)])
        center = zone.start + unit * zone.length / 2
        velocity = Interval(0.0, float(v_max)) if uncertain else float(v_max) / 2
        state = InitialState(time_step=0, position=center, orientation=zone.orientation, velocity=velocity,
                             acceleration=0.0, yaw_rate=0.0, slip_angle=0.0)
        shape = Rectangle(length=zone.length, width=zone.width)
        phantoms.append(DynamicObstacle(PHANTOM_ID_START + i, ObstacleType.CAR, shape, state))
    return phantoms


def in_zone(position: np.ndarray, zone: EntryZone) -> bool:
    unit = np.array([np.cos(zone.orientation), np.sin(zone.orientation)])
    offset = np.asarray(position, dtype=float) - zone.start
    along = float(np.dot(offset, unit))
    across = float(np.dot(offset, np.array([-unit[1], unit[0]])))
    return -1.0 <= along <= zone.length + 1.0 and abs(across) <= zone.width / 2 + 1e-6
