"""
Trace monitor for the Indian rules R_IN1-R_IN5 (Phase 7, closed loop).

Robustness of each rule at one time step of an executed run, in the strip
frame (s along the road, d to the left), from the ego state and the other
road users' states at that step. Positive or zero: satisfied; None: the rule
has no target at this step (satisfied). The definitions follow the
verifier's formalisation (``sandra.india.rules``):

* R_IN1: gap to the leader (nearest road user ahead that overlaps the ego
  vehicle laterally, within ``rule_target_range``) minus the safe distance
  v_e t_r + v_e^2 / (2 |a_e|) - v_l^2 / (2 |a_l|);
* R_IN2: lateral gap to every road user beside the ego vehicle
  (longitudinal overlap) minus the calibrated clearance d(v_ego, type);
* R_IN3: speed limit minus speed;
* R_IN4: for every road user being passed (moving, slower by PASS_MARGIN,
  beside): its right edge minus the ego vehicle's left edge (> 0: passed on
  its right);
* R_IN5: the ego vehicle's right edge minus the start of the left portion
  (the portion start is moved right to the ego vehicle's right edge at the
  start of the run, as the verifier does at every decision), unless a road
  user is being passed.

The monitor is quantitative in the MTL sense: the robustness of G(phi) over
a run is the minimum over its steps.
"""

from typing import Dict, Optional

import numpy as np

from sandra.india.rules import PASS_MARGIN, PORTION_MARGIN, STANDSTILL, clearance, footprint_sd

RULES = ["RIN_1", "RIN_2", "RIN_3", "RIN_4", "RIN_5"]


def footprint(position, orientation, length, width) -> np.ndarray:
    c, s = np.cos(orientation), np.sin(orientation)
    half = np.array([[length / 2, width / 2], [length / 2, -width / 2], [-length / 2, -width / 2],
                     [-length / 2, width / 2]])
    return np.asarray(position) + half @ np.array([[c, s], [-s, c]])


class RuleMonitor:
    def __init__(self, clcs, bounds, config, clearance_table: Optional[dict], classes: Dict[int, str],
                 ego_d_min0: float, a_brake: float = 6.0, t_react: float = 0.4):
        self.clcs = clcs
        self.config = config
        self.table = clearance_table
        self.classes = classes
        self.a_brake = a_brake
        self.t_react = t_react
        width = bounds[-1] - bounds[0]
        self.portion_start = min(bounds[0] + (1 - config.india_left_portion) * width, ego_d_min0 - PORTION_MARGIN)

    def sd(self, vertices):
        return footprint_sd(self.clcs, vertices)

    def robustness(self, ego_vertices, v_ego: float, others) -> Dict[str, Optional[float]]:
        """others: iterable of (obstacle_id, vertices, velocity)."""
        ego = self.sd(ego_vertices)
        out = {rule: None for rule in RULES}
        out["RIN_3"] = self.config.india_speed_limit - v_ego
        if ego is None:
            return out
        s_min, s_max, d_min, d_max = ego
        leader, beside, passing = None, [], []
        for obstacle_id, vertices, v in others:
            sd = self.sd(vertices)
            if sd is None:
                continue
            o_s_min, o_s_max, o_d_min, o_d_max = sd
            lateral_overlap = o_d_max > d_min + 1e-3 and o_d_min < d_max - 1e-3
            longitudinal_overlap = o_s_max > s_min and o_s_min < s_max
            if o_s_min > s_max and lateral_overlap and o_s_min - s_max <= self.config.rule_target_range:
                if leader is None or o_s_min - s_max < leader[0]:
                    leader = (o_s_min - s_max, v)
            if longitudinal_overlap:
                gap = max(o_d_min - d_max, d_min - o_d_max)
                beside.append(gap - clearance(self.table, self.classes.get(obstacle_id), v_ego))
                if STANDSTILL <= v < v_ego - PASS_MARGIN:
                    passing.append(o_d_min - d_max)
        if leader is not None:
            gap, v_lead = leader
            safe = v_ego * self.t_react + v_ego ** 2 / (2 * self.a_brake) - v_lead ** 2 / (2 * self.a_brake)
            out["RIN_1"] = gap - max(safe, 0.0)
        if beside:
            out["RIN_2"] = min(beside)
        if passing:
            out["RIN_4"] = min(passing)
        else:
            out["RIN_5"] = d_min - self.portion_start
        return out
