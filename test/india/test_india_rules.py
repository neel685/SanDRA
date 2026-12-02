"""Tests of the Indian rules R_IN1-R_IN5, follower responsibility and rule
priority relaxation (Phase 5, C3/C4) on synthetic strip-map scenarios."""

import contextlib
import io

import numpy as np
import pytest
from commonroad.common.file_writer import CommonRoadFileWriter, OverwriteExistingFile
from commonroad.planning.planning_problem import PlanningProblemSet
from commonroad.scenario.obstacle import ObstacleType
from commonroad.scenario.scenario import Scenario, ScenarioID

from sandra.actions import LongitudinalAction as L
from sandra.actions import StripLateralAction as S
from sandra.config import SanDRAConfiguration
from sandra.india.iitd import _obstacle, _planning_problem
from sandra.india.pipeline import build_pipeline
from sandra.india.road import StraightRoad, StripLayout
from sandra.india.rules import GHOST_ID_OFFSET, clearance, is_ghost
from sandra.rules import INDIAN_RULE_INFO, INDIAN_RULES, IndianRule as R, InterstateRule, relaxation_order
from sandra.verifier import VerificationStatus

DT, STEPS = 0.2, 40
EGO = 1000


def _states(x, y, v):
    return {k: {"x": x + v * k * DT, "y": y, "heading": 0.0, "v": v, "a_lon": 0.0} for k in range(STEPS + 1)}


def _write(tmp_path, ego, others, width=8.0, length=300.0):
    """ego = (x, y, v); others = [(id, x, y, v, type, length, width)] at constant velocity."""
    scenario = Scenario(DT, scenario_id=ScenarioID(country_id="IND", map_name="SYN", map_id=1,
                                                   configuration_id=1, obstacle_behavior="T", prediction_id=1))
    scenario.add_objects(StripLayout(StraightRoad(width=width, length=length), int(width)).lanelet_network())
    info = {"length": 5.0, "width": 2.0}
    ego_states = _states(*ego)
    scenario.add_objects(_obstacle(EGO, ObstacleType.CAR, {"l": 5.0, "w": 2.0, **info}, ego_states))
    for obstacle_id, x, y, v, kind, l, w in others:
        scenario.add_objects(_obstacle(obstacle_id, kind, {"l": l, "w": w, "length": l, "width": w},
                                       _states(x, y, v)))
    problem = _planning_problem(ego_states[0], ego_states[25], STEPS)
    path = str(tmp_path / f"{scenario.scenario_id}.xml")
    CommonRoadFileWriter(scenario, PlanningProblemSet([problem]), author="test", affiliation="", source="synthetic",
                         tags=set()).write_to_file(path, OverwriteExistingFile.ALWAYS)
    return path


def _config(**kwargs):
    config = SanDRAConfiguration()
    config.use_strips, config.rule_set, config.use_rules_in_reach, config.h = True, "india", True, 8
    for key, value in kwargs.items():
        setattr(config, key, value)
    return config


def _verifier(path, config):
    with contextlib.redirect_stdout(io.StringIO()):
        _, verifier, net = build_pipeline(path, config)
    return verifier, net


def _safe(verifier, actions, rules):
    with contextlib.redirect_stdout(io.StringIO()):
        return verifier.verify(list(actions), rules=list(rules)) == VerificationStatus.SAFE


# ---------------------------------------------------------------------- #
def test_rule_table_and_relaxation_order():
    assert INDIAN_RULES == [R.RIN_1, R.RIN_2, R.RIN_3, R.RIN_4, R.RIN_5]
    assert [INDIAN_RULE_INFO[r]["priority"] for r in INDIAN_RULES] == ["safety"] * 3 + ["convenience"] * 2
    assert all(INDIAN_RULE_INFO[r]["verified"] == "UNVERIFIED" for r in INDIAN_RULES)
    # convenience first, then safety, each in reverse priority order
    assert relaxation_order(INDIAN_RULES) == [R.RIN_5, R.RIN_4, R.RIN_3, R.RIN_2, R.RIN_1]
    assert relaxation_order([R.RIN_1, R.RIN_4]) == [R.RIN_4, R.RIN_1]
    rg = [InterstateRule.RG_1, InterstateRule.RG_2, InterstateRule.RG_3]
    assert relaxation_order(rg) == rg[::-1]


def test_defaults_keep_the_original_rules():
    config = SanDRAConfiguration()
    assert config.rule_set == "interstate" and not config.rule_priority and not config.follower_responsible
    assert is_ghost(GHOST_ID_OFFSET + 1005) and not is_ghost(1005) and not is_ghost(900000)


def test_clearance_lookup():
    table = {"meta": {"speed_bins_lower_mps": [0.0, 3.0, 6.0]}, "overall": 0.2,
             "by_class": {"Car": {"d": [0.1, 0.2, 0.3]}}}
    assert clearance(table, "Car", 0.0) == 0.1 and clearance(table, "Car", 7.0) == 0.3
    assert clearance(table, "Bus", 7.0) == 0.2 and clearance(None, "Car", 7.0) == 0.0


def test_rin1_strip_aware_safe_distance(tmp_path):
    # leader 2 m ahead (bumper to bumper) at the same speed in the ego vehicle's strips; at equal
    # braking the safe gap is v * t_react = 4 m
    path = _write(tmp_path, (40.0, 3.5, 10.0), [(1001, 47.0, 3.5, 10.0, ObstacleType.CAR, 5.0, 2.0)])
    verifier, _ = _verifier(path, _config())
    assert verifier.india_rules.targets.leader == 1001
    assert _safe(verifier, [L.KEEP], [])
    assert not _safe(verifier, [L.KEEP], [R.RIN_1])
    # 10 m ahead the gap is enough
    path = _write(tmp_path, (40.0, 3.5, 10.0), [(1001, 55.0, 3.5, 10.0, ObstacleType.CAR, 5.0, 2.0)])
    verifier, _ = _verifier(path, _config())
    assert _safe(verifier, [L.KEEP], [R.RIN_1])
    # a vehicle ahead in other strips is not a leader
    path = _write(tmp_path, (40.0, 2.0, 10.0), [(1001, 49.0, 6.5, 10.0, ObstacleType.CAR, 5.0, 2.0)])
    verifier, _ = _verifier(path, _config())
    assert verifier.india_rules.targets.leader is None and verifier.india_rules.formula(R.RIN_1) == ""


def test_rin2_lateral_clearance(tmp_path):
    # bus beside with a 0.4 m gap; the calibrated clearance to buses at 10 m/s is larger
    path = _write(tmp_path, (40.0, 3.5, 10.0), [(1001, 40.0, 6.2, 10.0, ObstacleType.BUS, 12.0, 2.6)])
    verifier, _ = _verifier(path, _config())
    d = clearance(verifier.india_rules.clearance_table, "Bus", 10.0)
    assert d > 0.4
    assert _safe(verifier, [L.KEEP], [])
    assert not _safe(verifier, [L.KEEP], [R.RIN_2])
    # dropping the rule restores the footprints
    assert _safe(verifier, [L.KEEP], [])
    assert verifier.reach_config.scenario.obstacle_by_id(1001).obstacle_shape.width == pytest.approx(2.6)


def test_rin3_speed_limit(tmp_path):
    path = _write(tmp_path, (40.0, 3.5, 12.0), [])
    verifier, _ = _verifier(path, _config(india_speed_limit=12.1))
    assert _safe(verifier, [L.ACCELERATE], [])
    assert not _safe(verifier, [L.ACCELERATE], [R.RIN_3])
    assert _safe(verifier, [L.KEEP], [R.RIN_3])
    assert _safe(verifier, [L.ACCELERATE], [])  # limit removed again


def test_rin3_above_limit(tmp_path):
    # ego vehicle at 12 m/s, limit 11: only decelerating keeps R_IN3 (india_speed_decelerate)
    path = _write(tmp_path, (40.0, 3.5, 12.0), [])
    verifier, _ = _verifier(path, _config(india_speed_limit=11.0))
    assert _safe(verifier, [L.DECELERATE], [R.RIN_3])
    assert not _safe(verifier, [L.KEEP], [R.RIN_3])
    assert not _safe(verifier, [L.ACCELERATE], [R.RIN_3])
    assert _safe(verifier, [L.KEEP], [])
    verifier, _ = _verifier(path, _config(india_speed_limit=11.0, india_speed_decelerate=False))
    assert not _safe(verifier, [L.DECELERATE], [R.RIN_3])  # strict: violated at the initial time


def test_rin4_overtake_on_the_right(tmp_path):
    # slower car ahead to the right of the ego vehicle: passing it would be on its left
    path = _write(tmp_path, (40.0, 5.0, 10.0), [(1001, 50.0, 1.0, 4.0, ObstacleType.CAR, 5.0, 2.0)])
    verifier, _ = _verifier(path, _config())
    assert verifier.india_rules.targets.to_pass == [1001]
    assert _safe(verifier, [L.KEEP, S.KEEP_STRIPS], [])
    assert not _safe(verifier, [L.KEEP, S.KEEP_STRIPS], [R.RIN_4])
    assert _safe(verifier, [L.DECELERATE, S.KEEP_STRIPS], [R.RIN_4])  # stays behind it


def test_rin5_keep_left(tmp_path):
    # ego vehicle in strips 3-5 of 8 (right edge at 2.5 m): it must not enter strips 1-2
    path = _write(tmp_path, (40.0, 3.5, 8.0), [])
    verifier, net = _verifier(path, _config(max_shift_k=3))
    assert net.occupied == [3, 4, 5]
    assert verifier.india_rules.targets.right_strips == [1, 2]
    assert verifier.india_rules.formula(R.RIN_5) == "LTL G ((!InLanelet_1 & !InLanelet_2))"
    assert _safe(verifier, [L.KEEP, S.SHIFT_RIGHT_2], [])  # footprint within strips 1-3
    assert not _safe(verifier, [L.KEEP, S.SHIFT_RIGHT_2], [R.RIN_5])
    assert _safe(verifier, [L.KEEP, S.SHIFT_LEFT_1], [R.RIN_5])
    # in the left half the portion is the left half of the road
    path = _write(tmp_path, (40.0, 6.0, 8.0), [])
    verifier, _ = _verifier(path, _config())
    assert verifier.india_rules.targets.right_strips == [1, 2, 3, 4]


def test_rule_priority_drops_convenience_rules_first(tmp_path):
    path = _write(tmp_path, (40.0, 5.0, 10.0), [(1001, 50.0, 1.0, 4.0, ObstacleType.CAR, 5.0, 2.0)])
    verifier, _ = _verifier(path, _config(rule_priority=True))
    with contextlib.redirect_stdout(io.StringIO()):
        result = verifier.verify_with_priority([[L.KEEP, S.KEEP_STRIPS]])
    assert result["statuses"] == [VerificationStatus.SAFE]
    assert result["dropped"] == ["RIN_4", "RIN_5"]  # R_IN5 dropped first, then R_IN4
    assert [step.get("dropped_next") for step in result["log"]] == ["RIN_5", "RIN_4", None]
    # collision freedom is never dropped: a candidate that collides stays unsafe
    path = _write(tmp_path, (40.0, 3.5, 10.0), [(1001, 46.0, 3.5, 0.0, ObstacleType.CAR, 5.0, 2.0)])
    verifier, _ = _verifier(path, _config(rule_priority=True))
    with contextlib.redirect_stdout(io.StringIO()):
        result = verifier.verify_with_priority([[L.KEEP, S.KEEP_STRIPS]])
    assert result["statuses"] == [VerificationStatus.UNSAFE] and result["active"] == []


def test_follower_responsibility_with_per_type_spot(tmp_path):
    # a faster car 10 m behind in the ego vehicle's strips (no entry zone)
    path = _write(tmp_path, (100.0, 3.5, 8.0), [(1001, 85.0, 3.5, 15.0, ObstacleType.CAR, 5.0, 2.0)])
    base = dict(use_sonia=True, spot_per_type=True, spot_entry_zone=0.0, use_rules_in_reach=False)
    verifier, _ = _verifier(path, _config(**base))
    assert not _safe(verifier, [L.KEEP, S.KEEP_STRIPS], [])
    verifier, _ = _verifier(path, _config(follower_responsible=True, **base))
    assert verifier.india_rules.targets.followers == [1001]
    assert _safe(verifier, [L.KEEP, S.KEEP_STRIPS], [])
    assert verifier.india_rules.followers_clipped[1001] > 0


def test_rule_ghosts_under_per_type_spot(tmp_path):
    path = _write(tmp_path, (40.0, 3.5, 10.0), [(1001, 47.0, 3.5, 10.0, ObstacleType.CAR, 5.0, 2.0)])
    verifier, _ = _verifier(path, _config(use_sonia=True, spot_per_type=True, spot_entry_zone=0.0))
    ghost = GHOST_ID_OFFSET + 1001
    assert verifier.india_rules.ghosts == {1001: ghost}
    assert f"IndSafeDistance_V{ghost}" in verifier.india_rules.formula(R.RIN_1)
    assert not _safe(verifier, [L.KEEP], [R.RIN_1])
    # the ghost is not predicted by SPOT
    assert verifier.reach_config.scenario.obstacle_by_id(ghost).prediction.__class__.__name__ == \
        "TrajectoryPrediction"
    np.testing.assert_allclose(verifier.reach_config.scenario.obstacle_by_id(ghost).initial_state.position,
                               [47.0, 3.5])


def test_clipped_slivers_dropped():
    from shapely.geometry import GeometryCollection, LineString, box

    from sandra.india.rules import _to_commonroad
    # a difference leaving a 1e-6 m wide strip next to the remaining part
    left = box(0, 0, 4, 2).difference(box(1e-6, -1, 3, 3))
    shape = _to_commonroad(left)
    assert shape.shapely_object.bounds[0] >= 3 - 1e-9  # only the 1 m wide part is left
    # polygons inside a geometry collection are kept
    mixed = GeometryCollection([box(0, 0, 1, 1), LineString([(2, 2), (3, 3)])])
    assert _to_commonroad(mixed).shapely_object.area == 1
    assert _to_commonroad(box(0, 0, 5, 1e-4)) is None
