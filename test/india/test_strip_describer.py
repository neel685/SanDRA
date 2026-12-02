"""Tests of the strip describer and the Indian rule prompt (Phase 6, C5)."""

import contextlib
import io
import os
import sys

from commonroad.scenario.obstacle import ObstacleType

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_india_rules import _config, _write  # noqa: E402

from sandra.commonroad.describer import CommonRoadDescriber  # noqa: E402
from sandra.india.describer import StripDescriber  # noqa: E402
from sandra.india.pipeline import build_pipeline  # noqa: E402


def _describer(tmp_path, others, **kwargs):
    # ego car at y = 3.5 (strips 3-5 of 8), 10 m/s
    path = _write(tmp_path, (40.0, 3.5, 10.0), others)
    config = _config(describer_mode="strip", use_rules_in_prompt=True, **kwargs)
    with contextlib.redirect_stdout(io.StringIO()):
        describer, _, net = build_pipeline(path, config)
    return describer, net


def test_road_users_in_strip_and_type_terms(tmp_path):
    others = [(1001, 53.0, 7.0, 7.9, ObstacleType.MOTORCYCLE, 2.5, 1.0),  # two-wheeler, strips 7-8, ahead
              (1002, 30.0, 3.5, 11.0, ObstacleType.CAR, 5.0, 2.0),  # car behind in the ego strips
              (1003, 41.0, 1.0, 10.0, ObstacleType.BUS, 12.0, 2.0)]  # bus beside, strips 1-2
    describer, net = _describer(tmp_path, others)
    assert isinstance(describer, StripDescriber) and net.occupied == [3, 4, 5]
    text = describer.user_prompt()
    assert "You occupy strips 3–5" in text and "8 strips of 1.0 m" in text
    assert "Two-wheeler 1001: in strips 7–8, 2 strips to your left, 9.2 m ahead, closing at 2.1 m/s." in text
    assert "Car 1002: in strips 3–5, sharing strips 3–5 with you, 5.0 m behind, closing at 1.0 m/s." in text
    assert "The time-to-collision is 5.0 s." in text
    assert "Bus 1003: in strips 1–2, 1 strip to your right, beside you, at your speed." in text
    # the strip actions with their strips, and the Indian rules
    system = describer.system_prompt()
    assert "  - keep_strips: stay within your current strips 3–5" in system
    assert "  - shift_left_1: move 1 strip to the left, into strips 4–6" in system
    assert "1) Safe distance to the vehicle ahead" in text and "The speed limit is 13.9 m/s." in text
    assert "At your current speed keep at least: two-wheeler" in text


def test_road_users_not_yet_on_the_road_are_not_described(tmp_path):
    describer, _ = _describer(tmp_path, [(1001, 60.0, 7.0, 10.0, ObstacleType.CAR, 5.0, 2.0)])
    vehicle = describer.scenario.obstacle_by_id(1001)
    vehicle.initial_state.time_step = 3  # enters later
    assert describer._get_relevant_obstacles(100.0) == [describer.ego_vehicle]
    assert "There are no road users around you." in describer.user_prompt()


def test_lane_describer_unchanged_but_indian_rules(tmp_path):
    path = _write(tmp_path, (40.0, 3.5, 10.0), [])
    with contextlib.redirect_stdout(io.StringIO()):
        describer, _, _ = build_pipeline(path, _config(use_rules_in_prompt=True))
        interstate, _, _ = build_pipeline(path, _config(use_rules_in_prompt=True, rule_set="interstate"))
    assert type(describer) is CommonRoadDescriber
    assert "Motor Vehicles (Driving) Regulations, 2017" in describer.user_prompt()
    assert "Please adhere to the traffic regulations in Germany" in interstate.user_prompt()


def test_decider_parses_strip_actions():
    import types

    import pytest

    from sandra.actions import LateralAction, LongitudinalAction, StripLateralAction
    from sandra.config import SanDRAConfiguration
    from sandra.decider import Decider

    def parse(use_strips):
        config = SanDRAConfiguration()
        config.use_strips, config.k = use_strips, 2
        fake = types.SimpleNamespace(config=config)
        fake._lateral_action = lambda value: Decider._lateral_action(fake, value)
        response = {"best_combination": {"longitudinal_action": "keep", "lateral_action": "shift_left_1"},
                    "second_best_combination": {"longitudinal_action": "decelerate",
                                                "lateral_action": "follow_lane"}}
        return Decider._parse_action_ranking(fake, response)

    assert parse(True) == [(LongitudinalAction.KEEP, StripLateralAction.SHIFT_LEFT_1),
                           (LongitudinalAction.DECELERATE, LateralAction.FOLLOW_LANE)]
    with pytest.raises(ValueError):  # lane maps: only lane actions, as before
        parse(False)


def test_lane_describer_describes_motorcycles(tmp_path):
    from sandra.config import SanDRAConfiguration
    from sandra.india.describer import LaneDescriber
    from sandra.utility.general import extract_scenario_and_planning_problem

    # ahead in the ego vehicle's lanelet (the original describer covers its lane and the adjacent ones)
    path = _write(tmp_path, (40.0, 3.5, 10.0), [(1001, 60.0, 3.5, 8.0, ObstacleType.MOTORCYCLE, 2.5, 1.0)])
    scenario, problem = extract_scenario_and_planning_problem(path)
    config = SanDRAConfiguration()
    with contextlib.redirect_stdout(io.StringIO()):
        text = LaneDescriber(scenario, problem, 0, config, scenario_type="highway").user_prompt()
    assert "motorcycle 1001" in text
