"""Tests of the R_IN trace monitor and the closed-loop scenario cut (Phase 7)."""

import contextlib
import io
import os
import sys

import numpy as np
import pytest
from commonroad.scenario.obstacle import ObstacleType

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_india_rules import _config, _write  # noqa: E402

from sandra.config import SanDRAConfiguration  # noqa: E402
from sandra.india.monitor import RuleMonitor, footprint  # noqa: E402
from sandra.india.pipeline import build_pipeline  # noqa: E402
from sandra.india.rules import footprint_sd  # noqa: E402


def _monitor(tmp_path):
    path = _write(tmp_path, (40.0, 3.5, 10.0), [])
    with contextlib.redirect_stdout(io.StringIO()):
        _, _, net = build_pipeline(path, _config())
    return RuleMonitor(net.lane.clcs, net.bounds, SanDRAConfiguration(), None, {}, ego_d_min0=net.ego_d[0]), net


def _car(x, y, length=5.0, width=2.0):
    return footprint((x, y), 0.0, length, width)


def test_robustness_of_leader_clearance_and_speed(tmp_path):
    monitor, _ = _monitor(tmp_path)
    ego = _car(40.0, 3.5)
    others = [(1, _car(60.0, 3.5), 10.0),  # leader: gap 15 m, safe distance 10 * 0.4 = 4 m
              (2, _car(40.0, 6.5), 10.0)]  # beside, 1 m lateral gap (no clearance table)
    rob = monitor.robustness(ego, 10.0, others)
    assert rob["RIN_1"] == pytest.approx(11.0, abs=1e-6)
    assert rob["RIN_2"] == pytest.approx(1.0, abs=1e-6)
    assert rob["RIN_3"] == pytest.approx(50 / 3.6 - 10.0)
    assert rob["RIN_4"] is None  # nobody is passed


def test_robustness_of_passing_side_and_keep_left(tmp_path):
    monitor, net = _monitor(tmp_path)
    ego = _car(40.0, 3.5)
    d_ego = footprint_sd(net.lane.clcs, ego)[2:]
    # the ego vehicle starts at the right of the left portion and may keep its position
    rob = monitor.robustness(ego, 10.0, [])
    assert rob["RIN_5"] == pytest.approx(d_ego[0] - monitor.portion_start)
    assert rob["RIN_5"] >= 0
    # a slower vehicle beside: R_IN4 is positive when it is passed on its right, R_IN5 then does not apply
    for y in (6.5, 0.5):
        other = _car(40.0, y)
        d_other = footprint_sd(net.lane.clcs, other)[2:]
        rob = monitor.robustness(ego, 10.0, [(3, other, 5.0)])
        assert rob["RIN_5"] is None
        assert rob["RIN_4"] == pytest.approx(d_other[0] - d_ego[1])
        assert (rob["RIN_4"] > 0) == (d_other[0] > d_ego[1])
    # a stationary vehicle may be passed on either side
    assert monitor.robustness(ego, 10.0, [(3, _car(40.0, 0.5), 0.0)])["RIN_4"] is None


def test_cut_scenario_shifts_the_others_and_places_the_ego(tmp_path):
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "tools"))
    from closed_loop_eval import cut_scenario
    from sandra.utility.general import extract_ego_vehicle, extract_scenario_and_planning_problem

    path = _write(tmp_path, (40.0, 3.5, 10.0), [(1001, 60.0, 6.5, 8.0, ObstacleType.MOTORCYCLE, 2.5, 1.0)])
    scenario, problem = extract_scenario_and_planning_problem(path)
    ego_id = extract_ego_vehicle(scenario, problem).obstacle_id
    state = {"position": np.array([45.0, 3.0]), "orientation": 0.0, "velocity": 9.0, "acceleration": 0.0,
             "yaw_rate": 0.0}
    cut, cut_problem = cut_scenario(scenario, problem, ego_id, state, 3)
    other = cut.obstacle_by_id(1001)
    assert other.initial_state.time_step == 0
    np.testing.assert_allclose(other.initial_state.position,
                               scenario.obstacle_by_id(1001).state_at_time(3).position)
    np.testing.assert_allclose(cut_problem.initial_state.position, [45.0, 3.0])
    assert extract_ego_vehicle(cut, cut_problem).obstacle_id == ego_id
    assert cut_problem.goal.state_list[0].time_step.start == 0

