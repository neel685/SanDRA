"""Tests of the reactive SUMO traffic (Level 3). Skipped without requirements/sumo-optional.txt."""

import json
import os
import shutil
import sys

import numpy as np
import pytest
from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.scenario.obstacle import ObstacleType

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
pytest.importorskip("traci")
if shutil.which("sumo") is None:
    pytest.skip("sumo is not installed", allow_module_level=True)

from test_india_rules import DT, _write  # noqa: E402

from sandra.config import PROJECT_ROOT  # noqa: E402
from sandra.india.sumo_traffic import SumoTraffic  # noqa: E402

with open(os.path.join(PROJECT_ROOT, "data", "calibration", "limits.json")) as handle:
    LIMITS = json.load(handle)
FOLLOWER = [(1001, 40.0, 3.5, 10.0, ObstacleType.CAR, 5.0, 2.0)]
OTHERS = FOLLOWER + [(1002, 80.0, 6.0, 8.0, ObstacleType.MOTORCYCLE, 2.0, 0.8),
                     (1003, 90.0, 1.5, 9.0, ObstacleType.BUS, 12.0, 2.6)]


def _scenario(tmp_path, others):
    """Ego vehicle at (60, 3.5) with 10 m/s; others as in test_india_rules._write."""
    path = _write(tmp_path, (60.0, 3.5, 10.0), others)
    scenario, problems = CommonRoadFileReader(path).open()
    problem = next(iter(problems.planning_problem_dict.values()))
    from sandra.utility.general import extract_ego_vehicle

    return scenario, extract_ego_vehicle(scenario, problem).obstacle_id


def _ego(x, v, y=3.5):
    return {"position": np.array([x, y]), "orientation": 0.0, "velocity": v}


def test_road_users_start_at_their_recorded_states(tmp_path):
    scenario, ego_id = _scenario(tmp_path, OTHERS)
    with SumoTraffic(scenario, {}, LIMITS, str(tmp_path / "sumo"), ego_id) as traffic:
        assert set(traffic.states) == {o.obstacle_id for o in scenario.dynamic_obstacles} - {ego_id}
        for oid, x in traffic.states.items():
            recorded = scenario.obstacle_by_id(oid).initial_state
            assert traffic.frame.to_world((x.s, x.d)) == pytest.approx(recorded.position, abs=0.01)
            assert x.v_lon == pytest.approx(recorded.velocity, abs=0.01)


def _follow(tmp_path, ego_brakes):
    """A car 15 m behind the ego vehicle; returns the smallest gap over 6 s and the follower's final speed."""
    scenario, ego_id = _scenario(tmp_path, FOLLOWER)
    follower = next(o.obstacle_id for o in scenario.dynamic_obstacles if o.obstacle_id != ego_id)
    length = scenario.obstacle_by_id(ego_id).obstacle_shape.length
    with SumoTraffic(scenario, {}, LIMITS, str(tmp_path / "sumo"), ego_id) as traffic:
        ego, gaps = _ego(60.0, 10.0), []
        for _ in range(30):
            v = max(ego["velocity"] - 3.0 * DT, 0.0) if ego_brakes else ego["velocity"]
            after = _ego(ego["position"][0] + (ego["velocity"] + v) / 2 * DT, v)
            traffic.step(ego, after)
            ego = after
            x = traffic.states[follower]
            s, d = traffic.frame.to_road(ego["position"])
            half = (length + traffic.shapes[str(follower)].length) / 2
            beside = abs(x.d - d) >= (2.0 + traffic.shapes[str(follower)].width) / 2
            gaps.append(np.inf if beside else s - x.s - half)
        return min(gaps), x.v_lon


def test_follower_reacts_to_the_braking_ego_vehicle(tmp_path):
    gap, _ = _follow(tmp_path, ego_brakes=True)
    assert gap > 0.0  # the replay would drive 60 m on, through the ego vehicle


def test_follower_keeps_driving_behind_a_moving_ego_vehicle(tmp_path):
    gap, v = _follow(tmp_path, ego_brakes=False)
    assert gap > 0.0
    assert v == pytest.approx(10.0, abs=1.5)


def test_snapshot_and_removal(tmp_path):
    scenario, ego_id = _scenario(tmp_path, OTHERS)
    with SumoTraffic(scenario, {}, LIMITS, str(tmp_path / "sumo"), ego_id) as traffic:
        traffic.step(_ego(60.0, 10.0), _ego(62.0, 10.0))
        snapshot = traffic.snapshot(scenario, 1)
        assert ego_id not in {o.obstacle_id for o in snapshot.dynamic_obstacles}
        oid, x = next(iter(traffic.states.items()))
        obstacle = snapshot.obstacle_by_id(oid)
        assert obstacle.initial_state.time_step == 1
        assert obstacle.initial_state.position == pytest.approx(traffic.frame.to_world((x.s, x.d)))
        ahead = obstacle.state_at_time(6).position - obstacle.initial_state.position
        assert np.linalg.norm(ahead) == pytest.approx(5 * DT * np.hypot(x.v_lon, x.v_lat))
        traffic.remove(oid)
        traffic.step(_ego(62.0, 10.0), _ego(64.0, 10.0))
        assert oid not in traffic.states


def test_limit_violations(tmp_path):
    scenario, ego_id = _scenario(tmp_path, OTHERS)
    with SumoTraffic(scenario, {}, LIMITS, str(tmp_path / "sumo"), ego_id) as traffic:
        oid, x = next(iter(traffic.states.items()))
        assert traffic.limit_violations() == {}
        x.a_lon = LIMITS["classes"]["Car"]["spot"]["99"]["a_min_long"] - 1.0
        assert "brake" in traffic.limit_violations()[oid]
        x.a_lon, x.v_lon = 0.0, 50.0
        assert traffic.limit_violations()[oid] == "v"
