"""Tests of per-type set-based prediction in the verifier (Phase 3, C2)."""

import json
import os
import sys

import numpy as np
import pytest
from commonroad.common.file_writer import CommonRoadFileWriter, OverwriteExistingFile
from commonroad.geometry.shape import Rectangle
from commonroad.prediction.prediction import SetBasedPrediction
from commonroad.scenario.obstacle import DynamicObstacle, ObstacleType
from commonroad.scenario.scenario import Scenario
from commonroad.scenario.state import InitialState

from sandra.config import PROJECT_ROOT, SanDRAConfiguration
from sandra.india import set_based
from sandra.india.iitd import CarriagewayData, ClassMap, read_csv
from sandra.india.road import StraightRoad, StripLayout

HERE = os.path.dirname(os.path.abspath(__file__))
LIMITS = {"classes": {
    "Car": {"calibrated": True, "spot_class": "PassengerCar",
            "spot": {"99": {"v_max": 16.0, "a_max": 2.5, "a_max_long": 2.1, "a_min_long": -3.1}}},
    "HCV": {"calibrated": True, "spot_class": "Truck",
            "spot": {"99": {"v_max": 15.0, "a_max": 5.6, "a_max_long": 5.1, "a_min_long": -6.3}}},
    "Bicycle": {"calibrated": False, "spot_class": "Bicycle",
                "spot": {"99": {"v_max": 30.0, "a_max": 12.0, "a_max_long": 12.0, "a_min_long": -12.0}}},
    "Pedestrian": {"calibrated": False, "spot_class": "Pedestrian", "spot": {"99": {"v_max": 3.6, "a_max": 1.0}}},
}}


def _obstacle(obstacle_id, x, y, v, obstacle_type=ObstacleType.CAR, time_step=0):
    state = InitialState(time_step=time_step, position=np.array([x, y]), orientation=0.0, velocity=v,
                         acceleration=0.0, yaw_rate=0.0, slip_angle=0.0)
    return DynamicObstacle(obstacle_id, obstacle_type, Rectangle(5.0, 2.0), state)


def test_phantom_limits_are_the_most_permissive_calibrated_ones():
    limits = set_based.phantom_limits(LIMITS, "99")
    # uncalibrated classes (bicycle defaults) and pedestrians are left out
    assert limits == {"v_max": 16.0, "a_max": 5.6, "a_max_long": 5.1, "a_min_long": -6.3}


def test_reach_radius_is_bounded_by_speed_limit():
    assert set_based.reach_radius(10.0, 2.0, 16.0, 2.0) == pytest.approx(24.0)
    assert set_based.reach_radius(15.0, 5.0, 16.0, 2.0) == pytest.approx(32.0)  # capped at v_max * T


def test_relevance_filter_keeps_reachable_obstacles_only():
    ego = _obstacle(0, 50.0, 2.0, 10.0).initial_state
    near, far_ahead, far_behind = _obstacle(1, 70.0, 6.0, 8.0), _obstacle(2, 140.0, 2.0, 10.0), _obstacle(3, 0.0, 2.0, 5.0)
    limits = {i: {"v_max": 16.0, "a_max": 2.5} for i in (1, 2, 3)}
    relevant, filtered = set_based.relevant_obstacles([near, far_ahead, far_behind], ego, (5.0, 2.0), 6.0,
                                                      limits, horizon=1.8)
    assert [o.obstacle_id for o in relevant] == [1]
    assert {o.obstacle_id for o in filtered} == {2, 3}
    # the bound is conservative: an obstacle just inside the summed radii is kept
    ego_radius = 10 * 1.8 + 0.5 * 6 * 1.8 ** 2 + 0.5 * np.hypot(5, 2)
    obstacle_radius = set_based.reach_radius(10.0, 2.5, 16.0, 1.8) + 0.5 * np.hypot(5, 2)
    edge = _obstacle(4, 50.0 + ego_radius + obstacle_radius + 0.9, 2.0, 10.0)
    relevant, _ = set_based.relevant_obstacles([edge], ego, (5.0, 2.0), 6.0, {4: limits[1]}, horizon=1.8)
    assert len(relevant) == 1


def test_entry_zones_and_phantoms():
    scenario = Scenario(0.2)
    road = StraightRoad(width=6.0, length=100.0)
    scenario.add_objects(StripLayout(road, 3).lanelet_network())
    ego = _obstacle(0, 50.0, 3.0, 10.0).initial_state
    zones = set_based.entry_zones(scenario, 15.0, ego, 5.0)
    assert len(zones) == 3 and all(z.length == 15.0 and z.width == pytest.approx(2.0) for z in zones)
    # an ego vehicle near the road start shortens the zones (its surroundings are observed)
    close = set_based.entry_zones(scenario, 15.0, _obstacle(0, 10.0, 3.0, 10.0).initial_state, 5.0)
    assert all(z.length == pytest.approx(7.0) for z in close)
    phantoms = set_based.make_phantoms(zones, 16.0, uncertain=True)
    assert [p.obstacle_id for p in phantoms] == [900000, 900001, 900002]
    assert phantoms[0].initial_state.velocity.start == 0.0 and phantoms[0].initial_state.velocity.end == 16.0
    assert phantoms[0].obstacle_shape.length == 15.0
    assert np.allclose(phantoms[1].initial_state.position, [7.5, 3.0])
    assert set_based.in_zone(np.array([4.0, 1.0]), zones[0])
    assert not set_based.in_zone(np.array([4.0, 3.0]), zones[0])  # neighbouring strip
    assert not set_based.in_zone(np.array([30.0, 1.0]), zones[0])


def test_obstacle_classes_from_side_table_or_type():
    scenario = Scenario(0.2)
    scenario.add_objects([_obstacle(1001, 10, 2, 5), _obstacle(1002, 20, 2, 5, ObstacleType.MOTORCYCLE),
                          _obstacle(1003, 30, 2, 5, ObstacleType.TRUCK)])
    assert set_based.obstacle_classes(scenario, None) == {1001: "Car", 1002: "M2W", 1003: "HCV"}
    meta = {"obstacle_classes": {"1001": "M3W"}}  # an auto, stored as a CommonRoad car
    assert set_based.obstacle_classes(scenario, meta)[1001] == "M3W"


# --------------------------------------------------------------------------- #
@pytest.fixture(scope="module")
def scenario_path(tmp_path_factory):
    class_map = ClassMap.load(os.path.join(PROJECT_ROOT, "data", "calibration", "class_map.yaml"))
    data = CarriagewayData.from_dataframe(read_csv(os.path.join(HERE, "fixtures", "iitd_synthetic.csv")),
                                          "SYN", 1, -1, (0.0, 15.0), class_map)
    ego = int(data.pieces.index[data.pieces["track_id"] == 1][0])
    sc, problems, meta = data.scenario(1.0, ego, class_map)
    path = str(tmp_path_factory.mktemp("per_type") / (meta["scenario_id"] + ".xml"))
    CommonRoadFileWriter(sc, problems, author="test", affiliation="", source="synthetic",
                         tags=set()).write_to_file(path, OverwriteExistingFile.ALWAYS)
    with open(path[:-4] + ".meta.json", "w") as handle:
        json.dump(meta, handle)
    return path


def _verifier(path, **options):
    sys.path.insert(0, os.path.join(PROJECT_ROOT, "tools"))
    from golden_output import build_pipeline

    config = SanDRAConfiguration()
    config.use_sonia, config.h = True, 8
    for key, value in options.items():
        setattr(config, key, value)
    return build_pipeline(path, config)[1]


def test_defaults_keep_original_set_based_path():
    config = SanDRAConfiguration()
    assert config.spot_per_type is False  # original verify_sonia
    assert config.limits_file == "data/calibration/limits.json"


def test_verifier_uses_per_type_spot(scenario_path):
    from sandra.actions import LateralAction, LongitudinalAction
    from sandra.verifier import VerificationStatus

    verifier = _verifier(scenario_path, spot_per_type=True)
    status = verifier.verify([LongitudinalAction.KEEP, LateralAction.FOLLOW_LANE])
    assert isinstance(status, VerificationStatus)
    log = verifier.spot_log
    assert log["present"] == 2 and log["relevant"] + log["filtered"] == log["present"] + log["phantoms"]
    assert log["phantoms"] > 0  # one per strip, zones end before the ego vehicle
    predicted = [o for o in verifier.reach_config.scenario.dynamic_obstacles
                 if isinstance(o.prediction, SetBasedPrediction)]
    assert len(predicted) == log["relevant"]
    # computed once: a second action reuses the prediction
    verifier.verify([LongitudinalAction.DECELERATE, LateralAction.FOLLOW_LANE])
    assert verifier.spot_log is log


def test_per_type_occupancy_is_smaller_than_default(scenario_path):
    from sandra.actions import LateralAction, LongitudinalAction

    areas = {}
    for per_type in (False, True):
        verifier = _verifier(scenario_path, spot_per_type=per_type, spot_entry_zone=0.0)
        verifier.verify([LongitudinalAction.KEEP, LateralAction.FOLLOW_LANE])
        total = 0.0
        for obstacle in verifier.reach_config.scenario.dynamic_obstacles:
            if isinstance(obstacle.prediction, SetBasedPrediction):
                occupancy = obstacle.occupancy_at_time(8)
                shapes = getattr(occupancy.shape, "shapes", [occupancy.shape])
                total += sum(s.shapely_object.area for s in shapes)
        areas[per_type] = total
    assert 0 < areas[True] < areas[False]
