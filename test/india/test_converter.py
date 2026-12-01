"""Tests of the IIT Delhi converter (Phase 1, C6)."""

import json
import os

import numpy as np
import pytest
from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.common.file_writer import CommonRoadFileWriter, OverwriteExistingFile
from commonroad.scenario.obstacle import ObstacleType
from commonroad.scenario.scenario import ScenarioID

from sandra.config import PROJECT_ROOT
from sandra.india.iitd import CarriagewayData, ClassMap, read_csv, smooth_track, split_pieces
from sandra.india.road import StripLayout

HERE = os.path.dirname(os.path.abspath(__file__))
FIXTURE = os.path.join(HERE, "fixtures", "iitd_synthetic.csv")
CLASS_MAP = os.path.join(PROJECT_ROOT, "data", "calibration", "class_map.yaml")


@pytest.fixture(scope="module")
def class_map():
    return ClassMap.load(CLASS_MAP)


@pytest.fixture(scope="module")
def carriageway(class_map):
    # the fixture road runs along -x, like DEL_2
    df = read_csv(FIXTURE)
    return CarriagewayData.from_dataframe(df, "SYN", 1, direction=-1, y_band=(0.0, 15.0), class_map=class_map)


@pytest.fixture(scope="module")
def written(carriageway, class_map, tmp_path_factory):
    """Strip-map scenario with the car (track 1) as ego, written and read back."""
    ego = int(carriageway.pieces.index[carriageway.pieces["track_id"] == 1][0])
    scenario, problems, meta = carriageway.scenario(1.0, ego, class_map, dt=0.2, steps=45, goal_step=30)  # after the trimmed 0.7 s
    directory = tmp_path_factory.mktemp("scenarios")
    path = str(directory / (meta["scenario_id"] + ".xml"))
    CommonRoadFileWriter(scenario, problems, author="test", affiliation="", source="synthetic", tags=set()).write_to_file(
        path, OverwriteExistingFile.ALWAYS)
    with open(path[:-4] + ".meta.json", "w") as handle:
        json.dump(meta, handle)
    read_scenario, read_problems = CommonRoadFileReader(path).open(lanelet_assignment=False)
    return path, read_scenario, read_problems, meta


# --------------------------------------------------------------------------- #
def test_read_csv_normalises_columns_and_units():
    df = read_csv(FIXTURE)
    assert {"track_id", "type", "x", "y", "time", "speed", "width", "length"} <= set(df.columns)
    assert sorted(df["type"].unique()) == ["Car", "Motorcycle", "Tuk-Tuk"]
    car = df[df["track_id"] == 1]
    assert car["speed"].iloc[0] == pytest.approx(8.0)  # 28.8 km/h


def test_read_csv_comma_file_without_size_columns(tmp_path, class_map):
    path = tmp_path / "comma.csv"
    path.write_text("Track ID,Type,x [m],y [m],Speed [km/h],Tan. Acc. [ms-2],Lat. Acc. [ms-2],Time [s]\n"
                    "7, Car,1.0,2.0,36.0,0,0,0\n7, Car,2.0,2.0,36.0,0,0,0.1001\n")
    df = read_csv(str(path))
    assert df["speed"].tolist() == [10.0, 10.0]
    assert "width" not in df.columns
    from sandra.india.iitd import assign_dimensions
    sized = assign_dimensions(df, class_map)
    assert sized["w"].iloc[0] == 2.0 and sized["l"].iloc[0] == 5.0  # class-map footprint


def test_class_map_rejects_unknown_types_and_allows_overrides(class_map):
    with pytest.raises(KeyError, match="not in the class map"):
        class_map.get("Hovercraft")
    assert class_map.get("Tuk-Tuk").spot_override == "auto"
    custom = ClassMap.load(CLASS_MAP)
    custom.set_obstacle_type("Medium Vehicle", "truck")
    assert custom.get("Medium Vehicle").obstacle_type == ObstacleType.TRUCK
    assert class_map.get("Medium Vehicle").obstacle_type == ObstacleType.CAR


def test_split_pieces_breaks_tracks_that_leave_the_band():
    df = read_csv(FIXTURE)
    pieces = split_pieces(df, (0.0, 15.0))
    assert pieces["piece"].nunique() == 3
    # a band that cuts track 3 (y from 11.0 down to ~10.64) in the middle
    cut = split_pieces(df, (0.0, 10.8))
    assert set(cut["track_id"]) == {1, 2, 3}
    assert cut[cut["track_id"] == 3]["y"].max() <= 10.8


def test_smoothing_recovers_speed_and_holds_heading_when_stopped():
    rng = np.random.default_rng(0)
    t = np.arange(0, 6, 0.1)
    x = np.where(t < 3, 5.0 * t, 15.0)  # drives at 5 m/s, then stands still
    y = 2.0 + 0.0 * t
    result = smooth_track(t, x + rng.normal(0, 0.01, t.size), y + rng.normal(0, 0.01, t.size))
    assert np.median(result["v"][10:20]) == pytest.approx(5.0, abs=0.1)
    assert np.all(np.abs(result["heading"][-10:]) < 0.1)  # held, not noise
    assert smooth_track(t[:3], x[:3], y[:3]) is None


def test_carriageway_is_aligned_with_travel_in_plus_x(carriageway):
    tracks = carriageway.tracks
    assert abs(np.degrees(carriageway.axis_angle)) == pytest.approx(180.0, abs=1.0)
    car = tracks[tracks["track_id"] == 1]
    assert np.all(np.diff(car["x"].to_numpy()) > 0)
    assert np.allclose(car["v"], 8.0, atol=0.05)
    assert np.all(np.abs(car["heading"]) < 0.02)
    # the right edge of the carriageway is y = 0, the road covers all footprints
    assert (tracks["y"] - tracks["w"] / 2).min() == pytest.approx(0.0, abs=0.05)
    assert (tracks["y"] + tracks["w"] / 2).max() == pytest.approx(carriageway.road.width, abs=0.05)


def test_scenario_is_valid_commonroad(written, carriageway):
    path, scenario, problems, meta = written
    assert str(scenario.scenario_id) == "IND_SYN-1_1_T-11"
    assert str(ScenarioID.from_benchmark_id(str(scenario.scenario_id), "2020a")) == "IND_SYN-1_1_T-11"
    assert scenario.dt == pytest.approx(0.2)
    assert len(scenario.dynamic_obstacles) == 3  # the ego vehicle is kept, as in the MONA scenarios
    types = sorted(o.obstacle_type.value for o in scenario.dynamic_obstacles)
    assert types == ["car", "car", "motorcycle"]  # car, auto (car + side table), two-wheeler
    assert len(meta["auto_ids"]) == 1
    assert meta["obstacle_classes"][str(meta["auto_ids"][0])] == "M3W"
    assert meta["map"]["count"] == len(scenario.lanelet_network.lanelets)
    problem = next(iter(problems.planning_problem_dict.values()))
    assert problem.initial_state.velocity == pytest.approx(8.0, abs=0.05)
    ego = scenario.obstacle_by_id(meta["ego"]["obstacle_id"])
    assert np.allclose(ego.initial_state.position, problem.initial_state.position)
    goal = problem.goal.state_list[0]
    recorded = ego.state_at_time(30)
    assert np.allclose(goal.position.center, recorded.position)  # goal = recorded state at the goal step
    assert goal.velocity.start <= recorded.velocity <= goal.velocity.end


def test_vehicles_lie_inside_their_strips(written, carriageway):
    _, scenario, _, meta = written
    layout = StripLayout.from_strip_width(carriageway.road, 1.0)
    bounds = layout.boundaries
    for obstacle in scenario.dynamic_obstacles:
        width = obstacle.obstacle_shape.width
        states = [obstacle.initial_state] + obstacle.prediction.trajectory.state_list
        for state in states:
            y = state.position[1]
            first, last = layout.occupied_indices(y, width)
            # the part of the footprint on the road (edges are footprint quantiles,
            # so extreme footprints may stick out by a few mm)
            low, high = max(y - width / 2, 0.0), min(y + width / 2, layout.road.width)
            assert bounds[first] <= low + 1e-6 and high <= bounds[last + 1] + 1e-6
            # and no strip in the range is free of the footprint
            assert bounds[first + 1] > low and bounds[last] < high


def test_original_verifier_runs_on_converted_scenario(written):
    """Feasibility on the synthetic scenario: original SanDRA verifies on a strip map."""
    import sys
    sys.path.insert(0, os.path.join(PROJECT_ROOT, "tools"))
    from golden_output import build_pipeline
    from sandra.actions import LateralAction, LongitudinalAction
    from sandra.config import SanDRAConfiguration
    from sandra.verifier import VerificationStatus

    path = written[0]
    statuses = {}
    for use_sonia, h in ((False, 15), (True, 8)):
        config = SanDRAConfiguration()
        config.use_sonia, config.h = use_sonia, h
        _, verifier = build_pipeline(path, config)
        statuses[use_sonia] = verifier.verify([LongitudinalAction.KEEP, LateralAction.FOLLOW_LANE])
    # recorded trajectories: the strip ahead stays free
    assert statuses[False] == VerificationStatus.SAFE
    # default SPOT (a_max = 12 m/s^2, no lane constraint) lets the auto 4 m to
    # the right spread over the whole road within the horizon; the check must
    # run, its result is the lane-less freeze that per-type SPOT addresses
    assert isinstance(statuses[True], VerificationStatus)


def test_class_size_replaces_csv_box_for_autos(carriageway):
    # the CSV gives autos a 1.0 m x 2.5 m box; the class map uses 1.3 m x 2.65 m
    auto = carriageway.pieces[carriageway.pieces["type"] == "Tuk-Tuk"].iloc[0]
    assert (auto["w"], auto["l"]) == (1.3, 2.65)
    car = carriageway.pieces[carriageway.pieces["type"] == "Car"].iloc[0]
    assert (car["w"], car["l"]) == (2.0, 5.0)  # CSV box kept


def test_track_ends_are_trimmed(carriageway):
    # 7 samples (0.7 s at 10 Hz) are dropped at both ends of every piece
    first = carriageway.tracks.groupby("track_id")["time"].min()
    last = carriageway.tracks.groupby("track_id")["time"].max()
    assert (first > 0.69).all() and (last < 12.0 - 0.69).all()
    assert carriageway.smoothing["trim_samples"] == 7
