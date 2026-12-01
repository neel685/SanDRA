"""SPOT coverage check on a converted synthetic scenario (Phase 2, C2)."""

import json
import os
import sys

import pytest
from commonroad.common.file_writer import CommonRoadFileWriter, OverwriteExistingFile

from sandra.config import PROJECT_ROOT
from sandra.india.iitd import CarriagewayData, ClassMap, read_csv

sys.path.insert(0, os.path.join(PROJECT_ROOT, "tools"))
import coverage_test  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
LIMITS = {"classes": {code: {"spot": {"99": {"v_max": 12.0, "a_max": 2.0, "a_max_long": 1.5, "a_min_long": -2.5}}}
                      for code in ("Car", "M2W", "M3W")}}


@pytest.fixture(scope="module")
def scenario(tmp_path_factory):
    class_map = ClassMap.load(os.path.join(PROJECT_ROOT, "data", "calibration", "class_map.yaml"))
    data = CarriagewayData.from_dataframe(read_csv(os.path.join(HERE, "fixtures", "iitd_synthetic.csv")),
                                          "SYN", 1, -1, (0.0, 15.0), class_map)
    ego = int(data.pieces.index[data.pieces["track_id"] == 1][0])
    sc, problems, meta = data.scenario(1.0, ego, class_map)  # after the trimmed 0.7 s
    path = str(tmp_path_factory.mktemp("cov") / (meta["scenario_id"] + ".xml"))
    CommonRoadFileWriter(sc, problems, author="test", affiliation="", source="synthetic",
                         tags=set()).write_to_file(path, OverwriteExistingFile.ALWAYS)
    return path, meta


@pytest.mark.parametrize("config", coverage_test.CONFIGS)
def test_steady_vehicles_are_covered(scenario, config):
    path, meta = scenario
    rows = coverage_test.evaluate(path, meta, LIMITS, config, "99", horizon=8, tolerance=0.01)
    assert len(rows) == 2  # the two non-ego vehicles
    for row in rows:
        assert row["steps"] == 8 and row["all_covered"], row
        assert row["mean_area"] > 0


def test_per_type_area_is_smaller_than_default(scenario):
    path, meta = scenario
    area = {c: sum(r["mean_area"] for r in coverage_test.evaluate(path, meta, LIMITS, c, "99", 8, 0.01))
            for c in ("default", "per_type")}
    assert area["per_type"] < area["default"]


def test_rejected_update_map_raises(scenario):
    """SPOT only logs a warning when it rejects an update; the tool must fail."""
    import warnings

    from commonroad.common.file_reader import CommonRoadFileReader

    path, _ = scenario
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        sc, problems = CommonRoadFileReader(path).open()
    problem = next(iter(problems.planning_problem_dict.values()))
    with pytest.raises(RuntimeError, match="rejected"):
        coverage_test.predict(sc, problem, {"Vehicle": {0: {"no_such_property": 1.0}}}, 8)
