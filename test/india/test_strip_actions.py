"""Tests of strip actions, EgoStripNetwork and their LTL formulas (Phase 4, C1)."""

import json
import os
import types

import numpy as np
import pytest
from commonroad.common.file_writer import CommonRoadFileWriter, OverwriteExistingFile
from commonroad.geometry.shape import Rectangle
from commonroad.scenario.obstacle import DynamicObstacle, ObstacleType
from commonroad.scenario.state import InitialState

from sandra.actions import LateralAction, LongitudinalAction, StripLateralAction as S
from sandra.commonroad.reach import ReachVerifier
from sandra.config import PROJECT_ROOT, SanDRAConfiguration
from sandra.india.road import StraightRoad, StripLayout
from sandra.utility.road_network import EgoStripNetwork
from sandra.verifier import ActionLTL

HERE = os.path.dirname(os.path.abspath(__file__))


def _state(x, y, v=8.0):
    return InitialState(time_step=0, position=np.array([x, y]), orientation=0.0, velocity=v,
                        acceleration=0.0, yaw_rate=0.0, slip_angle=0.0)


def _obstacle(obstacle_id, x, y, length=5.0, width=2.0):
    return DynamicObstacle(obstacle_id, ObstacleType.CAR, Rectangle(length, width), _state(x, y))


def _network(ego_y, obstacles=(), width=6.0, count=6, **kwargs):
    lanelets = StripLayout(StraightRoad(width=width, length=100.0), count).lanelet_network()
    return EgoStripNetwork.from_scenario(lanelets, _state(40.0, ego_y), 5.0, 2.0, list(obstacles), **kwargs)


def test_strip_actions_and_ltl_templates():
    assert S.SHIFT_LEFT_2.shift == 2 and S.SHIFT_RIGHT_3.shift == -3 and S.KEEP_STRIPS.shift == 0
    assert [a.name for a in S.shifts(1)] == ["SHIFT_LEFT_1", "SHIFT_RIGHT_1"]
    assert ActionLTL.from_action(S.KEEP_STRIPS) == "LTL G (InStripsCurrent)"
    assert ActionLTL.from_action(S.SHIFT_RIGHT_2) == "LTL FG (InStripsRight2)"
    assert ActionLTL.from_action(S.ENTER_GAP) == "LTL FG (InGap)"
    # the original lane templates are unchanged
    assert ActionLTL.from_action(LateralAction.FOLLOW_LANE) == "LTL G (InCurrentLane)"
    assert ActionLTL.from_action(LateralAction.CHANGE_LEFT) == "LTL FG (InLeftAdjacentLane)"
    assert len({m.value for m in ActionLTL}) == len(list(ActionLTL))  # no enum aliases


def test_occupied_and_shifted_strips():
    net = _network(2.5)  # footprint y in [1.5, 3.5] on six 1 m strips
    assert net.strip_ids == [1, 2, 3, 4, 5, 6]
    assert np.allclose(net.bounds - net.bounds[0], np.arange(7))  # 1 m strips, right to left
    assert net.occupied == [2, 3, 4] and net.centre == 3
    assert net.shifted(1) == [3, 4, 5] and net.shifted(2) == [4, 5, 6]
    assert net.shifted(3) == [5, 6]  # clipped at the left edge, still a move
    assert net.shifted(-1) == [1, 2, 3] and net.shifted(-2) == [1, 2]


def test_shift_off_the_road_is_not_available():
    net = _network(1.0)  # footprint y in [0, 2]: at the right edge
    assert net.occupied == [1, 2]
    assert net.shifted(-1) is None and net.strips_for(S.SHIFT_RIGHT_1) is None
    available = net.available_actions()
    assert S.KEEP_STRIPS in available and S.SHIFT_LEFT_2 in available
    assert S.SHIFT_RIGHT_1 not in available
    assert S.SHIFT_LEFT_3 not in available  # beyond max_shift_k = 2


def test_gaps_and_enter_gap():
    # a car ahead blocks strips 1-3 (y in [0.5, 2.5] touches 1, 2, 3); a car far ahead is ignored
    net = _network(1.5, [_obstacle(10, 50.0, 1.5), _obstacle(11, 95.0, 5.0)], width=8.0, count=8)
    assert net.occupied == [1, 2, 3]
    assert [g.strip_ids for g in net.gaps] == [[4, 5, 6, 7, 8]]
    gap = net.target_gap
    # the reference point must keep the 2 m footprint (plus margin) inside y in [3, 8]
    assert gap.width == pytest.approx(5.0) and gap.target_ids == [5, 6, 7]
    assert net.strips_for(S.ENTER_GAP) == [5, 6, 7]
    # nothing blocked: the ego vehicle is already in the only gap, ENTER_GAP is not offered
    assert S.ENTER_GAP not in _network(1.5, width=8.0, count=8).available_actions()


def test_narrow_free_interval_is_not_a_gap():
    # strips 4-5 free but only 2 m wide: not enough for a 2 m car plus 0.5 m margin
    blocking = [_obstacle(10, 50.0, 1.5, width=3.0), _obstacle(11, 50.0, 6.5, width=3.0)]
    net = _network(1.5, blocking, width=8.0, count=8)
    assert all(len(g.strip_ids) * 1.0 >= 2.5 for g in net.gaps)
    assert net.target_gap is None


def test_parse_action_builds_lanelet_disjunctions():
    net = _network(2.5)
    fake = types.SimpleNamespace(ego_strip_network=net,
                                 _format_lanelet_clause=ReachVerifier._format_lanelet_clause)
    assert ReachVerifier.parse_action(fake, S.KEEP_STRIPS) == "LTL G (InLanelet_2 | InLanelet_3 | InLanelet_4)"
    assert ReachVerifier.parse_action(fake, S.SHIFT_LEFT_1) == "LTL FG (InLanelet_3 | InLanelet_4 | InLanelet_5)"
    with pytest.raises(AssertionError):
        ReachVerifier.parse_action(fake, S.ENTER_GAP)  # no gap here
    no_strips = types.SimpleNamespace(ego_strip_network=None)
    with pytest.raises(AssertionError):
        ReachVerifier.parse_action(no_strips, S.KEEP_STRIPS)


def test_default_config_keeps_lanes():
    config = SanDRAConfiguration()
    assert config.use_strips is False and config.strip_width == 1.0 and config.max_shift_k == 2


def test_strip_actions_verify_on_converted_scenario(tmp_path):
    from sandra.india.iitd import CarriagewayData, ClassMap, read_csv
    from sandra.india.pipeline import build_pipeline
    from sandra.verifier import VerificationStatus

    class_map = ClassMap.load(os.path.join(PROJECT_ROOT, "data", "calibration", "class_map.yaml"))
    data = CarriagewayData.from_dataframe(read_csv(os.path.join(HERE, "fixtures", "iitd_synthetic.csv")),
                                          "SYN", 1, -1, (0.0, 15.0), class_map)
    ego = int(data.pieces.index[data.pieces["track_id"] == 1][0])
    scenario, problems, meta = data.scenario(1.0, ego, class_map)
    path = str(tmp_path / (meta["scenario_id"] + ".xml"))
    CommonRoadFileWriter(scenario, problems, author="test", affiliation="", source="synthetic",
                         tags=set()).write_to_file(path, OverwriteExistingFile.ALWAYS)
    config = SanDRAConfiguration()
    config.use_strips = True
    _, verifier, net = build_pipeline(path, config)
    assert net is not None and S.KEEP_STRIPS in net.available_actions()
    assert verifier.verify([LongitudinalAction.KEEP, S.KEEP_STRIPS]) == VerificationStatus.SAFE
    # lane actions still work on the same verifier
    assert verifier.verify([LongitudinalAction.KEEP, LateralAction.FOLLOW_LANE]) == VerificationStatus.SAFE
    # without use_strips no strip network is built
    assert build_pipeline(path, SanDRAConfiguration())[2] is None


def test_strip_regions_have_no_holes():
    """An ego vehicle whose reference point lay in a region hole verifies again."""
    from sandra.india.pipeline import build_pipeline

    path = os.path.join(PROJECT_ROOT, "data", "scenarios", "india", "DEL4", "dt0.2", "strips-1",
                        "IND_DEL4-1_5486_T-34608.xml")
    if not os.path.exists(path):
        pytest.skip("converted IIT Delhi scenarios not available")
    config = SanDRAConfiguration()
    config.use_strips = True
    _, verifier, net = build_pipeline(path, config)
    assert verifier.reach_config.semantic_model.buffer_polygon == 0.0
    assert verifier.verify([LongitudinalAction.DECELERATE, S.KEEP_STRIPS]).value == "safe"
    assert SanDRAConfiguration().use_strips is False  # original regions otherwise


def test_containment_formulas():
    # 6 strips of 1 m, ego footprint 1.5-3.5 m: strips 2-4
    net = _network(2.5, containment=True)
    fake = types.SimpleNamespace(ego_strip_network=net,
                                 _format_lanelet_clause=ReachVerifier._format_lanelet_clause)
    assert ReachVerifier.parse_action(fake, S.KEEP_STRIPS) == \
        "LTL G (!InLanelet_1 & !InLanelet_5 & !InLanelet_6)"
    assert ReachVerifier.parse_action(fake, S.SHIFT_LEFT_1) == \
        "LTL FG (!InLanelet_1 & !InLanelet_2 & !InLanelet_6)"
    # a shift clipped at the road edge to fewer strips than the ego width is not available
    edge = _network(3.8, containment=True, max_shift_k=3)  # strips 3-5
    assert edge.shifted(2) == [5, 6]  # 2 m: the ego vehicle fits
    assert edge.shifted(3) is None  # 1 m strip left
    assert _network(3.8, max_shift_k=3).shifted(3) == [6]  # Phase 4 encoding: available
    # ENTER_GAP: the footprint stays within the whole gap
    blocking = [_obstacle(10, 50.0, 0.5, width=1.0), _obstacle(11, 50.0, 2.5, width=1.0)]
    gap_net = _network(1.0, blocking, width=8.0, count=8, containment=True)
    gap = gap_net.target_gap
    assert gap is not None and gap_net.footprint_strips_for(S.ENTER_GAP) == gap.strip_ids


def test_containment_forces_the_shift(tmp_path):
    """A shift is no longer satisfied by staying in the current strips."""
    import sys
    sys.path.insert(0, HERE)
    from test_india_rules import _config, _safe, _verifier, _write

    path = _write(tmp_path, (40.0, 3.5, 8.0), [])
    verifier, _ = _verifier(path, _config(rule_set="interstate"))
    both = [LongitudinalAction.KEEP, S.SHIFT_LEFT_2, S.KEEP_STRIPS]
    assert _safe(verifier, [LongitudinalAction.KEEP, S.SHIFT_LEFT_2], [])
    assert not _safe(verifier, both, [])
    verifier, _ = _verifier(path, _config(rule_set="interstate", strip_containment=False))
    assert _safe(verifier, both, [])  # Phase 4 encoding: a shift holds without moving
