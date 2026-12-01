"""Tests of the straight-road strip and lane maps (Phase 1, C1/C6)."""

import numpy as np
import pytest

from sandra.india.road import StraightRoad, StripLayout, lane_count


def test_strip_adjacency():
    road = StraightRoad(width=8.89, length=106.6)
    layout = StripLayout.from_strip_width(road, 1.0)
    network = layout.lanelet_network()
    ids = layout.lanelet_ids
    assert len(network.lanelets) == layout.count == 9
    assert layout.strip_width == pytest.approx(8.89 / 9)
    for i, lanelet_id in enumerate(ids):
        lanelet = network.find_lanelet_by_id(lanelet_id)
        assert lanelet.adj_right == (ids[i - 1] if i > 0 else None)
        assert lanelet.adj_left == (ids[i + 1] if i < len(ids) - 1 else None)
        if lanelet.adj_left:
            assert lanelet.adj_left_same_direction
            left = network.find_lanelet_by_id(lanelet.adj_left)
            assert np.allclose(lanelet.left_vertices, left.right_vertices)  # shared boundary
        if lanelet.adj_right:
            assert lanelet.adj_right_same_direction
        widths = lanelet.left_vertices[:, 1] - lanelet.right_vertices[:, 1]
        assert np.allclose(widths, layout.strip_width)
        assert np.all(np.diff(lanelet.center_vertices[:, 0]) > 0)  # travel direction +x
        assert lanelet.center_vertices[0, 0] == 0.0 and lanelet.center_vertices[-1, 0] == pytest.approx(106.6)
    # the strips tile the road from the right edge (y = 0) to the left edge
    assert network.find_lanelet_by_id(ids[0]).right_vertices[0, 1] == 0.0
    assert network.find_lanelet_by_id(ids[-1]).left_vertices[0, 1] == pytest.approx(8.89)


def test_lane_map_of_the_same_road():
    assert lane_count(14.0) == 4
    assert lane_count(10.5) == 3
    assert lane_count(2.0) == 1
    road = StraightRoad(width=14.0, length=100.0)
    network = road.lanelet_network(lane_count(14.0))
    assert len(network.lanelets) == 4
    assert network.find_lanelet_by_id(4).adj_left is None
    assert network.find_lanelet_by_id(1).adj_right is None


def test_occupied_strips_edge_cases():
    layout = StripLayout(StraightRoad(width=6.0, length=50.0), count=6)
    assert layout.occupied_indices(2.5, 1.0) == (2, 2)  # exactly one strip
    assert layout.occupied_indices(3.0, 2.0) == (2, 3)  # touches boundaries 2 and 4 only
    assert layout.occupied_indices(3.0, 2.2) == (1, 4)
    assert layout.occupied_lanelet_ids(0.2, 1.0) == [1]  # clipped at the right edge
    assert layout.occupied_lanelet_ids(5.9, 1.0) == [6]  # clipped at the left edge
    with pytest.raises(ValueError):
        layout.occupied_indices(-2.0, 1.0)


def test_invalid_roads_are_rejected():
    with pytest.raises(ValueError):
        StraightRoad(width=0.0, length=10.0)
    with pytest.raises(ValueError):
        StraightRoad.division_count(10.0, 0.0)
