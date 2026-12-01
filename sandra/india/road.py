"""
Straight-road maps for lane-less traffic.

A carriageway of width ``W`` is described in a road-aligned frame: traffic
moves in +x, the right edge of the carriageway is y = 0 and the left edge is
y = W. Two maps of the same road can be built from it:

* a strip map: N narrow longitudinal strips of equal width, each one
  CommonRoad lanelet, numbered 1..N from right to left;
* a lane map: M lanes of about 3.5 m, the map original SanDRA expects.

In both maps every lanelet runs over the full road length in the travel
direction, with left/right adjacency set between neighbours.
"""

from dataclasses import dataclass
from typing import List, Tuple

import numpy as np
from commonroad.scenario.lanelet import Lanelet, LaneletNetwork, LaneletType, LineMarking

STANDARD_LANE_WIDTH = 3.5  # [m]


@dataclass(frozen=True)
class StraightRoad:
    """A straight carriageway in the road-aligned frame."""

    width: float  # [m], y from 0 (right edge) to width (left edge)
    length: float  # [m], x from x_start to x_start + length
    x_start: float = 0.0
    vertex_spacing: float = 10.0  # [m] between polyline vertices (straight road: few are needed;
    # reach-semantic compares lanelets by their vertex arrays, so more vertices cost time)

    def __post_init__(self):
        if self.width <= 0 or self.length <= 0:
            raise ValueError("road width and length must be positive")

    @property
    def x_end(self) -> float:
        return self.x_start + self.length

    def _xs(self) -> np.ndarray:
        n = max(2, int(np.ceil(self.length / self.vertex_spacing)) + 1)
        return np.linspace(self.x_start, self.x_end, n)

    @staticmethod
    def division_count(width: float, target: float) -> int:
        """Number of equal divisions whose width is closest to ``target``."""
        if target <= 0:
            raise ValueError("division width must be positive")
        return max(1, int(round(width / target)))

    def boundaries(self, count: int) -> np.ndarray:
        """Lateral boundaries (count + 1 values, right to left) of equal divisions."""
        return np.linspace(0.0, self.width, count + 1)

    def lanelet_network(
        self,
        count: int,
        first_id: int = 1,
        inner_marking: LineMarking = LineMarking.DASHED,
        lanelet_type: LaneletType = LaneletType.URBAN,
    ) -> LaneletNetwork:
        """Lanelet network of ``count`` equal-width lanelets, ids first_id.. from right to left."""
        bounds = self.boundaries(count)
        xs = self._xs()
        network = LaneletNetwork()
        for index in range(count):
            lanelet_id = first_id + index
            right = np.column_stack([xs, np.full_like(xs, bounds[index])])
            left = np.column_stack([xs, np.full_like(xs, bounds[index + 1])])
            center = 0.5 * (left + right)
            has_right = index > 0
            has_left = index < count - 1
            network.add_lanelet(
                Lanelet(
                    left_vertices=left,
                    center_vertices=center,
                    right_vertices=right,
                    lanelet_id=lanelet_id,
                    adjacent_left=lanelet_id + 1 if has_left else None,
                    adjacent_left_same_direction=True if has_left else None,
                    adjacent_right=lanelet_id - 1 if has_right else None,
                    adjacent_right_same_direction=True if has_right else None,
                    line_marking_left_vertices=inner_marking if has_left else LineMarking.SOLID,
                    line_marking_right_vertices=inner_marking if has_right else LineMarking.SOLID,
                    lanelet_type={lanelet_type},
                )
            )
        return network


@dataclass(frozen=True)
class StripLayout:
    """Equal-width strips of a road and the strips a footprint occupies."""

    road: StraightRoad
    count: int
    first_id: int = 1

    @classmethod
    def from_strip_width(cls, road: StraightRoad, strip_width: float, first_id: int = 1) -> "StripLayout":
        return cls(road, StraightRoad.division_count(road.width, strip_width), first_id)

    @property
    def strip_width(self) -> float:
        return self.road.width / self.count

    @property
    def boundaries(self) -> np.ndarray:
        return self.road.boundaries(self.count)

    @property
    def lanelet_ids(self) -> List[int]:
        return list(range(self.first_id, self.first_id + self.count))

    def lanelet_network(self) -> LaneletNetwork:
        # strips are not painted lanes
        return self.road.lanelet_network(self.count, self.first_id, inner_marking=LineMarking.NO_MARKING)

    def occupied_indices(self, y_center: float, width: float, tol: float = 1e-6) -> Tuple[int, int]:
        """Inclusive index range (0 = rightmost strip) overlapped by [y - w/2, y + w/2].

        Strips the footprint only touches within ``tol`` are not counted.
        The range is clipped to the road."""
        low, high = y_center - width / 2.0, y_center + width / 2.0
        if high <= tol or low >= self.road.width - tol:
            raise ValueError("footprint lies outside the road")
        sw = self.strip_width
        first = int(np.floor((max(low, 0.0) + tol) / sw))
        last = int(np.ceil((min(high, self.road.width) - tol) / sw)) - 1
        first = min(max(first, 0), self.count - 1)
        last = min(max(last, first), self.count - 1)
        return first, last

    def occupied_lanelet_ids(self, y_center: float, width: float) -> List[int]:
        first, last = self.occupied_indices(y_center, width)
        return [self.first_id + i for i in range(first, last + 1)]


def lane_count(width: float, lane_width: float = STANDARD_LANE_WIDTH) -> int:
    """Number of lanes for the lane-based baseline map (at least one)."""
    return StraightRoad.division_count(width, lane_width)
