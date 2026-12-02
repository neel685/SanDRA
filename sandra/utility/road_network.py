import os
import warnings
from dataclasses import dataclass
from typing import Optional, List, Tuple

import numpy as np
from commonroad.planning.planning_problem import PlanningProblem
from commonroad.scenario.lanelet import Lanelet, LaneletNetwork

from commonroad_route_planner.route_planner import RoutePlanner

from commonroad_dc.geometry.geometry import CurvilinearCoordinateSystem


class Lane:
    """A series of ordered lanelets representing a lane."""

    def __init__(
        self,
        lane_id: int,
        lanelets: Optional[List[Lanelet]] = None,
        contained_ids: Optional[List[int]] = None,
    ):
        self.id = lane_id  # unique identifier
        self.lanelets = lanelets if lanelets is not None else []

        if contained_ids is not None:
            self.contained_ids = contained_ids
        else:
            self.contained_ids = [l.lanelet_id for l in self.lanelets]

        self.clcs: Optional[CurvilinearCoordinateSystem] = None

    def __repr__(self):
        return f"Lane(id={self.id}, lanelets={self.contained_ids})"

    @property
    def center_vertices(self):
        """Center vertices along the lane."""
        return np.concatenate([lanelet.center_vertices for lanelet in self.lanelets])

    def add_lanelet(self, lanelet: Lanelet):
        """Add a lanelet to the end of the lane"""
        self.lanelets.append(lanelet)
        self.contained_ids.append(lanelet.lanelet_id)

    def insert_lanelet(self, index, lanelet):
        """Insert a lanelet at a specific position"""
        self.lanelets.insert(index, lanelet)
        self.contained_ids.insert(index, lanelet.lanelet_id)

    def contains(self, lanelet_id: int) -> bool:
        return lanelet_id in self.contained_ids


class RoadNetwork:
    """Road network consisting of lanes"""

    def __init__(self, lanes: Optional[list[Lane]] = None):
        self.lanes: list[Lane] = lanes if lanes else []

    @classmethod
    def from_lanelet_network_and_position(
        cls,
        lanelet_network: LaneletNetwork,
        position: np.ndarray,
        consider_reversed=True,
        consider_incoming=True,
    ) -> "RoadNetwork":

        initial_lanelet_ids = lanelet_network.find_lanelet_by_position([position])[0]

        # Collect predecessors of those lanelets (flattened)
        # --- same direction
        lanelet_ids_same_dir = []
        # --- reversed direction
        lanelet_ids_reversed = []

        # iterate the lanelet ids (for better clcs, one lanelet easier)
        for lanelet_id in initial_lanelet_ids:
            lanelet = lanelet_network.find_lanelet_by_id(lanelet_id)

            if lanelet.predecessor:
                lanelet_ids_same_dir.extend(lanelet.predecessor)
            else:
                lanelet_ids_same_dir.extend([lanelet_id])

            # left/right adjacent lanelet in the same direction
            for side in ["adj_left", "adj_right"]:
                adj_id = getattr(lanelet, side)
                if not adj_id:
                    continue
                adj_lanelet = lanelet_network.find_lanelet_by_id(adj_id)
                same_dir_attr = f"{side}_same_direction"
                if getattr(lanelet, same_dir_attr):
                    if adj_lanelet.predecessor:
                        lanelet_ids_same_dir.extend(adj_lanelet.predecessor)
                    else:
                        lanelet_ids_same_dir.extend([adj_lanelet.lanelet_id])
                elif consider_reversed:
                    if adj_lanelet.successor:
                        lanelet_ids_reversed.extend(adj_lanelet.successor)
                    else:
                        lanelet_ids_reversed.extend([adj_lanelet.lanelet_id])

        def merge_lanelets(ids, merge_func):
            """Merges a list of lanelet IDs using the given merge_func.
            If reversed=True, the IDs are processed in reverse order."""
            merged = []
            for lanelet_id in ids:
                lanelet = lanelet_network.find_lanelet_by_id(lanelet_id)
                # todo: param
                merged_lanelets, merge_jobs = merge_func(lanelet, lanelet_network, 500)
                if not merged_lanelets or not merge_jobs:
                    merged_lanelets = [lanelet]
                    merge_jobs = [[lanelet.lanelet_id]]
                for l, j in zip(merged_lanelets, merge_jobs):
                    merged.append((l, j))
            return merged

        # incoming lanelets for intersections
        if len(lanelet_network.intersections) > 0 and consider_incoming:
            for incoming_element in lanelet_network.intersections[0].incomings:
                # if not initially included
                if not incoming_element.incoming_lanelets.intersection(
                    initial_lanelet_ids
                ):
                    lanelet_ids_same_dir.extend(incoming_element.incoming_lanelets)

        lane_lanelets = []
        # same direction: get the successors
        lane_lanelets.extend(
            merge_lanelets(
                lanelet_ids_same_dir,
                Lanelet.all_lanelets_by_merging_successors_from_lanelet,
            )
        )
        # revered direction: get the predecessors
        for lid_reversed in lanelet_ids_reversed:
            if not any(
                lid_reversed in lanelets_ids for _, lanelets_ids in lane_lanelets
            ):
                lane_lanelets.extend(
                    merge_lanelets(
                        lanelet_ids_reversed,
                        Lanelet.all_lanelets_by_merging_predecessors_from_lanelet,
                    )
                )
                break  # no need to continue — we've just extended with all

        lanes = [
            Lane(lane_id=i, lanelets=[lane_element[0]], contained_ids=lane_element[1])
            for i, lane_element in enumerate(lane_lanelets)
        ]

        return cls(lanes=lanes)

    def get_lane_by_id(self, lane_id: int) -> Optional[Lane]:
        """Return the lane with the given lane ID, or None if not found."""
        return next((lane for lane in self.lanes if lane.id == lane_id), None)

    def get_lanes_by_lanelets(self, lanelets: list[Lanelet]) -> list[Lane]:
        """
        Returns a list of lanes that contain at least one of the specified Lanelet objects.

        Args:
            lanelets: A list of Lanelet objects.

        Returns:
            List of Lane instances that include at least one of the given lanelets.
        """
        lanelet_set = set(lanelets)
        return [
            lane for lane in self.lanes if any(l in lanelet_set for l in lane.lanelets)
        ]

    def get_unique_lane_by_lanelet_ids(self, lanelet_ids: list[int]) -> Optional[Lane]:
        """
        Returns the unique Lane that contains at least one of the given lanelet IDs.

        Args:
            lanelet_ids: A list of lanelet IDs (integers).

        Returns:
            The unique Lane instance that includes at least one of the given lanelet IDs,
            or None if no match is found.

        Raises:
            ValueError: If multiple lanes match the given lanelet IDs.
        """
        lanelet_id_set = set(lanelet_ids)
        matching_lanes = [
            lane
            for lane in self.lanes
            if lanelet_id_set.issubset(set(lane.contained_ids))
        ]

        if len(matching_lanes) == 0:
            return None
        if len(matching_lanes) > 1:
            warnings.warn(
                f"Multiple lanes found containing all given lanelet IDs: {lanelet_ids}. "
                f"Returning the first match with lane.id = {matching_lanes[0].id}."
            )

        return matching_lanes[0]

    def get_lanes_by_lanelet_ids(self, lanelet_ids: list[int]) -> list[Lane]:
        """
        Returns a list of lanes that contain at least one lanelet with an ID in the given list.

        Args:
            lanelet_ids: A list of lanelet IDs (integers).

        Returns:
            List of Lane instances that include at least one lanelet with a matching ID.
        """
        id_set = set(lanelet_ids)
        return [
            lane for lane in self.lanes if any(l in id_set for l in lane.contained_ids)
        ]


class EgoLaneNetwork:
    def __init__(self, road_network: RoadNetwork):
        self.road_network = road_network

        self.lane: Optional[Lane] = None
        # could be multiple
        self.lane_left_adjacent: Optional[List[Lane]] = None
        self.lane_right_adjacent: Optional[List[Lane]] = None

        # left right adjacent lane but in a reversed direction
        self.lane_left_reversed: Optional[List[Lane]] = None
        self.lane_right_reversed: Optional[List[Lane]] = None

        self.lane_incoming_left: Optional[List[Lane]] = None
        # incoming left of
        self.lane_incoming_right: Optional[List[Lane]] = None

    @property
    def neighbor_dict(self) -> dict[tuple[str, str], Optional[List[Lane]]]:
        return {
            ("same", "left"): self.lane_left_adjacent,
            ("opposite", "left"): self.lane_left_reversed,
            ("same", "right"): self.lane_right_adjacent,
            ("opposite", "right"): self.lane_right_reversed,
        }

    @classmethod
    def from_route_planner(
        cls,
        lanelet_network: LaneletNetwork,
        planning_problem: PlanningProblem,
        road_network: RoadNetwork,
        consider_incoming=True,
    ) -> "EgoLaneNetwork":

        # get the high-level route
        route_planner = RoutePlanner(
            lanelet_network=lanelet_network, planning_problem=planning_problem
        )
        route_generator = route_planner.plan_routes()
        route = route_generator.retrieve_shortest_route()
        route_ids = route.lanelet_ids  # list[int]

        ego_lane = road_network.get_unique_lane_by_lanelet_ids(route_ids)
        if ego_lane is None:
            warnings.warn("Ego lane could not be identified from route IDs.")
            # todo: discussion
            ego_lanelet = lanelet_network.find_most_likely_lanelet_by_state(
                [planning_problem.initial_state]
            )
            ego_lane = road_network.get_lanes_by_lanelet_ids(ego_lanelet)[0]

        instance = cls(road_network=road_network)
        # building the curvilinear coordinate system
        ego_lane.clcs = CurvilinearCoordinateSystem(
            ego_lane.center_vertices, 20, 0.1, 5.0
        )
        instance.lane = ego_lane

        start_lanelet = lanelet_network.find_lanelet_by_id(route_ids[0])
        if start_lanelet.adj_left:
            if start_lanelet.adj_left_same_direction:
                instance.lane_left_adjacent = road_network.get_lanes_by_lanelet_ids(
                    [start_lanelet.adj_left]
                )
            else:
                instance.lane_left_reversed = road_network.get_lanes_by_lanelet_ids(
                    [start_lanelet.adj_left]
                )
        if start_lanelet.adj_right:
            if start_lanelet.adj_right_same_direction:
                instance.lane_right_adjacent = road_network.get_lanes_by_lanelet_ids(
                    [start_lanelet.adj_right]
                )
            else:
                instance.lane_right_reversed = road_network.get_lanes_by_lanelet_ids(
                    [start_lanelet.adj_right]
                )

        if lanelet_network.intersections and consider_incoming:
            intersection = lanelet_network.intersections[0]
            incoming_dict = {elem.incoming_id: elem for elem in intersection.incomings}

            ego_incoming = next(
                (
                    elem
                    for elem in intersection.incomings
                    if elem.incoming_lanelets.intersection(route_ids)
                ),
                None,
            )

            if ego_incoming:
                left_of_id = ego_incoming.left_of
                if left_of_id:
                    instance.lane_incoming_right = (
                        road_network.get_lanes_by_lanelet_ids(
                            list(incoming_dict[left_of_id].incoming_lanelets)
                        )
                    )

                # Instead of another loop, access left directly from the inverse mapping
                instance.lane_incoming_left = next(
                    (
                        road_network.get_lanes_by_lanelet_ids(
                            list(elem.incoming_lanelets)
                        )
                        for elem in intersection.incomings
                        if elem.left_of == ego_incoming.incoming_id
                    ),
                    None,
                )
        return instance


@dataclass
class StripGap:
    """A free lateral interval of strips, wide enough for the ego vehicle."""

    strip_ids: List[int]  # strips of the gap, right to left
    d_min: float  # lateral bounds in the ego strip's curvilinear frame
    d_max: float
    target_ids: List[int]  # strips the ego reference point must be in to fit inside

    @property
    def width(self) -> float:
        return self.d_max - self.d_min

    @property
    def center(self) -> float:
        return 0.5 * (self.d_min + self.d_max)


class EgoStripNetwork:
    """Ego-centric view of a strip map (lane-less traffic, C1), parallel to EgoLaneNetwork.

    Strips are adjacent lanelets in the travel direction (see
    sandra.india.road). Lateral positions are taken in the curvilinear frame
    of the strip that contains the ego vehicle's reference point, which is
    also the reference path of the reachability analysis (on a straight road
    any strip gives the same frame up to a lateral offset).

    * ``occupied``: strips the ego footprint overlaps (KEEP_STRIPS keeps the
      reference point in them);
    * ``shifted(k)``: ``occupied`` moved by k strips (left positive), clipped
      to the road; ``None`` if nothing is left of it beyond the current set
      (the shift would leave the road);
    * ``gaps``: maximal runs of strips free of obstacle footprints over the
      ego vehicle's length plus a look-ahead, at least ego width + margin
      wide; ``target_gap`` is the nearest one the ego vehicle is not already
      centred in (ENTER_GAP).

    reach-semantic's ``InLanelet_i`` holds as soon as the ego footprint
    touches strip i. With ``containment`` (``strip_containment``) an action
    keeps the footprint within its strip set (``footprint_strips_for``: no
    other strip touched; for ENTER_GAP the gap's strips), and a shift
    clipped at the road edge to fewer strips than the ego width is not
    available. Without it the action's set is a disjunction of touched
    strips (Phase 4 encoding), which a shift satisfies without moving.
    """

    def __init__(self, strips: List[Lanelet], bounds: np.ndarray, ego_d: Tuple[float, float],
                 occupied_index: Tuple[int, int], centre_index: int, gaps: List["StripGap"],
                 lane: Lane, max_shift_k: int = 2, containment: bool = False):
        self.strips = strips
        self.strip_ids = [s.lanelet_id for s in strips]
        self.bounds = bounds  # len(strips) + 1 lateral boundaries, right to left
        self.ego_d = ego_d  # (d_min, d_max) of the ego footprint
        self.occupied_index = occupied_index
        self.centre_index = centre_index
        self.gaps = gaps
        self.lane = lane
        self.max_shift_k = max_shift_k
        self.containment = containment

    # ------------------------------------------------------------------ #
    @classmethod
    def from_scenario(
        cls,
        lanelet_network: LaneletNetwork,
        ego_state,
        ego_length: float,
        ego_width: float,
        obstacles: Optional[list] = None,
        max_shift_k: int = 2,
        gap_margin: float = 0.5,
        lookahead_time: float = 2.0,
        lookahead_min: float = 10.0,
        tol: float = 1e-3,
        containment: bool = False,
    ) -> "EgoStripNetwork":
        position = np.asarray(ego_state.position, dtype=float)
        ids = lanelet_network.find_lanelet_by_position([position])[0]
        if not ids:
            raise ValueError("ego vehicle is not on the strip map")
        centre = lanelet_network.find_lanelet_by_id(ids[0])
        # order the strips from right to left
        rightmost = centre
        while rightmost.adj_right and rightmost.adj_right_same_direction:
            rightmost = lanelet_network.find_lanelet_by_id(rightmost.adj_right)
        strips = [rightmost]
        while strips[-1].adj_left and strips[-1].adj_left_same_direction:
            strips.append(lanelet_network.find_lanelet_by_id(strips[-1].adj_left))

        lane = Lane(0, [centre])
        lane.clcs = CurvilinearCoordinateSystem(lane.center_vertices, 20, 0.1, 5.0)
        s_ego, d_ego = lane.clcs.convert_to_curvilinear_coords(*position)
        bounds = [cls._lateral(lane.clcs, strips[0].right_vertices, s_ego)]
        bounds += [cls._lateral(lane.clcs, strip.left_vertices, s_ego) for strip in strips]
        bounds = np.asarray(bounds)

        half = ego_width / 2
        ego_d = (d_ego - half, d_ego + half)
        occupied = cls._index_range(bounds, *ego_d, tol)
        centre_index = [s.lanelet_id for s in strips].index(centre.lanelet_id)

        # obstacle footprints in the window ahead
        v = float(getattr(ego_state, "velocity", 0.0) or 0.0)
        window = (s_ego - ego_length / 2, s_ego + ego_length / 2 + max(lookahead_min, v * lookahead_time))
        blocked = np.zeros(len(strips), dtype=bool)
        for obstacle in obstacles or []:
            occupancy = obstacle.occupancy_at_time(ego_state.time_step)
            if occupancy is None or not hasattr(occupancy.shape, "vertices"):
                continue
            sd = []
            for x, y in np.asarray(occupancy.shape.vertices):
                try:
                    sd.append(lane.clcs.convert_to_curvilinear_coords(x, y))
                except Exception:  # outside the projection domain
                    pass
            if not sd:
                continue
            sd = np.asarray(sd)
            if sd[:, 0].max() < window[0] or sd[:, 0].min() > window[1]:
                continue
            first, last = cls._index_range(bounds, sd[:, 1].min(), sd[:, 1].max(), tol)
            blocked[first:last + 1] = True

        gaps, start = [], None
        for i in range(len(strips) + 1):
            free = i < len(strips) and not blocked[i]
            if free and start is None:
                start = i
            elif not free and start is not None:
                d_min, d_max = bounds[start], bounds[i]
                if d_max - d_min >= ego_width + gap_margin:
                    # reference point positions that keep the footprint inside the gap
                    lo, hi = d_min + half + gap_margin / 2, d_max - half - gap_margin / 2
                    first, last = cls._index_range(bounds, lo, max(hi, lo), tol)
                    gaps.append(StripGap([s.lanelet_id for s in strips[start:i]], d_min, d_max,
                                         [s.lanelet_id for s in strips[first:last + 1]]))
                start = None
        return cls(strips, bounds, ego_d, occupied, centre_index, gaps, lane, max_shift_k, containment)

    @staticmethod
    def _lateral(clcs, vertices: np.ndarray, s_ref: float) -> float:
        """Lateral coordinate of a boundary polyline near longitudinal position s_ref."""
        best, best_ds = None, np.inf
        for x, y in vertices:
            try:
                s, d = clcs.convert_to_curvilinear_coords(x, y)
            except Exception:  # outside the projection domain
                continue
            if abs(s - s_ref) < best_ds:
                best, best_ds = d, abs(s - s_ref)
        if best is None:
            raise ValueError("strip boundary outside the curvilinear frame")
        return float(best)

    @staticmethod
    def _index_range(bounds: np.ndarray, d_min: float, d_max: float, tol: float) -> Tuple[int, int]:
        """Inclusive range of strips overlapped by [d_min, d_max] (clipped to the road)."""
        n = len(bounds) - 1
        first = int(np.searchsorted(bounds, d_min + tol, side="right")) - 1
        last = int(np.searchsorted(bounds, d_max - tol, side="left")) - 1
        first = min(max(first, 0), n - 1)
        last = min(max(last, first), n - 1)
        return first, last

    # ------------------------------------------------------------------ #
    @property
    def occupied(self) -> List[int]:
        first, last = self.occupied_index
        return self.strip_ids[first:last + 1]

    @property
    def centre(self) -> int:
        return self.strip_ids[self.centre_index]

    def shifted(self, k: int) -> Optional[List[int]]:
        """The occupied strips moved by k (left positive), clipped to the road."""
        first, last = self.occupied_index
        n = len(self.strip_ids)
        new_first, new_last = max(first + k, 0), min(last + k, n - 1)
        if new_first > new_last:
            return None
        if (k > 0 and new_last <= last) or (k < 0 and new_first >= first):
            return None  # nothing beyond the current set: the shift would leave the road
        if self.containment and (self.bounds[new_last + 1] - self.bounds[new_first]
                                 < self.ego_d[1] - self.ego_d[0] - 1e-6):
            return None  # clipped to fewer strips than the ego vehicle needs
        return self.strip_ids[new_first:new_last + 1]

    @property
    def target_gap(self) -> Optional[StripGap]:
        candidates = [g for g in self.gaps if self.centre not in g.target_ids]
        if not candidates:
            return None
        ego_centre = 0.5 * sum(self.ego_d)
        return min(candidates, key=lambda g: abs(g.center - ego_centre))

    def strips_for(self, action) -> Optional[List[int]]:
        """Strip set of a strip action, or None if the action is not available."""
        from sandra.actions import StripLateralAction

        if action == StripLateralAction.KEEP_STRIPS:
            return self.occupied
        if action == StripLateralAction.ENTER_GAP:
            gap = self.target_gap
            return gap.target_ids if gap else None
        if abs(action.shift) > self.max_shift_k:
            return None
        return self.shifted(action.shift)

    def footprint_strips_for(self, action) -> Optional[List[int]]:
        """Strips the ego footprint must stay within under ``containment``
        (ENTER_GAP: the whole gap), or None if the action is not available."""
        from sandra.actions import StripLateralAction

        if action == StripLateralAction.ENTER_GAP:
            gap = self.target_gap
            return gap.strip_ids if gap else None
        return self.strips_for(action)

    def complement(self, strip_ids: List[int]) -> List[int]:
        """Strips of the road not in ``strip_ids``."""
        return [i for i in self.strip_ids if i not in strip_ids]

    def available_actions(self) -> list:
        from sandra.actions import StripLateralAction

        return [a for a in StripLateralAction if self.strips_for(a) is not None]


if __name__ == "__main__":
    from sandra.config import PROJECT_ROOT
    from sandra.utility.general import extract_scenario_and_planning_problem
    from sandra.utility.visualization import plot_road_network, plot_scenario

    scenario_paths = [
        "DEU_AachenAseag-1_80_T-99.xml",
        "DEU_AachenBendplatz-1_80_T-19.xml",
        "DEU_AachenFrankenburg-1_2120_T-39.xml",
        "DEU_AachenHeckstrasse-1_30520_T-539.xml",
        "DEU_LocationALower-11_10_T-1.xml",
    ]

    scenario_folder = os.path.join(PROJECT_ROOT, "scenarios")
    scenario, planning_problem = extract_scenario_and_planning_problem(
        scenario_folder + "/" + scenario_paths[-2]
    )
    plot_scenario(scenario, planning_problem)
    road_network = RoadNetwork.from_lanelet_network_and_position(
        scenario.lanelet_network, planning_problem.initial_state.position
    )
    lane_network = EgoLaneNetwork.from_route_planner(
        scenario.lanelet_network, planning_problem, road_network
    )

    plot_road_network(road_network, lane_network)
