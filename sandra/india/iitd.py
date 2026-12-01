"""
IIT Delhi UAV trajectories (Zenodo 10.5281/zenodo.17745347) to CommonRoad.

Processing of one carriageway, in order:

1. ``read_csv``: load a site CSV (``;`` or ``,`` separated, with or without
   the size and angle columns), strip names, convert km/h to m/s.
2. ``split_pieces``: keep the samples inside the carriageway band; each run
   of consecutive in-band samples of a track becomes one *piece* (a vehicle
   that leaves the band and comes back gives two pieces).
3. ``estimate_axis``: road axis by PCA of the positions of the pieces that
   travel along the carriageway; positions are rotated so traffic moves in +x.
4. ``smooth_pieces``: Savitzky–Golay smoothing of x and y per piece
   (default window 15 samples = 1.5 s at 10 Hz, cubic). Speed, heading and
   tangential/lateral acceleration are derivatives of the smoothed
   positions; the heading is held while the speed is below ``v_stop``.
   The first and last ``trim`` samples (default 7 = 0.7 s) of each piece
   are dropped: there the fit is least reliable and the tracker's box is cut
   at the edge of the camera view, which looks like hard braking.
5. ``estimate_road``: road edges from the footprint edges (0.1 % / 99.9 %
   quantiles); the frame is shifted so the right edge is y = 0.
6. ``CarriagewayData.scenario``: for a start time t0, resample every piece on
   the grid t0 + k * dt and build the CommonRoad scenario on a strip map or a
   lane map of the same road, with the ego vehicle's planning problem.
"""

import json
import os
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Tuple

import numpy as np
import pandas as pd
import yaml
from scipy.signal import savgol_filter

from commonroad.common.util import AngleInterval, Interval
from commonroad.geometry.shape import Rectangle
from commonroad.planning.goal import GoalRegion
from commonroad.planning.planning_problem import PlanningProblem, PlanningProblemSet
from commonroad.prediction.prediction import TrajectoryPrediction
from commonroad.scenario.obstacle import DynamicObstacle, ObstacleType
from commonroad.scenario.scenario import Scenario, ScenarioID
from commonroad.scenario.state import CustomState, InitialState
from commonroad.scenario.trajectory import Trajectory

from sandra.india.road import StraightRoad, StripLayout, lane_count

SITES_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "iitd_sites.yaml")

COLUMNS = {
    "Track ID": "track_id",
    "Type": "type",
    "x [m]": "x",
    "y [m]": "y",
    "Speed [km/h]": "speed_kmh",
    "Tan. Acc. [ms-2]": "a_tan_csv",
    "Lat. Acc. [ms-2]": "a_lat_csv",
    "Time [s]": "time",
    "Angle [rad]": "angle_csv",
    "Track Width [m]": "width",
    "Track Length [m]": "length",
}
REQUIRED = ["Track ID", "Type", "x [m]", "y [m]", "Speed [km/h]", "Time [s]"]

OBSTACLE_ID_START = 1000
PLANNING_PROBLEM_ID = 100000


# --------------------------------------------------------------------------- #
# classes
# --------------------------------------------------------------------------- #
@dataclass
class VehicleClass:
    type_name: str
    code: str
    obstacle_type: ObstacleType
    spot_class: Optional[str]
    name: str
    width: float
    length: float
    source: str
    spot_override: Optional[str] = None
    use_class_size: bool = False  # class-map footprint even when the CSV has sizes


@dataclass
class ClassMap:
    classes: Dict[str, VehicleClass]
    dimensions_source: str = "data"

    @classmethod
    def load(cls, path: str) -> "ClassMap":
        with open(path) as handle:
            raw = yaml.safe_load(handle)
        classes = {}
        for type_name, entry in raw["classes"].items():
            classes[type_name] = VehicleClass(
                type_name=type_name,
                code=entry["code"],
                obstacle_type=ObstacleType(entry["obstacle_type"]),
                spot_class=entry.get("spot_class"),
                name=entry.get("name", type_name.lower()),
                width=float(entry["width"]),
                length=float(entry["length"]),
                source=entry.get("source", "data"),
                spot_override=entry.get("spot_override"),
                use_class_size=bool(entry.get("use_class_size", False)),
            )
        source = raw.get("dimensions_source", "data")
        if source not in ("data", "class_map"):
            raise ValueError(f"dimensions_source must be 'data' or 'class_map', not {source!r}")
        return cls(classes, source)

    def get(self, type_name: str) -> VehicleClass:
        try:
            return self.classes[type_name]
        except KeyError:
            raise KeyError(
                f"vehicle type {type_name!r} is not in the class map; add it to class_map.yaml"
            ) from None

    def set_obstacle_type(self, type_name: str, obstacle_type: str):
        self.get(type_name).obstacle_type = ObstacleType(obstacle_type)


# --------------------------------------------------------------------------- #
# loading and preprocessing
# --------------------------------------------------------------------------- #
def read_csv(path: str) -> pd.DataFrame:
    """Read one site CSV into normalised columns (SI units)."""
    with open(path) as handle:
        header = handle.readline()
    sep = ";" if header.count(";") > header.count(",") else ","
    df = pd.read_csv(path, sep=sep, skipinitialspace=True)
    df.columns = [c.strip() for c in df.columns]
    missing = [c for c in REQUIRED if c not in df.columns]
    if missing:
        raise ValueError(f"{path}: missing columns {missing}")
    df = df[[c for c in COLUMNS if c in df.columns]].rename(columns=COLUMNS)
    df["type"] = df["type"].astype(str).str.strip()
    df["speed"] = df["speed_kmh"].astype(float) / 3.6  # km/h -> m/s
    return df.sort_values(["track_id", "time"], kind="stable").reset_index(drop=True)


def assign_dimensions(df: pd.DataFrame, class_map: ClassMap) -> pd.DataFrame:
    """Per-row footprint columns ``w`` and ``l`` (constant per track)."""
    df = df.copy()
    for type_name in df["type"].unique():
        class_map.get(type_name)  # fail early on unknown types
    use_data = class_map.dimensions_source == "data" and {"width", "length"} <= set(df.columns)
    if use_data:
        first = df.groupby("track_id")[["width", "length"]].transform("first")
        df["w"], df["l"] = first["width"].astype(float), first["length"].astype(float)
    else:
        df["w"] = df["type"].map(lambda t: class_map.get(t).width)
        df["l"] = df["type"].map(lambda t: class_map.get(t).length)
    for type_name in df["type"].unique():
        vehicle_class = class_map.get(type_name)
        if use_data and vehicle_class.use_class_size:
            mask = df["type"] == type_name
            df.loc[mask, "w"], df.loc[mask, "l"] = vehicle_class.width, vehicle_class.length
    return df


def split_pieces(df: pd.DataFrame, y_band: Tuple[float, float], max_gap: float = 0.15) -> pd.DataFrame:
    """Samples inside ``y_band`` with a ``piece`` id per contiguous in-band run."""
    inside = df["y"].between(*y_band).to_numpy()
    track = df["track_id"].to_numpy()
    time = df["time"].to_numpy()
    new_track = np.r_[True, track[1:] != track[:-1]]
    gap = np.r_[True, np.diff(time) > max_gap]
    entered = np.r_[inside[0], inside[1:] & ~inside[:-1]]
    starts = inside & (new_track | gap | entered)
    piece = np.cumsum(starts)
    out = df[inside].copy()
    out["piece"] = piece[inside]
    return out.reset_index(drop=True)


def estimate_axis(pieces: pd.DataFrame, direction: int, min_travel: float = 20.0) -> float:
    """Travel-direction angle [rad] of the carriageway in the CSV frame (PCA)."""
    g = pieces.groupby("piece")["x"]
    travel = (g.last() - g.first()) * direction
    along = pieces[pieces["piece"].isin(travel[travel > min_travel].index)]
    if len(along) < 10:
        raise ValueError("too few vehicles travel along the carriageway to estimate its axis")
    xy = along[["x", "y"]].to_numpy()
    _, vectors = np.linalg.eigh(np.cov((xy - xy.mean(0)).T))
    axis = vectors[:, -1]
    if axis[0] * direction < 0:
        axis = -axis
    return float(np.arctan2(axis[1], axis[0]))


def rotate(x: np.ndarray, y: np.ndarray, angle: float) -> Tuple[np.ndarray, np.ndarray]:
    """Coordinates in a frame whose x axis points along ``angle``."""
    c, s = np.cos(angle), np.sin(angle)
    return c * x + s * y, -s * x + c * y


def smooth_track(
    t: np.ndarray,
    x: np.ndarray,
    y: np.ndarray,
    window: int = 15,
    polyorder: int = 3,
    v_stop: float = 0.5,
) -> Optional[Dict[str, np.ndarray]]:
    """Smoothed positions and their derivatives; None if the track is too short."""
    n = len(t)
    w = min(window, n if n % 2 else n - 1)
    if w <= polyorder or n < 5:
        return None
    dt = float(np.median(np.diff(t)))
    xs, ys = savgol_filter(x, w, polyorder), savgol_filter(y, w, polyorder)
    vx = savgol_filter(x, w, polyorder, deriv=1, delta=dt)
    vy = savgol_filter(y, w, polyorder, deriv=1, delta=dt)
    ax = savgol_filter(x, w, polyorder, deriv=2, delta=dt)
    ay = savgol_filter(y, w, polyorder, deriv=2, delta=dt)
    v = np.hypot(vx, vy)
    heading = pd.Series(np.where(v > v_stop, np.arctan2(vy, vx), np.nan))
    heading = heading.ffill().bfill().fillna(0.0).to_numpy()  # hold while (nearly) stopped
    heading = np.unwrap(heading)
    c, s = np.cos(heading), np.sin(heading)
    return {
        "x": xs,
        "y": ys,
        "v": v,
        "heading": heading,
        "a_lon": ax * c + ay * s,
        "a_lat": -ax * s + ay * c,
    }


def smooth_pieces(
    pieces: pd.DataFrame, window: int = 15, polyorder: int = 3, v_stop: float = 0.5, trim: int = 0
) -> pd.DataFrame:
    """Apply ``smooth_track`` to every piece, then drop ``trim`` samples at both ends.

    The ends are dropped because the Savitzky–Golay fit is least reliable there
    and the tracker's box is cut where a vehicle enters or leaves the camera
    view, which shows up as hard braking. Pieces too short are dropped."""
    parts = []
    for _, g in pieces.groupby("piece", sort=True):
        if len(g) < 2 * trim + 5:
            continue
        result = smooth_track(g["time"].to_numpy(), g["x"].to_numpy(), g["y"].to_numpy(), window, polyorder, v_stop)
        if result is None:
            continue
        part = g[["piece", "track_id", "type", "w", "l", "time"]].copy()
        for key, values in result.items():
            part[key] = values
        parts.append(part.iloc[trim:len(part) - trim] if trim else part)
    if not parts:
        raise ValueError("no piece is long enough to smooth")
    return pd.concat(parts, ignore_index=True)


@dataclass
class RoadEstimate:
    x_min: float
    x_max: float
    y_right: float
    y_left: float
    straightness: float  # max deviation [m] of 10 m-bin edges from the global edges

    @property
    def width(self) -> float:
        return self.y_left - self.y_right


def estimate_road(tracks: pd.DataFrame, quantile: float = 0.001, bin_length: float = 10.0) -> RoadEstimate:
    """Road extent from footprint edges, in the rotated frame."""
    low = tracks["y"] - tracks["w"] / 2
    high = tracks["y"] + tracks["w"] / 2
    y_right, y_left = float(low.quantile(quantile)), float(high.quantile(1 - quantile))
    x_min, x_max = float(tracks["x"].quantile(quantile)), float(tracks["x"].quantile(1 - quantile))
    deviation = 0.0
    bins = np.floor((tracks["x"] - x_min) / bin_length)
    for b in range(int(np.ceil((x_max - x_min) / bin_length))):
        mask = (bins == b).to_numpy()
        if mask.sum() < 200:
            continue
        deviation = max(
            deviation,
            abs(float(low[mask].quantile(0.01)) - float(low.quantile(0.01))),
            abs(float(high[mask].quantile(0.99)) - float(high.quantile(0.99))),
        )
    return RoadEstimate(x_min, x_max, y_right, y_left, deviation)


# --------------------------------------------------------------------------- #
# carriageway
# --------------------------------------------------------------------------- #
@dataclass
class CarriagewayData:
    site: str
    carriageway: int
    tracks: pd.DataFrame  # smoothed samples in the road frame (right edge y = 0, start x = 0)
    road: StraightRoad
    axis_angle: float  # travel direction in the CSV frame [rad]
    offset: Tuple[float, float]  # rotated-frame point mapped to the road origin
    straightness: float
    nominal_width: Optional[float] = None
    smoothing: Dict[str, float] = field(default_factory=dict)
    pieces: pd.DataFrame = field(init=False, repr=False)

    def __post_init__(self):
        g = self.tracks.groupby("piece")
        self.pieces = pd.DataFrame({
            "track_id": g["track_id"].first(),
            "type": g["type"].first(),
            "w": g["w"].first(),
            "l": g["l"].first(),
            "t_start": g["time"].min(),
            "t_end": g["time"].max(),
        })
        self._by_piece = {p: d for p, d in self.tracks.groupby("piece", sort=False)}

    @classmethod
    def from_dataframe(
        cls,
        df: pd.DataFrame,
        site: str,
        carriageway: int,
        direction: int,
        y_band: Tuple[float, float],
        class_map: ClassMap,
        road_width: Optional[float] = None,
        nominal_width: Optional[float] = None,
        window: int = 15,
        polyorder: int = 3,
        v_stop: float = 0.5,
        trim: int = 7,
    ) -> "CarriagewayData":
        df = assign_dimensions(df, class_map)
        pieces = split_pieces(df, y_band)
        angle = estimate_axis(pieces, direction)
        pieces["x"], pieces["y"] = rotate(pieces["x"].to_numpy(), pieces["y"].to_numpy(), angle)
        tracks = smooth_pieces(pieces, window, polyorder, v_stop, trim)  # heading is relative to the road axis
        estimate = estimate_road(tracks)
        y_right, width = estimate.y_right, estimate.width
        if road_width is not None:  # keep the estimated centre line
            y_right += (width - road_width) / 2
            width = road_width
        tracks["x"] -= estimate.x_min
        tracks["y"] -= y_right
        road = StraightRoad(width=round(width, 2), length=round(estimate.x_max - estimate.x_min, 2))
        return cls(
            site=site,
            carriageway=carriageway,
            tracks=tracks,
            road=road,
            axis_angle=angle,
            offset=(estimate.x_min, y_right),
            straightness=estimate.straightness,
            nominal_width=nominal_width,
            smoothing={"method": "savgol", "window": window, "polyorder": polyorder, "v_stop": v_stop,
                       "trim_samples": trim},
        )

    # ------------------------------------------------------------------ #
    def states(self, piece: int, t0: float, dt: float, steps: int) -> Dict[int, Dict[str, float]]:
        """States of a piece on the grid t0 + k*dt (k = 0..steps), where recorded."""
        d = self._by_piece[piece]
        t = d["time"].to_numpy()
        grid = t0 + dt * np.arange(steps + 1)
        ks = np.nonzero((grid >= t[0] - 1e-6) & (grid <= t[-1] + 1e-6))[0]
        if ks.size == 0:
            return {}
        tk = np.clip(grid[ks], t[0], t[-1])
        values = {key: np.interp(tk, t, d[key].to_numpy()) for key in ("x", "y", "v", "heading", "a_lon")}
        return {int(k): {key: float(values[key][i]) for key in values} for i, k in enumerate(ks)}

    def active_pieces(self, t0: float, t1: float) -> pd.DataFrame:
        p = self.pieces
        return p[(p["t_start"] <= t1 + 1e-6) & (p["t_end"] >= t0 - 1e-6)]

    def ego_candidates(
        self,
        t0: float,
        dt: float,
        goal_step: int,
        classes: Iterable[str],
        min_speed: float = 1.0,
        edge_margin: float = 0.1,
    ) -> List[int]:
        """Pieces that can be the ego vehicle at t0, ordered by class preference.

        A candidate is recorded from t0 to the goal step, keeps its footprint on
        the road with ``edge_margin`` to both edges, starts at ``min_speed`` or
        faster, and does not overlap any other vehicle at t0."""
        t_goal = t0 + goal_step * dt
        p = self.pieces
        recorded = p[(p["t_start"] <= t0 + 1e-6) & (p["t_end"] >= t_goal - 1e-6)]
        others = self.active_pieces(t0, t0)
        result = []
        for type_name in classes:
            for piece in recorded[recorded["type"] == type_name].index:
                states = self.states(piece, t0, dt, goal_step)
                if len(states) != goal_step + 1 or states[0]["v"] < min_speed:
                    continue
                half_w = p.at[piece, "w"] / 2
                ys = np.array([s["y"] for s in states.values()])
                xs = np.array([s["x"] for s in states.values()])
                if ys.min() - half_w < edge_margin or ys.max() + half_w > self.road.width - edge_margin:
                    continue
                if xs.min() < self.road.x_start or xs.max() > self.road.x_end:
                    continue
                if self._overlaps_at(piece, states[0], others, t0, dt):
                    continue
                result.append(int(piece))
        return result

    def _overlaps_at(self, piece, state, others, t0, dt) -> bool:
        box = _footprint(state, self.pieces.at[piece, "l"], self.pieces.at[piece, "w"])
        for other in others.index:
            if other == piece:
                continue
            s = self.states(other, t0, dt, 0).get(0)
            if s is None:
                continue
            if abs(s["x"] - state["x"]) > 15 or abs(s["y"] - state["y"]) > 6:
                continue
            if box.intersects(_footprint(s, self.pieces.at[other, "l"], self.pieces.at[other, "w"])):
                return True
        return False

    # ------------------------------------------------------------------ #
    def scenario(
        self,
        t0: float,
        ego_piece: int,
        class_map: ClassMap,
        dt: float = 0.2,
        steps: int = 45,
        goal_step: int = 30,
        map_kind: str = "strips",
        strip_width: float = 1.0,
        lane_width: float = 3.5,
        source: str = "IIT Delhi UAV MVT data, Zenodo 10.5281/zenodo.17745347 (CC-BY-4.0)",
    ) -> Tuple[Scenario, PlanningProblemSet, dict]:
        """CommonRoad scenario starting at t0 with ``ego_piece`` as ego vehicle."""
        # recording frame (10 Hz) of t0, counted from 1: CommonRoad prediction ids start at 1
        frame = int(round(t0 / 0.1)) + 1
        scenario_id = ScenarioID(
            country_id="IND",
            map_name=self.site,
            map_id=self.carriageway,
            configuration_id=int(self.pieces.at[ego_piece, "track_id"]),
            obstacle_behavior="T",  # recorded trajectories
            prediction_id=frame,
        )
        scenario = Scenario(dt, scenario_id=scenario_id)
        if map_kind == "strips":
            layout = StripLayout.from_strip_width(self.road, strip_width)
            scenario.add_objects(layout.lanelet_network())
            map_info = {"kind": "strips", "count": layout.count, "strip_width": layout.strip_width,
                        "requested_strip_width": strip_width}
        elif map_kind == "lanes":
            count = lane_count(self.road.width, lane_width)
            scenario.add_objects(self.road.lanelet_network(count))
            map_info = {"kind": "lanes", "count": count, "lane_width": self.road.width / count}
        else:
            raise ValueError(f"unknown map kind {map_kind!r}")

        obstacle_classes, auto_ids, obstacle_tracks = {}, [], {}
        ego_id = None
        active = self.active_pieces(t0, t0 + steps * dt)
        next_id = OBSTACLE_ID_START
        for piece in active.index:
            states = self.states(piece, t0, dt, steps)
            if len(states) < 2:
                continue
            info = self.pieces.loc[piece]
            vehicle_class = class_map.get(info["type"])
            obstacle_id = next_id
            next_id += 1
            scenario.add_objects(_obstacle(obstacle_id, vehicle_class.obstacle_type, info, states))
            obstacle_classes[obstacle_id] = vehicle_class.code
            obstacle_tracks[obstacle_id] = int(info["track_id"])
            if vehicle_class.spot_override == "auto":
                auto_ids.append(obstacle_id)
            if piece == ego_piece:
                ego_id = obstacle_id
        if ego_id is None:
            raise ValueError("ego piece is not active in the scenario window")

        ego_states = self.states(ego_piece, t0, dt, goal_step)
        planning_problem = _planning_problem(ego_states[0], ego_states[goal_step], steps)
        meta = {
            "scenario_id": str(scenario_id),
            "site": self.site,
            "carriageway": self.carriageway,
            "t0": t0,
            "dt": dt,
            "steps": steps,
            "goal_step": goal_step,
            "ego": {"obstacle_id": ego_id, "track_id": int(self.pieces.at[ego_piece, "track_id"]),
                    "class": class_map.get(self.pieces.at[ego_piece, "type"]).code},
            "map": map_info,
            "road": {"width": self.road.width, "length": self.road.length,
                     "nominal_width": self.nominal_width},
            "frame": {"axis_angle": self.axis_angle, "offset": list(self.offset)},
            "smoothing": self.smoothing,
            "dimensions_source": class_map.dimensions_source,
            "obstacle_classes": {str(k): v for k, v in obstacle_classes.items()},
            "obstacle_tracks": {str(k): v for k, v in obstacle_tracks.items()},
            "auto_ids": auto_ids,
            "source": source,
        }
        return scenario, PlanningProblemSet([planning_problem]), meta


def _footprint(state, length, width):
    from shapely.affinity import rotate as shapely_rotate
    from shapely.geometry import box

    rect = box(state["x"] - length / 2, state["y"] - width / 2, state["x"] + length / 2, state["y"] + width / 2)
    return shapely_rotate(rect, state["heading"], origin=(state["x"], state["y"]), use_radians=True)


def _obstacle(obstacle_id, obstacle_type, info, states) -> DynamicObstacle:
    ks = sorted(states)
    first = states[ks[0]]
    initial = InitialState(
        time_step=ks[0],
        position=np.array([first["x"], first["y"]]),
        orientation=first["heading"],
        velocity=first["v"],
        acceleration=first["a_lon"],
        yaw_rate=0.0,
        slip_angle=0.0,
    )
    trajectory_states = [
        CustomState(
            time_step=k,
            position=np.array([states[k]["x"], states[k]["y"]]),
            orientation=states[k]["heading"],
            velocity=states[k]["v"],
            acceleration=states[k]["a_lon"],
        )
        for k in ks[1:]
    ]
    shape = Rectangle(length=float(info["l"]), width=float(info["w"]))
    prediction = TrajectoryPrediction(Trajectory(ks[1], trajectory_states), shape)
    return DynamicObstacle(obstacle_id, obstacle_type, shape, initial, prediction)


def _planning_problem(start, goal, steps) -> PlanningProblem:
    initial = InitialState(
        time_step=0,
        position=np.array([start["x"], start["y"]]),
        orientation=start["heading"],
        velocity=start["v"],
        acceleration=start["a_lon"],
        yaw_rate=0.0,
        slip_angle=0.0,
    )
    # goal region as in the MONA scenarios of the paper: the recorded state
    # at the goal step, 4 m x 3 m, +-2.5 m/s, +-0.2 rad
    goal_state = CustomState(
        time_step=Interval(0, steps),
        position=Rectangle(4.0, 3.0, center=np.array([goal["x"], goal["y"]]), orientation=goal["heading"]),
        velocity=Interval(max(0.0, goal["v"] - 2.5), goal["v"] + 2.5),
        orientation=AngleInterval(goal["heading"] - 0.2, goal["heading"] + 0.2),
    )
    return PlanningProblem(PLANNING_PROBLEM_ID, initial, GoalRegion([goal_state]))


def load_sites(path: str = SITES_FILE) -> dict:
    with open(path) as handle:
        return yaml.safe_load(handle)


def write_meta(path: str, meta: dict):
    with open(path, "w") as handle:
        json.dump(meta, handle, indent=1)
