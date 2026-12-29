"""
Reactive surrounding traffic with SUMO's sublane model (Level 3).

SUMO drives every road user except the ego vehicle; the ego vehicle is placed
by the caller at every step, so the others see it and react to it. Used by
``tools/closed_loop_eval.py --traffic sumo`` in place of the replay.

* Road: the converted sites are straight, so the carriageway is one SUMO edge
  with a single lane as wide as the road, in the frame x = s (along the
  road), y = d (left of the right road edge). With the sublane model road
  users take any lateral position in it and overtake within it. The strips
  are only used by SanDRA (a car does not fit into a 1 m SUMO lane).
* Traffic: every road user starts at its recorded position and speed at its
  recorded time (``insertionChecks``: none at t = 0, collision later).
  From then on its movement is SUMO's. Its desired speed is the highest speed
  of its recording in the scenario times ``speed_factor``.
* Behaviour: acceleration and braking per class from the calibrated limits
  (``data/calibration/limits.json``), lateral gap from the calibrated
  clearances, the rest in ``TrafficParams`` (chosen by
  ``tools/sumo_realism.py`` on the calibration split).
* The emergency deceleration is 6 m/s^2 for every class, more than the p99
  limits that SPOT assumes: physically possible, but outside the verifier's
  model. ``SumoTraffic.limit_violations`` reports every such step.

Needs ``requirements/sumo-optional.txt`` (scripts/setup/07_sumo_optional.sh).
"""

import contextlib
import io
import os
import subprocess
from dataclasses import asdict, dataclass
from typing import Dict, List, Optional
from xml.sax.saxutils import quoteattr

import numpy as np

from sandra.india.rules import clearance

EGO = "ego"
UPSTREAM, DOWNSTREAM = 100.0, 600.0  # road beyond the map, so that nobody stops at its end [m]
SPEED_LIMIT = 40.0  # of the SUMO edge, not binding [m/s]
EMERGENCY_DECEL = 6.0
V_CLASS = {"M2W": "motorcycle", "M3W": "passenger", "Car": "passenger", "LCV": "delivery", "Bus": "bus",
           "HCV": "truck", "Bicycle": "bicycle", "Pedestrian": "bicycle"}
MAX_SPEED_LAT = {"M2W": 1.0, "Bicycle": 0.8, "M3W": 0.8}


@dataclass
class TrafficParams:
    """Defaults: chosen from 160 sets on 16 DEL4 calibration scenarios (tools/sumo_realism.py tune): fewest steps
    beyond the class limits, score within 0.01 of the best."""

    tau: float = 0.3  # desired time headway [s]
    min_gap: float = 0.3  # standstill gap [m]
    gap_lat_factor: float = 1.0  # times the calibrated clearance
    sigma: float = 0.0  # driver imperfection (Krauss, ACC)
    speed_factor: float = 1.05
    pushy: float = 1.0  # lcPushy, encroaching on lateral gaps
    speed_gain: float = 3.0  # lcSpeedGain
    max_speed_lat: float = 0.6  # classes not in MAX_SPEED_LAT [m/s]
    model: str = "IDM"  # SUMO car-following model


@dataclass
class RoadUserState:
    s: float  # centre
    d: float
    angle: float  # to the road axis [rad]
    v_lon: float
    v_lat: float
    a_lon: float
    a_lat: float


class StraightFrame:
    """Rigid frame of a straight carriageway: s along it from its start, d to the left of its right edge."""

    def __init__(self, lanelet_network):
        lanelets = lanelet_network.lanelets
        centre = lanelets[0].center_vertices
        direction = centre[-1] - centre[0]
        self.angle = float(np.arctan2(direction[1], direction[0]))
        c, s = np.cos(self.angle), np.sin(self.angle)
        self.rotation = np.array([[c, s], [-s, c]])  # world -> road
        points = np.vstack([np.vstack([l.left_vertices, l.right_vertices]) for l in lanelets]) @ self.rotation.T
        self.origin = points.min(axis=0)
        self.length, self.width = points.max(axis=0) - self.origin
        for lanelet in lanelets:  # the straight frame would be wrong on a curved road
            d = (lanelet.center_vertices @ self.rotation.T)[:, 1]
            if np.ptp(d) > 0.3:
                raise ValueError(f"lanelet {lanelet.lanelet_id} is not straight ({np.ptp(d):.2f} m)")

    def to_road(self, position):
        return np.asarray(position) @ self.rotation.T - self.origin

    def to_world(self, sd):
        return (np.asarray(sd) + self.origin) @ self.rotation


def _wrap(angle):
    return float((angle + np.pi) % (2 * np.pi) - np.pi)


class SumoTraffic:
    """``ego_id``: road user placed with ``step``; None: SUMO drives everybody (realism check)."""

    def __init__(self, scenario, classes: Dict[int, str], limits: dict, work_dir: str, ego_id: Optional[int] = None,
                 params: Optional[TrafficParams] = None, seed: int = 0, substeps: int = 2):
        self.params = params or TrafficParams()
        self.limits, self.classes = limits, classes
        self.dt, self.substeps = scenario.dt, substeps
        self.frame = StraightFrame(scenario.lanelet_network)
        self.ego_id = ego_id
        self.time_step = 0
        self.excluded: List[int] = []  # road users driving against the road direction
        self.shapes, self._previous = {}, {}
        os.makedirs(work_dir, exist_ok=True)
        self._write_network(work_dir)
        self._write_routes(work_dir, scenario)
        self._start(work_dir, seed)

    # -------------------------------------------------------------- #
    # input files
    def _write_network(self, work_dir):
        nodes, edges, net = (os.path.join(work_dir, n) for n in ("road.nod.xml", "road.edg.xml", "road.net.xml"))
        y, end = self.frame.width / 2, self.frame.length + DOWNSTREAM
        with open(nodes, "w") as handle:
            handle.write(f'<nodes><node id="a" x="{-UPSTREAM}" y="{y}"/><node id="b" x="{end}" y="{y}"/></nodes>')
        with open(edges, "w") as handle:
            handle.write(f'<edges><edge id="road" from="a" to="b" numLanes="1" width="{self.frame.width:.3f}" '
                         f'speed="{SPEED_LIMIT}" spreadType="center"/></edges>')
        subprocess.run(["netconvert", "-n", nodes, "-e", edges, "-o", net, "--offset.disable-normalization", "true",
                        "--no-turnarounds", "true"], check=True, capture_output=True)
        self.net = net

    def _type_attributes(self, code, shape, desired_speed):
        entry = self.limits["classes"].get(code) or {}
        if not entry.get("quantiles"):
            entry = self.limits["classes"]["M3W"]
        q95, q99 = entry["quantiles"]["95"], entry["quantiles"]["99"]
        p = self.params
        return {
            "vClass": V_CLASS.get(code, "passenger"), "length": round(shape.length, 3), "width": round(shape.width, 3),
            "maxSpeed": round(max(desired_speed, 0.1), 3), "speedFactor": 1.0, "speedDev": 0.0,
            "accel": round(q95["a_lon_pos"], 3), "decel": round(q99["a_lon_neg"], 3),
            "emergencyDecel": max(EMERGENCY_DECEL, round(q99["a_lon_neg"], 3)),
            "carFollowModel": p.model, "tau": p.tau, "sigma": p.sigma, "minGap": p.min_gap,
            "minGapLat": round(p.gap_lat_factor * clearance(self.limits["lateral_clearance"], code, 7.5), 3),
            "maxSpeedLat": MAX_SPEED_LAT.get(code, p.max_speed_lat), "lcAccelLat": round(q99["a_lat_abs"], 3),
            "laneChangeModel": "SL2015", "latAlignment": "arbitrary", "lcKeepRight": 0, "lcPushy": p.pushy,
            "lcSpeedGain": p.speed_gain,
        }

    def _write_routes(self, work_dir, scenario):
        types, vehicles = [], []
        for obstacle in scenario.dynamic_obstacles:
            oid, shape = obstacle.obstacle_id, obstacle.obstacle_shape
            states = [obstacle.initial_state] + list(obstacle.prediction.trajectory.state_list)
            first, is_ego = states[0], oid == self.ego_id
            angle = _wrap(first.orientation - self.frame.angle)
            if abs(angle) > np.pi / 2 and not is_ego:
                self.excluded.append(oid)
                continue
            s, d = self.frame.to_road(first.position)
            half = shape.length / 2
            desired = max(float(s_.velocity) for s_ in states) * self.params.speed_factor
            name = EGO if is_ego else str(oid)
            self.shapes[name] = shape
            attributes = self._type_attributes(self.classes.get(oid, "Car"), shape, SPEED_LIMIT if is_ego else desired)
            types.append(f'<vType id="t{name}" ' + " ".join(f"{k}={quoteattr(str(v))}" for k, v in attributes.items())
                         + "/>")
            # SUMO refuses a footprint outside the lane; recorded ones may stick out by some centimetres
            margin = max(self.frame.width / 2 - shape.width / 2, 0.0)
            d = float(np.clip(d + half * np.sin(angle) - self.frame.width / 2, -margin, margin))
            depart = first.time_step * self.dt
            vehicles.append((depart, f'<vehicle id="{name}" type="t{name}" route="r" depart="{depart:.2f}" '
                                     f'departPos="{s + half * np.cos(angle) + UPSTREAM:.3f}" departPosLat="{d:.3f}" '
                                     f'departSpeed="{min(float(first.velocity), max(desired, 0.1)):.3f}" '
                                     f'insertionChecks="{"none" if first.time_step == 0 else "collision"}"/>'))
        self.routes = os.path.join(work_dir, "traffic.rou.xml")
        with open(self.routes, "w") as handle:
            handle.write("<routes>\n" + "\n".join(types) + '\n<route id="r" edges="road"/>\n'
                         + "\n".join(v for _, v in sorted(vehicles, key=lambda v: v[0])) + "\n</routes>\n")

    # -------------------------------------------------------------- #
    def _start(self, work_dir, seed):
        import sumolib
        import traci

        # one lateral resolution fine enough for two-wheelers; collisions are evaluated by the caller
        # (traci.start sleeps 1 s before its first retry, longer than a whole run takes)
        port = sumolib.miscutils.getFreeSocketPort()
        self.process = subprocess.Popen(
            ["sumo", "-n", self.net, "-r", self.routes, "--step-length", str(self.dt / self.substeps),
             "--lateral-resolution", "0.3", "--collision.action", "none", "--time-to-teleport", "-1",
             "--seed", str(seed), "--no-step-log", "true", "--no-warnings", "true",
             "--error-log", os.path.join(work_dir, "sumo.log"), "--remote-port", str(port)],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        with contextlib.redirect_stdout(io.StringIO()):
            self.connection = traci.connect(port, numRetries=400, proc=self.process, waitBetweenRetries=0.05)
        self.connection.simulationStep()  # inserts the road users of t = 0 at their initial states
        if self.ego_id is not None:
            self.connection.vehicle.setSpeedMode(EGO, 0)
            self.connection.vehicle.setLaneChangeMode(EGO, 0)
        self._read()

    def close(self):
        if self.connection is not None:
            self.connection.close()
            self.process.wait(timeout=30)
            self.connection = None

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def _read(self):
        """States of the road users on the map (the ego vehicle excluded)."""
        self.states, velocities = {}, {}
        vehicle = self.connection.vehicle
        for name in vehicle.getIDList():
            if name == EGO:
                continue
            x, y = vehicle.getPosition(name)  # centre of the front bumper
            angle = _wrap(np.pi / 2 - np.radians(vehicle.getAngle(name)))
            half = self.shapes[name].length / 2
            v = np.array([vehicle.getSpeed(name), vehicle.getLateralSpeed(name)])
            before = self._previous.get(name)
            a = (v - before) / self.dt if before is not None else np.zeros(2)
            velocities[name] = v
            state = RoadUserState(x - half * np.cos(angle), y - half * np.sin(angle), angle, *v, *a)
            if -half <= state.s <= self.frame.length + half:
                self.states[int(name)] = state
        self._previous = velocities

    def step(self, ego_before: Optional[dict] = None, ego_after: Optional[dict] = None):
        """Advance by dt; the ego vehicle moves from ego_before to ego_after (dicts with position,
        orientation, velocity)."""
        for k in range(1, self.substeps + 1):
            if self.ego_id is not None:
                w = k / self.substeps
                turn = _wrap(ego_after["orientation"] - ego_before["orientation"])
                angle = _wrap(ego_before["orientation"] + w * turn - self.frame.angle)
                s, d = self.frame.to_road((1 - w) * np.asarray(ego_before["position"])
                                          + w * np.asarray(ego_after["position"]))
                half = self.shapes[EGO].length / 2
                self.connection.vehicle.setSpeed(EGO, (1 - w) * ego_before["velocity"] + w * ego_after["velocity"])
                self.connection.vehicle.moveToXY(EGO, "road", 0, s + half * np.cos(angle), d + half * np.sin(angle),
                                                 90.0 - np.degrees(angle), 2)
            self.connection.simulationStep()
        self.time_step += 1
        self._read()

    def remove(self, obstacle_id: int):
        self.connection.vehicle.remove(str(obstacle_id))
        self.states.pop(obstacle_id, None)

    # -------------------------------------------------------------- #
    def limit_violations(self, tolerance: float = 0.05) -> Dict[int, str]:
        """Road users whose last step exceeds the limits SPOT assumes for their class."""
        out = {}
        for oid, x in self.states.items():
            spot = self.limits["classes"][self.classes.get(oid, "Car")]["spot"]["99"]
            broken = []
            if np.hypot(x.v_lon, x.v_lat) > spot["v_max"] + tolerance:
                broken.append("v")
            if np.hypot(x.a_lon, x.a_lat) > spot["a_max"] + tolerance:
                broken.append("a")
            if x.a_lon < spot.get("a_min_long", -np.inf) - tolerance:
                broken.append("brake")
            if broken:
                out[oid] = "+".join(broken)
        return out

    def snapshot(self, template, t: int, horizon: int = 20):
        """Copy of ``template`` (a scenario) whose road users are SUMO's current ones, with states at t, ...,
        t + horizon at constant velocity. The set-based prediction uses only the state at t."""
        import copy

        from commonroad.prediction.prediction import TrajectoryPrediction
        from commonroad.scenario.obstacle import DynamicObstacle
        from commonroad.scenario.state import CustomState, InitialState
        from commonroad.scenario.trajectory import Trajectory

        types = {o.obstacle_id: o.obstacle_type for o in template.dynamic_obstacles}
        if not hasattr(self, "_types"):
            self._types = types
            self._empty = copy.deepcopy(template)
            for obstacle in list(self._empty.dynamic_obstacles):
                self._empty.remove_obstacle(obstacle)
        scenario = copy.deepcopy(self._empty)
        for oid, x in self.states.items():
            shape = self.shapes[str(oid)]
            position = self.frame.to_world((x.s, x.d))
            step = self.frame.to_world((x.s + x.v_lon * self.dt, x.d + x.v_lat * self.dt)) - position
            orientation, v = _wrap(x.angle + self.frame.angle), float(np.hypot(x.v_lon, x.v_lat))
            initial = InitialState(time_step=t, position=position, orientation=orientation, velocity=v,
                                   acceleration=float(x.a_lon), yaw_rate=0.0, slip_angle=0.0)
            rest = [CustomState(time_step=t + k, position=position + k * step, orientation=orientation, velocity=v,
                                acceleration=0.0) for k in range(1, horizon + 1)]
            scenario.add_objects(DynamicObstacle(oid, self._types[oid], shape, initial,
                                                 TrajectoryPrediction(Trajectory(t + 1, rest), shape)))
        return scenario

    def record(self) -> dict:
        """Serialisable road-user states (for the logs and the video)."""
        return {str(oid): {k: round(float(v), 3) for k, v in asdict(x).items()} for oid, x in self.states.items()}
