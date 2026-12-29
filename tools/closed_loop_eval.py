"""
Closed-loop evaluation on converted IIT Delhi scenarios: non-reactive replay
(Phase 7, Level 2; the default) or reactive SUMO traffic (Level 3,
``--traffic sumo``).

The ego vehicle executes SanDRA decisions through
``commonroad-reactive-planner`` (``sandra.commonroad.plan.ReactivePlanner``,
sampling within the driving corridor of the verified action); the other
road users replay their recordings. dt = 0.2 s, 30 decision steps, k = 3,
the 5 last executed actions in the prompt. At every step the scenario is cut
at the current time (the others' recorded states from now on, the ego
vehicle's simulated state as the initial state), the pipeline is built on
it, the LLM ranks the actions, the ranking is verified, the planner plans
in the corridor of the first safe action and the ego vehicle moves by one
step of the planned trajectory. Collisions with the recorded road users are
checked with ``commonroad-drivability-checker``. A collision with a road user
ahead or beside ends the run (at fault); a recorded follower that runs into
the ego vehicle from behind cannot react to it in the replay, so such a hit
is logged (``rear_hit``), the follower is taken out of the replay and the
run goes on (as nuPlan's non-reactive at-fault collisions).

Fail-safe (no ranked action verifies, the LLM fails or the planner finds
no trajectory): the corridor of (decelerate, keep_strips / follow_lane)
without rules, else emergency braking along the road (the footprint kept within
the road edges).

Experiments:

* ``E0``  lane map, lane actions, default SPOT (no rules in the verification: the
          original R_G1 under SPOT only works in highway-env);
* ``E3``  strip map, per-type SPOT, follower responsibility, no rules;
* ``E4``  E3 with R_IN1-R_IN5;
* ``E5``  E4 with rule priority relaxation;
* ``B1``  E5's prompt, top-1 executed without verification (its corridor is
          computed without road users, so the planner gets no safety
          information);
* ``B2``  E5 with three random (longitudinal, strip) pairs instead of the
          LLM ranking.

With ``--traffic sumo`` the other road users start from the recording and are then
driven by SUMO's sublane model (``sandra.india.sumo_traffic``), so they react to the
ego vehicle. Everything else is identical. A rear hit is counted and the follower
removed as in the replay. The states of all road users are written to ``traffic/``
(``tools/render_run.py`` makes a video), and steps on which a road user exceeds the
limits that SPOT assumes are logged (``beyond_limits``).

Set-based experiments use h = 8, as in the paper. Rule robustness of
R_IN1-R_IN5 is monitored on the executed trace (``sandra.india.monitor``)
for every experiment.

Example:
    python tools/closed_loop_eval.py --out results/phase7_closed_loop --experiments E3 E5 --workers 4
"""

import argparse
import contextlib
import copy
import glob
import io
import itertools
import json
import multiprocessing
import os
import random
import shutil
import sys
import time
import traceback

import numpy as np
import pandas as pd

from sandra.actions import LateralAction, LongitudinalAction, StripLateralAction
from sandra.config import PROJECT_ROOT, SanDRAConfiguration
from sandra.verifier import VerificationStatus

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

SETTINGS = {"S1": {"DEL4": 3, "DEL5": 2}, "S2": {"DEL2": 2, "NDA1": 2, "NDA2": 1}, "S3": {"DEL3": 5}}
LONGITUDINAL = [LongitudinalAction.KEEP, LongitudinalAction.ACCELERATE, LongitudinalAction.DECELERATE]
STEPS = 30
HISTORY = 5
EMERGENCY_DECEL = 6.0  # [m/s^2]

EXPERIMENTS = {
    # original SanDRA: lane map, default SPOT. Its R_G1 under set-based prediction (ReachVerifier.parse_traffic_rule)
    # needs highway-env's phantom vehicle 85748 and raises on every other scenario, so the rules are not verified
    # (use_rules_in_reach off, the original default); the monitor still measures R_IN compliance.
    "E0": dict(map="lanes", use_sonia=True, spot_per_type=False, h=8),
    "E3": dict(map="strips", use_sonia=True, spot_per_type=True, h=8, follower_responsible=True),
    "E4": dict(map="strips", use_sonia=True, spot_per_type=True, h=8, follower_responsible=True,
               rule_set="india", use_rules_in_reach=True),
    "E5": dict(map="strips", use_sonia=True, spot_per_type=True, h=8, follower_responsible=True,
               rule_set="india", use_rules_in_reach=True, rule_priority=True),
    "B1": dict(map="strips", use_sonia=True, spot_per_type=True, h=8, follower_responsible=True,
               rule_set="india", use_rules_in_reach=True, rule_priority=True, verify=False),
    "B2": dict(map="strips", use_sonia=True, spot_per_type=True, h=8, follower_responsible=True,
               rule_set="india", use_rules_in_reach=True, rule_priority=True, random_ranking=True),
}


def make_config(experiment):
    spec = dict(EXPERIMENTS[experiment])
    config = SanDRAConfiguration()
    config.k = 3
    config.use_ollama, config.model_name, config.ollama_think, config.llm_timeout = True, "qwen3:8b", False, 90
    if spec.pop("map") == "strips":
        config.use_strips, config.describer_mode = True, "strip"
    spec.pop("verify", None)
    spec.pop("random_ranking", None)
    for key, value in spec.items():
        setattr(config, key, value)
    return config


def select_runs():
    """(setting, site, strip scenario path) for the closed-loop egos: held-out
    scenarios (t0 after the calibration split), evenly spaced in time."""
    from coverage_test import select_scenarios
    from sandra.india.spot_limits import load_limits

    limits = load_limits(os.path.join(PROJECT_ROOT, "data", "calibration", "limits.json"))
    root = os.path.join(PROJECT_ROOT, "data", "scenarios", "india")
    runs = []
    for setting, sites in SETTINGS.items():
        for site, n in sites.items():
            for path, _ in select_scenarios(root, limits, [site], n, "strips-1"):
                runs.append((setting, site, path))
    return runs


def lane_path(strip_path):
    directory, name = os.path.split(strip_path)
    return os.path.join(os.path.dirname(directory), "lanes", name)


# ---------------------------------------------------------------------- #
# scenario at the current time
def _states(obstacle):
    return [obstacle.initial_state] + list(obstacle.prediction.trajectory.state_list)


def cut_scenario(scenario, planning_problem, ego_id, ego_state, t, cv_steps=20):
    """Scenario from time t on with the ego vehicle at ego_state (time 0)."""
    from commonroad.common.util import Interval
    from commonroad.planning.planning_problem import PlanningProblem
    from commonroad.prediction.prediction import TrajectoryPrediction
    from commonroad.scenario.obstacle import DynamicObstacle
    from commonroad.scenario.state import CustomState, InitialState
    from commonroad.scenario.trajectory import Trajectory

    new = copy.deepcopy(scenario)
    for obstacle in list(new.dynamic_obstacles):
        new.remove_obstacle(obstacle)
    for obstacle in scenario.dynamic_obstacles:
        if obstacle.obstacle_id == ego_id:
            continue
        states = [s for s in _states(obstacle) if s.time_step >= t]
        if len(states) < 2:
            continue
        first = states[0]
        initial = InitialState(time_step=first.time_step - t, position=np.array(first.position),
                               orientation=first.orientation, velocity=first.velocity,
                               acceleration=getattr(first, "acceleration", 0.0) or 0.0, yaw_rate=0.0, slip_angle=0.0)
        rest = [CustomState(time_step=s.time_step - t, position=np.array(s.position), orientation=s.orientation,
                            velocity=s.velocity, acceleration=getattr(s, "acceleration", 0.0) or 0.0)
                for s in states[1:]]
        prediction = TrajectoryPrediction(Trajectory(rest[0].time_step, rest), obstacle.obstacle_shape)
        new.add_objects(DynamicObstacle(obstacle.obstacle_id, obstacle.obstacle_type, obstacle.obstacle_shape,
                                        initial, prediction))
    # the ego vehicle, constant velocity (found by extract_ego_vehicle and removed by the verifier)
    ego = scenario.obstacle_by_id(ego_id)
    heading = np.array([np.cos(ego_state["orientation"]), np.sin(ego_state["orientation"])])
    initial = InitialState(time_step=0, position=np.array(ego_state["position"]), orientation=ego_state["orientation"],
                           velocity=ego_state["velocity"], acceleration=ego_state["acceleration"],
                           yaw_rate=ego_state["yaw_rate"], slip_angle=0.0)
    rest = [CustomState(time_step=k, position=np.array(ego_state["position"]) + heading * ego_state["velocity"] * k * scenario.dt,
                        orientation=ego_state["orientation"], velocity=ego_state["velocity"], acceleration=0.0)
            for k in range(1, cv_steps + 1)]
    new.add_objects(DynamicObstacle(ego_id, ego.obstacle_type, ego.obstacle_shape, initial,
                                    TrajectoryPrediction(Trajectory(1, rest), ego.obstacle_shape)))
    goal = copy.deepcopy(planning_problem.goal)
    for state in goal.state_list:
        interval = state.time_step
        state.time_step = Interval(max(0, interval.start - t), max(1, interval.end - t))
    problem = PlanningProblem(planning_problem.planning_problem_id, copy.deepcopy(initial), goal)
    return new, problem


def write_scenario(scenario, problem, path, meta_source):
    from commonroad.common.file_writer import CommonRoadFileWriter, OverwriteExistingFile
    from commonroad.planning.planning_problem import PlanningProblemSet
    from commonroad.scenario.scenario import Tag

    writer = CommonRoadFileWriter(scenario, PlanningProblemSet([problem]), author="tools/closed_loop_eval.py",
                                  affiliation="", source="closed loop", tags={Tag.URBAN})
    with contextlib.redirect_stdout(io.StringIO()):
        writer.write_to_file(path, OverwriteExistingFile.ALWAYS)
    shutil.copyfile(meta_source[:-4] + ".meta.json", path[:-4] + ".meta.json")


# ---------------------------------------------------------------------- #
# one run
class Run:
    def __init__(self, experiment, setting, site, strip_file, rep, out_dir, seed):
        from commonroad.common.file_reader import CommonRoadFileReader
        from commonroad_dc.collision.collision_detection.pycrcc_collision_dispatch import create_collision_checker
        from sandra.india import set_based
        from sandra.india.pipeline import build_pipeline
        from sandra.india.monitor import RuleMonitor
        from sandra.india.rules import load_clearance
        from sandra.utility.general import extract_ego_vehicle

        self.experiment, self.setting, self.site, self.rep = experiment, setting, site, rep
        self.spec = EXPERIMENTS[experiment]
        self.strip_file = strip_file
        self.map_file = strip_file if self.spec["map"] == "strips" else lane_path(strip_file)
        self.name = os.path.basename(strip_file)[:-4]
        self.run_id = f"{experiment}_{self.name}_r{rep}"
        self.work_dir = os.path.join(out_dir, "work", self.run_id)
        os.makedirs(self.work_dir, exist_ok=True)
        self.rng = random.Random(seed)

        with contextlib.redirect_stdout(io.StringIO()):
            scenario, problems = CommonRoadFileReader(self.map_file).open(lanelet_assignment=False)
        self.scenario = scenario
        self.problem = next(iter(problems.planning_problem_dict.values()))
        ego = extract_ego_vehicle(scenario, self.problem)
        self.ego_id, self.ego_shape = ego.obstacle_id, ego.obstacle_shape
        s0 = self.problem.initial_state
        self.ego_state = {"position": np.array(s0.position), "orientation": float(s0.orientation),
                          "velocity": float(s0.velocity), "acceleration": float(getattr(s0, "acceleration", 0.0) or 0),
                          "yaw_rate": 0.0}
        others = copy.deepcopy(scenario)
        others.remove_obstacle(others.obstacle_by_id(self.ego_id))
        self.others = others
        self.collision_checker = create_collision_checker(others)

        # rule monitor in the strip frame of the strip map at t = 0
        config = SanDRAConfiguration()
        config.use_strips = True
        with contextlib.redirect_stdout(io.StringIO()):
            _, _, net = build_pipeline(strip_file, config)
        self.clcs, self.bounds = net.lane.clcs, net.bounds
        classes = set_based.obstacle_classes(scenario, set_based.load_meta(strip_file))
        limits_file = os.path.join(PROJECT_ROOT, config.limits_file)
        self.monitor = RuleMonitor(self.clcs, self.bounds, config, load_clearance(limits_file), classes,
                                   ego_d_min0=net.ego_d[0])
        self.s0 = self.clcs.convert_to_curvilinear_coords(*self.ego_state["position"])[0]
        self.history = []

    # -------------------------------------------------------------- #
    def ego_vertices(self, state=None):
        from sandra.india.monitor import footprint

        state = state or self.ego_state
        return footprint(state["position"], state["orientation"], self.ego_shape.length, self.ego_shape.width)

    def others_at(self, t):
        from sandra.india.monitor import footprint

        out = []
        for obstacle in self.others.dynamic_obstacles:
            state = obstacle.state_at_time(t)
            if state is None:
                continue
            out.append((obstacle.obstacle_id, footprint(state.position, state.orientation,
                                                        obstacle.obstacle_shape.length, obstacle.obstacle_shape.width),
                        float(state.velocity)))
        return out

    def collision(self, t):
        """Collision of the ego footprint with a recorded road user at time t; (collided, at_rear)."""
        from commonroad_dc import pycrcc
        from shapely.geometry import Polygon

        state = self.ego_state
        rect = pycrcc.RectOBB(self.ego_shape.length / 2, self.ego_shape.width / 2, state["orientation"],
                              state["position"][0], state["position"][1])
        if not self.collision_checker.time_slice(t).collide(rect):
            return False, None, []
        ego_poly = Polygon(self.ego_vertices())
        s_ego = self.clcs.convert_to_curvilinear_coords(*state["position"])[0]
        rear, ids = [], []
        for obstacle_id, vertices, _ in self.others_at(t):
            if Polygon(vertices).intersects(ego_poly):
                try:
                    s_other = self.clcs.convert_to_curvilinear_coords(*np.mean(vertices, axis=0))[0]
                except Exception:
                    s_other = s_ego
                rear.append(s_other < s_ego)
                ids.append(obstacle_id)
        return True, bool(rear) and all(rear), ids

    def remove_road_users(self, ids):
        """Take road users out of the replay (a follower that ran into the ego vehicle from behind)."""
        from commonroad_dc.collision.collision_detection.pycrcc_collision_dispatch import create_collision_checker

        for scenario in (self.scenario, self.others):
            for obstacle_id in ids:
                obstacle = scenario.obstacle_by_id(obstacle_id)
                if obstacle is not None:
                    scenario.remove_obstacle(obstacle)
        self.collision_checker = create_collision_checker(self.others)

    def off_road(self):
        from sandra.india.rules import footprint_sd

        sd = footprint_sd(self.clcs, self.ego_vertices())
        return sd is None or sd[2] < self.bounds[0] - 0.05 or sd[3] > self.bounds[-1] + 0.05

    # -------------------------------------------------------------- #
    def decide(self, t, config):
        """One decision: returns the step record and the planned trajectory (or None)."""
        from open_loop_eval import parse_ranking
        from sandra.commonroad.plan import ReactivePlanner
        from sandra.india.pipeline import build_pipeline
        from sandra.llm import get_structured_response_offline

        record = {"t": t}
        scenario, problem = cut_scenario(self.scenario, self.problem, self.ego_id, self.ego_state, t)
        path = os.path.join(self.work_dir, self.name + ".xml")
        write_scenario(scenario, problem, path, self.strip_file)
        start = time.perf_counter()
        with contextlib.redirect_stdout(io.StringIO()):
            describer, verifier, net = build_pipeline(path, config)
            if not config.use_strips:
                from open_loop_eval import describer_for

                describer = describer_for(path, config, "Don't change the lanes too often. ")
        record["build_s"] = time.perf_counter() - start
        record["obstacles"] = len(scenario.dynamic_obstacles) - 1
        lateral_keep = StripLateralAction.KEEP_STRIPS if config.use_strips else LateralAction.FOLLOW_LANE

        # ranking
        ranking, record["llm_s"], record["llm_error"] = None, None, None
        if self.spec.get("random_ranking"):
            pairs = [list(p) for p in itertools.product(LONGITUDINAL, net.available_actions())]
            ranking = self.rng.sample(pairs, min(3, len(pairs)))
        else:
            with contextlib.redirect_stdout(io.StringIO()):
                system = describer.system_prompt(self.history[-HISTORY:] or None)
                user, schema = describer.user_prompt(), describer.schema()
            start = time.perf_counter()
            for _ in range(2):
                try:
                    with contextlib.redirect_stdout(io.StringIO()):
                        response = get_structured_response_offline(user, system, schema, config,
                                                                   timeout=config.llm_timeout)
                    ranking = parse_ranking(response, "strip" if config.use_strips else "lane")
                    record["llm_error"] = None
                    break
                except Exception as exc:
                    record["llm_error"] = f"{type(exc).__name__}: {exc}"[:200]
            record["llm_s"] = time.perf_counter() - start
        if ranking:
            for i, (lo, la) in enumerate(ranking):
                record[f"rank{i + 1}"] = f"{lo.value}|{la.value}"

        # verification
        chosen, rules, verified_id, dropped = None, None, None, []
        start = time.perf_counter()
        with contextlib.redirect_stdout(io.StringIO()):
            if ranking and self.spec.get("verify", True) is False:
                chosen, verified_id = ranking[0], 0
            elif ranking and config.rule_priority:
                result = verifier.verify_with_priority([list(a) for a in ranking])
                safe = [i for i, s in enumerate(result["statuses"]) if s == VerificationStatus.SAFE]
                dropped = result["dropped"]
                if safe:
                    verified_id, chosen, rules = safe[0], ranking[safe[0]], list(result["active"])
            elif ranking:
                for i, action in enumerate(ranking):
                    try:
                        status = verifier.verify(list(action))
                    except Exception:
                        continue
                    if status == VerificationStatus.SAFE:
                        verified_id, chosen = i, action
                        break
        record["verify_s"] = time.perf_counter() - start
        if verifier.spot_log:
            record["spot_s"] = verifier.spot_log.get("spot_seconds")
        record["verified_id"] = verified_id
        record["dropped_rules"] = ";".join(dropped)
        record["fail_safe"] = chosen is None

        # corridor and planning
        if config.length != self.ego_shape.length:
            config.length, config.width = self.ego_shape.length, self.ego_shape.width
        trajectory, start = None, time.perf_counter()
        self.plan_error = None
        if chosen is not None:
            if self.spec.get("verify", True) is False:
                trajectory = self._plan_unverified(scenario, problem, path, config, chosen)
            else:
                trajectory = self._plan(verifier, problem, config, chosen, rules)
            record["planner_failed"] = trajectory is None
            record["plan_error"] = self.plan_error
        if trajectory is None:  # fail-safe
            record["fail_safe"] = True
            fallback = [LongitudinalAction.DECELERATE, lateral_keep]
            if self.spec.get("verify", True) is False:
                trajectory = self._plan_unverified(scenario, problem, path, config, fallback)
            else:
                trajectory = self._plan(verifier, problem, config, fallback, [], check=True)
            record["executed"] = f"{fallback[0].value}|{fallback[1].value}"
            if trajectory is None:
                record["emergency_brake"] = True
            self.history.append(fallback)
        else:
            record["executed"] = f"{chosen[0].value}|{chosen[1].value}"
            self.history.append(list(chosen))
        record["plan_s"] = time.perf_counter() - start
        return record, trajectory

    def _plan(self, verifier, problem, config, action, rules, check=False):
        from sandra.commonroad.plan import ReactivePlanner

        try:
            with contextlib.redirect_stdout(io.StringIO()):
                status = verifier.verify(list(action), rules=rules)
                if status != VerificationStatus.SAFE:
                    self.plan_error = "re-verification unsafe"
                    return None
                corridor = verifier.extract_corridor()
                # the corridor keeps the ego vehicle clear of the predicted occupancies; the planner's own
                # collision check against set-based occupancies rejects samples inside the corridor
                planner = ReactivePlanner(config, self._empty_scenario(), copy.deepcopy(problem))
                planner.reset(verifier.reach_config.planning.CLCS)
                # the planner's worker processes cannot pickle the corridor's reach nodes
                planner.planner.config.debug.multiproc = False
                # its standstill check looks 10 steps ahead, beyond a horizon of h = 8
                planner.planner._standstill_lookahead = min(planner.planner._standstill_lookahead, config.h)
                trajectory = planner.plan(corridor)
            if trajectory is None or len(trajectory.state_list) < 2:
                self.plan_error = "planner found no trajectory"
                return None
            # the planner's states are at the rear axle; the simulation uses the vehicle centre
            wb_rear = planner.planner.vehicle_params.wb_rear_axle
            return [state.shift_positions_to_center(wb_rear) for state in trajectory.state_list]
        except Exception as exc:
            self.plan_error = f"{type(exc).__name__}: {exc} | " + traceback.format_exc()[-600:]
            return None

    def _empty_scenario(self):
        if not hasattr(self, "_empty"):
            self._empty = copy.deepcopy(self.others)
            for obstacle in list(self._empty.dynamic_obstacles):
                self._empty.remove_obstacle(obstacle)
        return self._empty

    def _plan_unverified(self, scenario, problem, path, config, action):
        """B1: the action's corridor without road users (no safety information)."""
        from sandra.india.pipeline import build_pipeline

        free = copy.deepcopy(scenario)
        for obstacle in list(free.dynamic_obstacles):
            if obstacle.obstacle_id != self.ego_id:
                free.remove_obstacle(obstacle)
        free_dir = os.path.join(self.work_dir, "free")
        os.makedirs(free_dir, exist_ok=True)
        free_path = os.path.join(free_dir, self.name + ".xml")
        write_scenario(free, problem, free_path, self.strip_file)
        free_config = copy.deepcopy(config)
        free_config.use_sonia, free_config.follower_responsible = False, False
        free_config.rule_set, free_config.use_rules_in_reach = "interstate", False
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                _, verifier, _ = build_pipeline(free_path, free_config)
        except Exception:
            return None
        return self._plan(verifier, problem, free_config, action, [])

    def emergency_brake(self):
        """One step of emergency braking along the road, the footprint kept within the road edges."""
        state = self.ego_state
        dt = self.scenario.dt
        v = max(state["velocity"] - EMERGENCY_DECEL * dt, 0.0)
        distance = (state["velocity"] + v) / 2 * dt
        try:
            s, d = self.clcs.convert_to_curvilinear_coords(*state["position"])
            margin = self.ego_shape.width / 2 + 0.02
            d = float(np.clip(d, self.bounds[0] + margin, self.bounds[-1] - margin))
            position = np.asarray(self.clcs.convert_to_cartesian_coords(s + distance, d))
            ahead = np.asarray(self.clcs.convert_to_cartesian_coords(s + distance + 1.0, d))
            orientation = float(np.arctan2(*(ahead - position)[::-1]))
        except Exception:  # outside the projection domain: straight on
            heading = np.array([np.cos(state["orientation"]), np.sin(state["orientation"])])
            position, orientation = state["position"] + heading * distance, state["orientation"]
        return {"position": position, "orientation": orientation, "velocity": v,
                "acceleration": -EMERGENCY_DECEL if state["velocity"] > 0 else 0.0, "yaw_rate": 0.0}

    def advance_traffic(self, t, ego_before, record):
        """Move the other road users to t + 1 (the replay needs nothing)."""

    def close(self):
        pass

    def run(self, steps_file, steps=STEPS):
        records = []
        collided = False
        for t in range(steps):
            config = make_config(self.experiment)
            try:
                record, trajectory = self.decide(t, config)
            except Exception as exc:
                record, trajectory = {"t": t, "step_error": f"{type(exc).__name__}: {exc}"[:300],
                                      "fail_safe": True}, None
            ego_before = self.ego_state
            if trajectory is not None:
                s = trajectory[1]
                self.ego_state = {"position": np.array(s.position), "orientation": float(s.orientation),
                                  "velocity": float(s.velocity),
                                  "acceleration": float(getattr(s, "acceleration", 0.0) or 0.0),
                                  "yaw_rate": float(getattr(s, "yaw_rate", 0.0) or 0.0)}
            else:
                record["emergency_brake"] = True
                self.ego_state = self.emergency_brake()
            self.advance_traffic(t, ego_before, record)
            # evaluation at t + 1
            collided, at_rear, hit_ids = self.collision(t + 1)
            robustness = self.monitor.robustness(self.ego_vertices(), self.ego_state["velocity"], self.others_at(t + 1))
            s = self.clcs.convert_to_curvilinear_coords(*self.ego_state["position"])[0]
            record.update(run_id=self.run_id, experiment=self.experiment, setting=self.setting, site=self.site,
                          scenario=self.name, rep=self.rep, collision=collided, collision_at_rear=at_rear,
                          off_road=self.off_road(), v=self.ego_state["velocity"], distance=s - self.s0,
                          **{f"rob_{k}": v for k, v in robustness.items()})
            # non-reactive replay: a recorded follower that hits the ego vehicle from behind is not the
            # ego vehicle's fault; it is logged, taken out of the replay and the run goes on. A collision
            # with a road user ahead or beside (at fault) ends the run.
            record["rear_hit"] = bool(collided and at_rear)
            record["collision"] = bool(collided and not at_rear)
            record["hit_ids"] = ";".join(map(str, hit_ids))
            records.append(record)
            with open(steps_file, "a") as handle:
                handle.write(json.dumps(record, default=float) + "\n")
            if record["collision"]:
                break
            if record["rear_hit"]:
                self.remove_road_users(hit_ids)
        shutil.rmtree(self.work_dir, ignore_errors=True)
        return records


class ReactiveRun(Run):
    """Level 3: SUMO drives the other road users. self.scenario / self.others hold their current states."""

    def __init__(self, experiment, setting, site, strip_file, rep, out_dir, seed):
        from sandra.india import set_based
        from sandra.india.spot_limits import load_limits
        from sandra.india.sumo_traffic import SumoTraffic

        super().__init__(experiment, setting, site, strip_file, rep, out_dir, seed)
        self.ego_obstacle = self.scenario.obstacle_by_id(self.ego_id)
        limits = load_limits(os.path.join(PROJECT_ROOT, SanDRAConfiguration().limits_file))
        classes = set_based.obstacle_classes(self.scenario, set_based.load_meta(strip_file))
        self.template = self.scenario
        self.traffic = SumoTraffic(self.scenario, classes, limits, os.path.join(self.work_dir, "sumo"), self.ego_id,
                                   seed=rep)
        os.makedirs(os.path.join(out_dir, "traffic"), exist_ok=True)
        self.traffic_file = os.path.join(out_dir, "traffic", f"{self.run_id}.jsonl")
        with open(self.traffic_file, "w") as handle:
            handle.write(json.dumps({
                "run_id": self.run_id, "dt": self.scenario.dt, "length": float(self.traffic.frame.length),
                "width": float(self.traffic.frame.width), "bounds": [float(b) for b in self.bounds],
                "ego": [self.ego_shape.length, self.ego_shape.width],
                "users": {k: [classes.get(int(k), "Car"), v.length, v.width]
                          for k, v in self.traffic.shapes.items() if k != "ego"}}) + "\n")
        self._sync(0)
        self._log(0, {})

    def _sync(self, t):
        from commonroad_dc.collision.collision_detection.pycrcc_collision_dispatch import create_collision_checker

        self.others = self.traffic.snapshot(self.template, t)
        self.scenario = copy.deepcopy(self.others)
        self.scenario.add_objects(copy.deepcopy(self.ego_obstacle))
        self.collision_checker = create_collision_checker(self.others)

    def _log(self, t, record):
        s, d = self.traffic.frame.to_road(self.ego_state["position"])
        row = {"t": t, "ego": [float(s), float(d), self.ego_state["orientation"] - self.traffic.frame.angle,
                               self.ego_state["velocity"]],
               "executed": record.get("executed"), "fail_safe": record.get("fail_safe"), "users": self.traffic.record()}
        with open(self.traffic_file, "a") as handle:
            handle.write(json.dumps(row) + "\n")

    def advance_traffic(self, t, ego_before, record):
        self.traffic.step(ego_before, self.ego_state)
        record["beyond_limits"] = {str(k): v for k, v in self.traffic.limit_violations().items()}
        record["road_users"] = len(self.traffic.states)
        self._sync(t + 1)
        self._log(t + 1, record)

    def remove_road_users(self, ids):
        super().remove_road_users(ids)
        for obstacle_id in ids:
            self.traffic.remove(obstacle_id)

    def close(self):
        self.traffic.close()


def _run_job(experiment, setting, site, path, rep, out_dir, seed, steps_file, steps=STEPS, traffic="replay"):
    run = (ReactiveRun if traffic == "sumo" else Run)(experiment, setting, site, path, rep, out_dir, seed)
    try:
        records = run.run(steps_file, steps)
    finally:
        run.close()
    return {"run_id": run.run_id, "steps": len(records), "collision": any(r["collision"] for r in records)}


def _child(args, queue):
    try:
        queue.put(_run_job(*args))
    except Exception as exc:
        queue.put({"error": f"{type(exc).__name__}: {exc}", "trace": traceback.format_exc()[-1500:]})


def run_isolated(args, timeout=4 * 3600):
    context = multiprocessing.get_context("spawn")
    queue = context.Queue()
    process = context.Process(target=_child, args=(args, queue))
    process.start()
    result, start = None, time.time()
    while result is None and (process.is_alive() or not queue.empty()):
        try:
            result = queue.get(timeout=5)
        except Exception:
            if time.time() - start > timeout:
                process.kill()
                break
    process.join()
    return result or {"error": f"process exited with code {process.exitcode}"}


def main():
    from concurrent.futures import ThreadPoolExecutor, as_completed

    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--out", default=None, help="default: results/phase7_closed_loop (replay), "
                                                    "results/level3_sumo (sumo)")
    parser.add_argument("--traffic", choices=["replay", "sumo"], default="replay")
    parser.add_argument("--sites", nargs="+", default=None, help="only these sites of the settings")
    parser.add_argument("--experiments", nargs="+", default=["E3", "E5", "E0", "B1"], choices=list(EXPERIMENTS))
    parser.add_argument("--settings", nargs="+", default=list(SETTINGS))
    parser.add_argument("--reps", type=int, default=1)
    parser.add_argument("--max-runs", type=int, default=None, help="per experiment")
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--steps", type=int, default=STEPS, help="decision steps per run (testing)")
    args = parser.parse_args()

    if args.out is None:
        name = "level3_sumo" if args.traffic == "sumo" else "phase7_closed_loop"
        args.out = os.path.join(PROJECT_ROOT, "results", name)
    os.makedirs(os.path.join(args.out, "steps"), exist_ok=True)
    runs = [r for r in select_runs() if r[0] in args.settings and (args.sites is None or r[1] in args.sites)]
    if args.max_runs:
        runs = runs[: args.max_runs]
    runs_file = os.path.join(args.out, "runs.jsonl")
    done = set()
    if os.path.exists(runs_file):
        done = {json.loads(line)["run_id"] for line in open(runs_file)}
    jobs = []
    # interleave the experiments, so that partial results cover all of them
    for (i, (setting, site, path)), rep in itertools.product(enumerate(runs), range(args.reps)):
        for experiment in args.experiments:
            run_id = f"{experiment}_{os.path.basename(path)[:-4]}_r{rep}"
            if run_id in done:
                continue
            steps_file = os.path.join(args.out, "steps", f"{run_id}.jsonl")
            if os.path.exists(steps_file):
                os.remove(steps_file)  # an interrupted run starts again
            jobs.append((experiment, setting, site, path, rep, args.out, 1000 * i + rep, steps_file, args.steps,
                         args.traffic))
    print(f"{len(jobs)} runs", flush=True)
    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        futures = {pool.submit(run_isolated, job): job for job in jobs}
        for n, future in enumerate(as_completed(futures), 1):
            job, result = futures[future], future.result()
            run_id = f"{job[0]}_{os.path.basename(job[3])[:-4]}_r{job[4]}"
            result.setdefault("run_id", run_id)
            result.update(experiment=job[0], setting=job[1], site=job[2], scenario=os.path.basename(job[3])[:-4],
                          rep=job[4], finished=time.strftime("%I:%M %p"))
            with open(runs_file, "a") as handle:
                handle.write(json.dumps(result) + "\n")
            print(f"  {n}/{len(jobs)} {run_id} {json.dumps({k: result.get(k) for k in ('steps', 'collision', 'error')})}",
                  flush=True)


if __name__ == "__main__":
    main()
