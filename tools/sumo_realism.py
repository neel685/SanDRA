"""
Realism of the SUMO traffic (Level 3): choose its driver parameters and check them.

SUMO drives every road user, the ego vehicle included, from the recorded start of a
converted scenario; the result is compared with the recording over the same 8.8 s.
No LLM and no verifier are involved.

``tune``  random search over ``TrafficParams`` on the calibration split;
``check`` the chosen parameters (and SUMO's untuned ones) on held-out scenarios.

Score: mean over speed, longitudinal acceleration, gap to the leader, lateral gap to
neighbours and lateral speed of the Wasserstein distance between the simulated and the
recorded distribution, divided by the recorded standard deviation (0 = identical).
The first second is left out, since both start from the same states.

The desired speeds come from the recording itself (see ``sumo_traffic``), so the speed
distribution is not an independent test.

Example:
    python tools/sumo_realism.py tune --sites DEL4 --scenarios 16 --configs 48
    python tools/sumo_realism.py check --sites DEL4 --scenarios 60
"""

import argparse
import contextlib
import glob
import io
import json
import os
import random
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict

import numpy as np

from sandra.config import PROJECT_ROOT
from sandra.india.sumo_traffic import SumoTraffic, TrafficParams

LIMITS = os.path.join(PROJECT_ROOT, "data", "calibration", "limits.json")
QUANTITIES = ["speed", "accel", "gap_lon", "gap_lat", "speed_lat"]
SKIP = 5  # steps
GRID = {"tau": [0.2, 0.3, 0.5, 0.8, 1.2], "min_gap": [0.3, 0.5, 1.0], "gap_lat_factor": [0.25, 0.5, 1.0],
        "sigma": [0.0, 0.2, 0.5], "speed_factor": [1.0, 1.05, 1.15], "pushy": [0.0, 0.3, 0.6, 1.0],
        "speed_gain": [0.5, 1.0, 3.0], "max_speed_lat": [0.4, 0.6, 1.0],
        "model": ["Krauss", "IDM", "EIDM", "ACC"]}


def scenario_paths(sites, n, held_out):
    with open(LIMITS) as handle:
        until = json.load(handle)["meta"]["train_until_s"]
    chosen = []
    for site in sites:
        paths = []
        for path in glob.glob(os.path.join(PROJECT_ROOT, "data", "scenarios", "india", site, "dt0.2", "strips-1",
                                           "*.xml")):
            with open(path[:-4] + ".meta.json") as handle:
                t0 = json.load(handle)["t0"]
            # a calibration scenario must also end before the split
            if (t0 >= until[site]) if held_out else (t0 + 9.0 < until[site]):
                paths.append((t0, path))
        paths = [p for _, p in sorted(paths)]
        if len(paths) > n:
            paths = [paths[i] for i in np.linspace(0, len(paths) - 1, n).round().astype(int)]
        chosen += paths
    return chosen


def frame_samples(users):
    """users: rows (s, d, length, width, v, a, v_lat) at one step -> samples per quantity, number of overlaps."""
    u = np.asarray(users, dtype=float)
    out = {"speed": list(u[:, 4]), "accel": list(u[:, 5]), "speed_lat": list(np.abs(u[:, 6])),
           "gap_lon": [], "gap_lat": []}
    gap_lon = np.abs(u[:, None, 0] - u[None, :, 0]) - (u[:, None, 2] + u[None, :, 2]) / 2
    gap_lat = np.abs(u[:, None, 1] - u[None, :, 1]) - (u[:, None, 3] + u[None, :, 3]) / 2
    ahead = u[None, :, 0] > u[:, None, 0]
    for i in range(len(u)):
        leaders = gap_lon[i][ahead[i] & (gap_lat[i] < 0) & (gap_lon[i] >= 0)]
        if len(leaders) and leaders.min() < 40:
            out["gap_lon"].append(leaders.min())
        for side in (u[:, 1] > u[i, 1], u[:, 1] < u[i, 1]):
            beside = gap_lat[i][side & (gap_lon[i] < 0) & (gap_lat[i] >= 0)]
            if len(beside):
                out["gap_lat"].append(beside.min())
    overlaps = int(np.triu((gap_lon < 0) & (gap_lat < 0), 1).sum())
    return out, overlaps


def simulate(job):
    path, params, seed = job
    from commonroad.common.file_reader import CommonRoadFileReader
    from sandra.india import set_based

    with open(LIMITS) as handle:
        limits = json.load(handle)
    with contextlib.redirect_stdout(io.StringIO()):
        scenario, _ = CommonRoadFileReader(path).open()
        classes = set_based.obstacle_classes(scenario, set_based.load_meta(path))
        with tempfile.TemporaryDirectory() as work, SumoTraffic(scenario, classes, limits, work, None, params,
                                                                seed) as traffic:
            obstacles = {o.obstacle_id: o for o in scenario.dynamic_obstacles}
            steps = max(o.prediction.final_time_step for o in obstacles.values())
            result = {side: {q: [] for q in QUANTITIES} for side in ("sim", "rec")}
            result.update(overlaps_sim=0, overlaps_rec=0, violations=0, hard_brakes=0, user_steps=0,
                          errors={10: [], 30: []})
            previous = {}
            for t in range(steps + 1):
                if t:
                    traffic.step()
                rows = {"sim": [], "rec": []}
                positions = {}
                for oid, o in obstacles.items():
                    state = o.state_at_time(t)
                    if state is None or oid in traffic.excluded:
                        previous.pop(oid, None)
                        continue
                    s, d = traffic.frame.to_road(state.position)
                    heading = state.orientation - traffic.frame.angle
                    v = np.array([state.velocity * np.cos(heading), state.velocity * np.sin(heading)])
                    a = (v - previous[oid]) / scenario.dt if oid in previous else np.zeros(2)
                    previous[oid] = v
                    shape = o.obstacle_shape
                    rows["rec"].append((s, d, shape.length, shape.width, v[0], a[0], v[1]))
                    positions[oid] = (s, d)
                for oid, x in traffic.states.items():
                    shape = obstacles[oid].obstacle_shape
                    rows["sim"].append((x.s, x.d, shape.length, shape.width, x.v_lon, x.a_lon, x.v_lat))
                    if t in result["errors"] and oid in positions:
                        result["errors"][t].append((abs(x.s - positions[oid][0]), abs(x.d - positions[oid][1])))
                if t:  # from the first step on: a driver model that finds the recorded gaps unsafe brakes at once
                    result["violations"] += len(traffic.limit_violations())
                    result["hard_brakes"] += sum(x.a_lon < -3.5 for x in traffic.states.values())
                    result["user_steps"] += len(rows["sim"])
                if t < SKIP:
                    continue
                for side in rows:
                    if rows[side]:
                        samples, overlaps = frame_samples(rows[side])
                        result[f"overlaps_{side}"] += overlaps
                        for q in QUANTITIES:
                            result[side][q] += samples[q]
    return result


def summarise(results):
    from scipy.stats import wasserstein_distance

    row = {}
    for q in QUANTITIES:
        sim, rec = (np.concatenate([r[side][q] for r in results]) for side in ("sim", "rec"))
        row[f"{q}_w"] = wasserstein_distance(sim, rec) / rec.std()
        for side, x in (("sim", sim), ("rec", rec)):
            row[f"{q}_{side}"] = [float(v) for v in np.percentile(x, [5, 50, 95])]
    row["score"] = float(np.mean([row[f"{q}_w"] for q in QUANTITIES]))
    row["overlaps_sim"], row["overlaps_rec"] = (sum(r[k] for r in results) for k in ("overlaps_sim", "overlaps_rec"))
    row["violation_rate"] = sum(r["violations"] for r in results) / sum(r["user_steps"] for r in results)
    row["hard_brake_rate"] = sum(r["hard_brakes"] for r in results) / sum(r["user_steps"] for r in results)
    for t in (10, 30):
        errors = np.array([e for r in results for e in r["errors"][t]])
        row[f"error_{t}"] = [float(v) for v in errors.mean(axis=0)]
    return row


def evaluate(configs, paths, workers):
    jobs = [(path, params, 0) for params in configs for path in paths]
    with ProcessPoolExecutor(workers) as pool:
        results = list(pool.map(simulate, jobs, chunksize=4))
    n = len(paths)
    return [summarise(results[i * n: (i + 1) * n]) for i in range(len(configs))]


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("mode", choices=["tune", "check"])
    parser.add_argument("--sites", nargs="+", default=["DEL4"])
    parser.add_argument("--scenarios", type=int, default=16, help="per site")
    parser.add_argument("--configs", type=int, default=48)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--workers", type=int, default=12)
    parser.add_argument("--out", default=None, help="JSON file with the results")
    args = parser.parse_args()

    paths = scenario_paths(args.sites, args.scenarios, held_out=args.mode == "check")
    if args.mode == "tune":
        rng = random.Random(args.seed)
        configs = [TrafficParams()] + [TrafficParams(**{k: rng.choice(v) for k, v in GRID.items()})
                                       for _ in range(args.configs - 1)]
    else:
        # SUMO's own defaults for comparison (tau 1 s, 2.5 m, 0.6 m side gap, sigma 0.5)
        configs = [TrafficParams(), TrafficParams(model="Krauss", tau=1.0, min_gap=2.5, gap_lat_factor=2.0, sigma=0.5,
                                                  speed_factor=1.0, pushy=0.0, speed_gain=1.0, max_speed_lat=1.0)]
    rows = evaluate(configs, paths, args.workers)
    order = np.argsort([r["score"] for r in rows])
    print(f"{len(paths)} scenarios, {len(configs)} parameter sets")
    for i in order[:8]:
        r = rows[i]
        print(f"score {r['score']:.3f} | " + " ".join(f"{q} {r[q + '_w']:.2f}" for q in QUANTITIES)
              + f" | overlaps {r['overlaps_sim']} (rec {r['overlaps_rec']}) | beyond limits {r['violation_rate']:.1%}"
              + f" | brakes > 3.5 m/s2 {r['hard_brake_rate']:.2%}"
              + f" | error 2 s {r['error_10'][0]:.1f}/{r['error_10'][1]:.2f} m, 6 s {r['error_30'][0]:.1f}/"
              + f"{r['error_30'][1]:.2f} m\n    {asdict(configs[i])}")
    best = rows[order[0]]
    print("p5 / p50 / p95       simulated                recorded")
    for q in QUANTITIES:
        sim, rec = (" / ".join(f"{v:6.2f}" for v in best[f"{q}_{side}"]) for side in ("sim", "rec"))
        print(f"  {q:10s} {sim}   {rec}")
    if args.out:
        with open(args.out, "w") as handle:
            json.dump([{"params": asdict(c), **r} for c, r in zip(configs, rows)], handle, indent=1)


if __name__ == "__main__":
    sys.exit(main())
