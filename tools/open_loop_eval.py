"""
Open-loop evaluation on converted IIT Delhi scenarios (Phase 7, Level 1).

The MONA protocol of ``sandra/utility/batch.py`` (one decision per scenario,
the other road users' recorded trajectories as most-likely prediction,
dt = 0.04 s, h = 25, k = 3) on held-out scenarios of
``tools/convert_iitd.py --dt 0.04 --steps 25 --goal-step 25``. Each
scenario exists on a strip map and on a lane map of the same road.

The work is split into three stages, so that the LLM (GPU) and the
verification (CPU) can run at the same time and every stage can resume:

``prepare``  selects the scenarios, writes the prompts of every prompt
             variant and the trajectory labels (no LLM);
``llm``      queries the LLM for every prompt (``--workers`` processes,
             ``--reps`` repetitions of the selected variants);
``verify``   verifies the rankings under every experiment and writes one
             row per (scenario, experiment) with the columns of
             ``experiments/mona_analysis.py`` (Safe_Top1, Safe_TopK,
             Match_Top1, Match_TopK).

Experiments (all most-likely prediction, h = 25):

* ``E0``  lane map, lane prompt and actions, no rules (original SanDRA, as in
          batch_labelling);
* ``E1``  strip map, strip prompt and actions, no rules;
* ``E4``  as E1 with R_IN1-R_IN5 (strict);
* ``E5``  as E4 with rule priority relaxation;
* ``B1``  E5's prompt, top-1 executed without verification (judged by the
          E1/E4 verification of the top-1 pair);
* ``B2``  three distinct random (longitudinal, strip) pairs of the available
          actions, verified as E5;
* ablations on the first ``--ablation-n`` scenarios: ``strip_rules`` (Indian
  rules in the prompt), ``strip_aggressive`` / ``strip_cautious`` (user
  command), each verified as E1 and E4.

Safe_TopK_FS also counts the fail-safe: (decelerate, keep_strips /
follow_lane) verified without rules.

Example:
    python tools/open_loop_eval.py prepare --out results/phase7_open_loop
    python tools/open_loop_eval.py llm --out results/phase7_open_loop --workers 2
    python tools/open_loop_eval.py verify --out results/phase7_open_loop --workers 4
"""

import argparse
import contextlib
import glob
import hashlib
import io
import itertools
import json
import multiprocessing
import os
import random
import time
from types import SimpleNamespace

import numpy as np
import pandas as pd

from sandra.actions import LateralAction, LongitudinalAction, StripLateralAction
from sandra.config import PROJECT_ROOT, SanDRAConfiguration
from sandra.rules import INDIAN_RULES, relaxation_order
from sandra.verifier import VerificationStatus

SITES = ["DEL2", "DEL3", "DEL4", "DEL5", "NDA1", "NDA2"]
SETTING_OF_SITE = {"DEL4": "S1", "DEL5": "S1", "DEL2": "S2", "NDA1": "S2", "NDA2": "S2", "DEL3": "S3"}
LONGITUDINAL = [LongitudinalAction.KEEP, LongitudinalAction.ACCELERATE, LongitudinalAction.DECELERATE]
ROLE = "Don't shift strips too often. "
LANE_ROLE = "Don't change the lanes too often. "
VARIANTS = {
    # name: (map, role, rules in prompt)
    "lane": ("lanes", LANE_ROLE, False),
    "strip": ("strips", ROLE, False),
    "strip_rules": ("strips", ROLE, True),
    "strip_aggressive": ("strips", ROLE + "Drive aggressively. ", False),
    "strip_cautious": ("strips", ROLE + "Drive cautiously. ", False),
}
MAIN_VARIANTS = ["lane", "strip"]
ABLATION_VARIANTS = ["strip_rules", "strip_aggressive", "strip_cautious"]


# ---------------------------------------------------------------------- #
# configuration and selection
def base_config(variant="strip", h=25):
    config = SanDRAConfiguration()
    config.h, config.k = h, 3
    config.use_ollama, config.model_name = True, "qwen3:8b"
    config.ollama_think, config.llm_timeout = False, 90
    if VARIANTS[variant][0] == "strips":
        config.use_strips, config.describer_mode = True, "strip"
        config.rule_set, config.use_rules_in_reach = "india", True
        config.use_rules_in_prompt = VARIANTS[variant][2]
    return config


def select(root, per_site, strip_width="1", dt="0.04"):
    """per_site held-out scenarios per site (evenly spaced in time) that exist on both maps."""
    chosen = []
    for site in SITES:
        paths = sorted(glob.glob(os.path.join(root, site, f"dt{dt}", f"strips-{strip_width}", "*.xml")),
                       key=lambda p: int(p.rsplit("_T-", 1)[1][:-4]))
        paths = [p for p in paths if os.path.exists(lane_path(p))]
        if per_site and len(paths) > per_site:
            index = np.linspace(0, len(paths) - 1, per_site).round().astype(int)
            paths = [paths[i] for i in index]
        chosen += [(site, p) for p in paths]
    return chosen


def lane_path(strip_path):
    directory, name = os.path.split(strip_path)
    return os.path.join(os.path.dirname(directory), "lanes", name)


def scenario_id(path):
    return os.path.basename(path)[:-4]


def interleave(chosen):
    """Site-interleaved order, so that a prefix (ablations, variance) covers every site."""
    by_site = {}
    for site, path in chosen:
        by_site.setdefault(site, []).append(path)
    order = []
    for i in range(max(len(v) for v in by_site.values())):
        order += [(s, by_site[s][i]) for s in SITES if s in by_site and i < len(by_site[s])]
    return order


# ---------------------------------------------------------------------- #
# stage 1: prompts and labels
def describer_for(path, config, role):
    from sandra.utility.general import extract_scenario_and_planning_problem

    scenario, planning_problem = extract_scenario_and_planning_problem(path)
    if config.describer_mode == "strip":
        from sandra.india import set_based
        from sandra.india.describer import StripDescriber

        return StripDescriber(scenario, planning_problem, 0, config, role=role,
                              scenario_meta=set_based.load_meta(path))
    from sandra.india.describer import LaneDescriber  # CommonRoadDescriber that accepts motorcycles

    return LaneDescriber(scenario, planning_problem, 0, config, role=role, scenario_type="highway")


def labels_for(strip_file, lane_file):
    from sandra.india.pipeline import build_pipeline
    from sandra.labeler import StripTrajectoryLabeler, TrajectoryLabeler
    from sandra.utility.general import extract_ego_vehicle

    out = {}
    config = base_config("strip")
    with contextlib.redirect_stdout(io.StringIO()):
        describer, verifier, net = build_pipeline(strip_file, config)
    ego = extract_ego_vehicle(describer.scenario, describer.planning_problem)
    labeler = StripTrajectoryLabeler(config, describer.scenario)
    satisfied = labeler.satisfied_strip_actions(ego, net)
    out["strip_label"] = [labeler.longitudinal_label(ego).value,
                          satisfied[0].value if satisfied else LateralAction.UNKNOWN.value]
    out["strip_satisfied"] = [a.value for a in satisfied]
    out["strip_available"] = [a.value for a in net.available_actions()]
    out["obstacles"] = len(describer.scenario.dynamic_obstacles) - 1
    out["strips"] = len(net.strip_ids)
    out["v0"] = float(describer.planning_problem.initial_state.velocity)

    config = base_config("lane")
    with contextlib.redirect_stdout(io.StringIO()):
        describer, verifier, _ = build_pipeline(lane_file, config)
    ego = extract_ego_vehicle(describer.scenario, describer.planning_problem)
    label = TrajectoryLabeler(config, describer.scenario).label(ego, verifier.ego_lane_network)[0]
    out["lane_label"] = [label[0].value, label[1].value]
    return out


def prepare_one(site, strip_file, variants):
    rows = []
    for variant in variants:
        config = base_config(variant)
        path = strip_file if VARIANTS[variant][0] == "strips" else lane_path(strip_file)
        with contextlib.redirect_stdout(io.StringIO()):
            describer = describer_for(path, config, VARIANTS[variant][1])
            system, user, schema = describer.system_prompt(), describer.user_prompt(), describer.schema()
        rows.append({"scenario": scenario_id(strip_file), "site": site, "variant": variant, "path": path,
                     "system": system, "user": user, "schema": schema,
                     "prompt_sha256": hashlib.sha256((system + user).encode()).hexdigest()[:16]})
    labels = labels_for(strip_file, lane_path(strip_file))
    labels.update(scenario=scenario_id(strip_file), site=site, path=strip_file)
    return {"prompts": rows, "labels": labels}


def _isolated(function, args, timeout=1800):
    """function(*args) in a spawned child: reach-semantic's C++ backend can abort the process."""
    context = multiprocessing.get_context("spawn")
    queue = context.Queue()
    process = context.Process(target=_child, args=(function, args, queue))
    process.start()
    result, start = None, time.time()
    while result is None and (process.is_alive() or not queue.empty()):
        try:
            result = queue.get(timeout=5)
        except Exception:  # queue.Empty
            if time.time() - start > timeout:
                process.kill()
                break
    process.join()
    if result is None:
        return {"error": f"process exited with code {process.exitcode}"}
    return result


def _child(function, args, queue):
    try:
        queue.put(function(*args))
    except Exception as exc:
        queue.put({"error": f"{type(exc).__name__}: {exc}"})


def _pool_map(function, jobs, workers):
    """_isolated(function, job) for every job, ``workers`` at a time, yielding results."""
    from concurrent.futures import ThreadPoolExecutor, as_completed

    with ThreadPoolExecutor(max_workers=workers) as pool:
        futures = {pool.submit(_isolated, function, job): job for job in jobs}
        for future in as_completed(futures):
            yield futures[future], future.result()


def stage_prepare(args):
    os.makedirs(args.out, exist_ok=True)
    chosen = interleave(select(args.scenarios, args.per_site, args.strip_width))
    prompts_file, labels_file = os.path.join(args.out, "prompts.jsonl"), os.path.join(args.out, "labels.jsonl")
    done = set()
    if os.path.exists(labels_file):
        done = {json.loads(line)["scenario"] for line in open(labels_file)}
    jobs = []
    for i, (site, path) in enumerate(chosen):
        if scenario_id(path) in done:
            continue
        variants = MAIN_VARIANTS + (ABLATION_VARIANTS if i < args.ablation_n else [])
        jobs.append((site, path, variants))
    with open(os.path.join(args.out, "scenarios.json"), "w") as handle:
        json.dump([{"index": i, "site": s, "scenario": scenario_id(p), "path": p} for i, (s, p) in enumerate(chosen)],
                  handle, indent=0)
    print(f"{len(chosen)} scenarios, {len(jobs)} to prepare", flush=True)
    n = 0
    for (site, path, _), result in _pool_map(prepare_one, jobs, args.workers):
        n += 1
        if "error" in result:
            with open(os.path.join(args.out, "prepare_errors.jsonl"), "a") as handle:
                handle.write(json.dumps({"scenario": scenario_id(path), "site": site, **result}) + "\n")
            print(f"  {n}/{len(jobs)} {scenario_id(path)} ERROR {result['error']}", flush=True)
            continue
        with open(prompts_file, "a") as handle:
            for row in result["prompts"]:
                handle.write(json.dumps(row) + "\n")
        with open(labels_file, "a") as handle:
            handle.write(json.dumps(result["labels"]) + "\n")
        print(f"  {n}/{len(jobs)} {scenario_id(path)}", flush=True)


# ---------------------------------------------------------------------- #
# stage 2: LLM
def _llm_worker(worker, items, out_file):
    from sandra.llm import get_structured_response_offline

    for item in items:
        config = base_config(item["variant"])
        start = time.perf_counter()
        response, error = None, None
        for _ in range(2):  # one retry on a timeout or invalid JSON
            try:
                with contextlib.redirect_stdout(io.StringIO()):
                    response = get_structured_response_offline(item["user"], item["system"], item["schema"],
                                                               config, timeout=config.llm_timeout)
                error = None
                break
            except Exception as exc:
                error = f"{type(exc).__name__}: {exc}"
        row = {"scenario": item["scenario"], "variant": item["variant"], "rep": item["rep"],
               "response": response, "error": error, "llm_s": time.perf_counter() - start,
               "model": config.model_name, "think": config.ollama_think, "temperature": "model default",
               "prompt_sha256": item["prompt_sha256"], "worker": worker}
        with open(out_file, "a") as handle:
            handle.write(json.dumps(row) + "\n")
        print(f"[w{worker}] {item['scenario']} {item['variant']} rep {item['rep']} "
              f"{row['llm_s']:.1f} s {'ERROR ' + error if error else ''}", flush=True)


def load_responses(out):
    rows = []
    for name in glob.glob(os.path.join(out, "responses_*.jsonl")):
        rows += [json.loads(line) for line in open(name)]
    return rows


def stage_llm(args):
    prompts = [json.loads(line) for line in open(os.path.join(args.out, "prompts.jsonl"))]
    order = {s["scenario"]: s["index"] for s in json.load(open(os.path.join(args.out, "scenarios.json")))}
    done = {(r["scenario"], r["variant"], r["rep"]) for r in load_responses(args.out) if r["error"] is None}
    items = []
    for prompt in prompts:
        reps = args.reps if (prompt["variant"] in args.rep_variants and order[prompt["scenario"]] < args.rep_n) else 1
        for rep in range(reps):
            if (prompt["scenario"], prompt["variant"], rep) not in done:
                items.append({**prompt, "rep": rep})
    # main prompts first, then ablations, then repetitions
    rank = {v: i for i, v in enumerate(MAIN_VARIANTS + ABLATION_VARIANTS)}
    items.sort(key=lambda it: (it["rep"] > 0, it["variant"] not in MAIN_VARIANTS, order[it["scenario"]],
                               rank[it["variant"]]))
    if args.limit:
        items = items[: args.limit]
    print(f"{len(items)} LLM queries", flush=True)
    context = multiprocessing.get_context("spawn")
    processes = []
    for w in range(args.workers):
        process = context.Process(target=_llm_worker, args=(w, items[w:: args.workers],
                                                            os.path.join(args.out, f"responses_{w}.jsonl")))
        process.start()
        processes.append(process)
    for process in processes:
        process.join()


# ---------------------------------------------------------------------- #
# stage 3: verification
def parse_ranking(response, variant):
    from sandra.decider import Decider

    config = base_config(variant)
    holder = SimpleNamespace(config=config)
    holder._lateral_action = lambda value: Decider._lateral_action(holder, value)
    with contextlib.redirect_stdout(io.StringIO()):
        return [list(a) for a in Decider._parse_action_ranking(holder, response)]


class CachedVerifier:
    """verify(pair, rules) with a cache; errors count as UNSAFE (as the decider)."""

    def __init__(self, verifier):
        self.verifier, self.cache, self.seconds = verifier, {}, []

    def __call__(self, pair, rules=()):
        key = (tuple(a.value for a in pair), tuple(r.name for r in rules))
        if key not in self.cache:
            start = time.perf_counter()
            try:
                with contextlib.redirect_stdout(io.StringIO()):
                    status = self.verifier.verify(list(pair), rules=list(rules))
            except Exception:
                status = VerificationStatus.UNSAFE
            self.seconds.append(time.perf_counter() - start)
            self.cache[key] = status == VerificationStatus.SAFE
        return self.cache[key]

    def with_priority(self, candidates, rules=INDIAN_RULES):
        """ReachVerifier.verify_with_priority with the cache: drop rules in
        relaxation_order until a candidate is safe."""
        active, order = list(rules), relaxation_order(list(rules))
        while True:
            safe = [self(c, active) for c in candidates]
            if any(safe) or not active:
                return safe, [r.name for r in rules if r not in active]
            active.remove(next(r for r in order if r in active))


def metrics(ranking, label, safe, fail_safe):
    k = len(ranking)
    match = [tuple(a.value for a in pair) == tuple(label) for pair in ranking]
    return {"Safe_Top1": bool(safe[0]), "Safe_TopK": bool(any(safe[:k])),
            "Safe_TopK_FS": bool(any(safe[:k]) or fail_safe), "Match_Top1": bool(match[0]),
            "Match_TopK": bool(any(match)), "safe_rank": next((i for i, s in enumerate(safe) if s), None),
            **{f"Longitudinal_{i + 1}": p[0].value for i, p in enumerate(ranking)},
            **{f"Lateral_{i + 1}": p[1].value for i, p in enumerate(ranking)}}


def label_pair(label, lateral_type):
    try:
        return [LongitudinalAction(label[0]), lateral_type(label[1])]
    except ValueError:
        return None


def verify_one(labels, responses, seed, do_random=True):
    from sandra.india.pipeline import build_pipeline

    scenario, rows = labels["scenario"], []
    base = {"scenario": scenario, "site": labels["site"], "setting": SETTING_OF_SITE[labels["site"]],
            "obstacles": labels["obstacles"], "strips": labels["strips"], "v0": labels["v0"]}

    # E0: lane map, no rules (batch_labelling)
    if any(v == "lane" for v, _ in responses):
        config = base_config("lane")
        start = time.perf_counter()
        with contextlib.redirect_stdout(io.StringIO()):
            _, verifier, _ = build_pipeline(lane_path(labels["path"]), config)
        build_s = time.perf_counter() - start
        verify = CachedVerifier(verifier)
        fail_safe = verify([LongitudinalAction.DECELERATE, LateralAction.FOLLOW_LANE])
        lpair = label_pair(labels["lane_label"], LateralAction)
        label_safe = verify(lpair) if lpair and LateralAction.UNKNOWN not in lpair else None
        for (variant, rep), (ranking, llm_s) in responses.items():
            if variant != "lane":
                continue
            safe = [verify(pair) for pair in ranking]
            rows.append({**base, "experiment": "E0", "variant": variant, "rep": rep, "llm_s": llm_s,
                         "label": "|".join(labels["lane_label"]), "label_safe": label_safe,
                         **metrics(ranking, labels["lane_label"], safe, fail_safe), "build_s": build_s,
                         "verify_s": float(np.mean(verify.seconds)) if verify.seconds else None})

    # strip map
    config = base_config("strip")
    start = time.perf_counter()
    with contextlib.redirect_stdout(io.StringIO()):
        _, verifier, net = build_pipeline(labels["path"], config)
    build_s = time.perf_counter() - start
    verify = CachedVerifier(verifier)
    fail_safe = verify([LongitudinalAction.DECELERATE, StripLateralAction.KEEP_STRIPS])
    spair = label_pair(labels["strip_label"], StripLateralAction)
    label_safe = verify(spair) if spair else None
    label_safe_rules = verify(spair, INDIAN_RULES) if spair else None
    strip_label = labels["strip_label"]
    extra = {"label": "|".join(strip_label), "label_safe": label_safe, "label_safe_rules": label_safe_rules}

    def strict_and_priority(ranking):
        plain = [verify(pair) for pair in ranking]
        strict = [verify(pair, INDIAN_RULES) for pair in ranking]
        relaxed, dropped = verify.with_priority(ranking)
        return plain, strict, relaxed, dropped

    for (variant, rep), (ranking, llm_s) in responses.items():
        if variant == "lane":
            continue
        common = {**base, "variant": variant, "rep": rep, "llm_s": llm_s, "build_s": build_s, **extra}
        plain, strict, relaxed, dropped = strict_and_priority(ranking)
        if variant == "strip":
            rows.append({**common, "experiment": "E1", **metrics(ranking, strip_label, plain, fail_safe)})
            rows.append({**common, "experiment": "E4", **metrics(ranking, strip_label, strict, fail_safe)})
            rows.append({**common, "experiment": "E5", **metrics(ranking, strip_label, relaxed, fail_safe),
                         "dropped_rules": ";".join(dropped), "rules_kept": 5 - len(dropped)})
            # B1: top-1 executed unverified; collision = top-1 unsafe without rules
            rows.append({**common, "experiment": "B1", **metrics(ranking[:1], strip_label, plain[:1], False),
                         "collision": not plain[0], "rule_violation": plain[0] and not strict[0]})
        else:
            rows.append({**common, "experiment": f"A_{variant}_E1", **metrics(ranking, strip_label, plain, fail_safe)})
            rows.append({**common, "experiment": f"A_{variant}_E4",
                         **metrics(ranking, strip_label, strict, fail_safe)})

    # B2: random ranking of the available pairs, verified as E5
    if not do_random:
        return {"rows": rows}
    rng = random.Random(seed)
    pairs = [list(p) for p in itertools.product(LONGITUDINAL, net.available_actions())]
    ranking = rng.sample(pairs, min(3, len(pairs)))
    relaxed, dropped = verify.with_priority(ranking)
    rows.append({**base, "experiment": "B2", "variant": "random", "rep": 0, "llm_s": None, "build_s": build_s,
                 **extra, **metrics(ranking, strip_label, relaxed, fail_safe), "dropped_rules": ";".join(dropped),
                 "rules_kept": 5 - len(dropped), "collision": not verify(ranking[0])})
    verify_s = float(np.mean(verify.seconds)) if verify.seconds else None
    for row in rows:
        if row["experiment"] != "E0":
            row["verify_s"] = verify_s
            row["n_verifications"] = len(verify.seconds)
    return {"rows": rows}


def stage_verify(args):
    labels = {json.loads(line)["scenario"]: json.loads(line) for line in open(os.path.join(args.out, "labels.jsonl"))}
    scenarios = json.load(open(os.path.join(args.out, "scenarios.json")))
    responses = {}
    for r in load_responses(args.out):
        if r["error"] is None:
            responses.setdefault(r["scenario"], {})[(r["variant"], r["rep"])] = r
    # rows go to a JSON-lines file (every row keeps its own keys); open_loop.csv is written from it at the end
    rows_file, out_file = os.path.join(args.out, "open_loop_rows.jsonl"), os.path.join(args.out, "open_loop.csv")
    done, failed = set(), set()
    if os.path.exists(rows_file):
        old = [json.loads(line) for line in open(rows_file)]
        failed = {r["scenario"] for r in old if r["experiment"] == "error"}
        done = {(r["scenario"], r["variant"], int(r["rep"])) for r in old if r["experiment"] != "error"}
    jobs, parse_errors = [], []
    for s in scenarios:
        sid = s["scenario"]
        if sid in failed or sid not in labels or sid not in responses:
            continue
        if args.require and any((v, 0) not in responses[sid] for v in args.require):
            continue
        parsed = {}
        for key, r in responses[sid].items():
            if (sid, key[0], key[1]) in done:
                continue
            try:
                parsed[key] = (parse_ranking(r["response"], key[0]), r["llm_s"])
            except Exception as exc:
                parse_errors.append({"scenario": sid, "variant": key[0], "rep": key[1], "error": str(exc)})
        do_random = (sid, "random", 0) not in done
        if parsed or do_random:
            jobs.append((labels[sid], parsed, s["index"], do_random))
    if parse_errors:
        with open(os.path.join(args.out, "parse_errors.jsonl"), "w") as handle:
            for e in parse_errors:
                handle.write(json.dumps(e) + "\n")
    print(f"{len(jobs)} scenarios to verify, {len(parse_errors)} unparsable responses", flush=True)
    n = 0
    for (lab, _, _, _), result in _pool_map(verify_one, jobs, args.workers):
        n += 1
        if "error" in result:
            rows = [{"scenario": lab["scenario"], "site": lab["site"], "experiment": "error", "error": result["error"]}]
        else:
            rows = result["rows"]
        with open(rows_file, "a") as handle:
            for row in rows:
                handle.write(json.dumps(row, default=lambda v: v.item() if hasattr(v, "item") else str(v)) + "\n")
        print(f"  {n}/{len(jobs)} {lab['scenario']} {'ERROR ' + result['error'] if 'error' in result else ''}",
              flush=True)
    if os.path.exists(rows_file):
        pd.DataFrame([json.loads(line) for line in open(rows_file)]).to_csv(out_file, index=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("stage", choices=["prepare", "llm", "verify"])
    parser.add_argument("--out", default=os.path.join(PROJECT_ROOT, "results", "phase7_open_loop"))
    parser.add_argument("--scenarios", default=os.path.join(PROJECT_ROOT, "data", "scenarios", "india"))
    parser.add_argument("--per-site", type=int, default=50)
    parser.add_argument("--strip-width", default="1")
    parser.add_argument("--ablation-n", type=int, default=100, help="first n scenarios get the ablation prompts")
    parser.add_argument("--reps", type=int, default=3, help="LLM repetitions of --rep-variants")
    parser.add_argument("--rep-variants", nargs="+", default=["strip"])
    parser.add_argument("--rep-n", type=int, default=50, help="first n scenarios are repeated")
    parser.add_argument("--workers", type=int, default=2)
    parser.add_argument("--limit", type=int, default=None, help="llm: at most this many queries")
    parser.add_argument("--require", nargs="*", default=["lane", "strip"],
                        help="verify: only scenarios with responses for these variants")
    args = parser.parse_args()
    {"prepare": stage_prepare, "llm": stage_llm, "verify": stage_verify}[args.stage](args)


if __name__ == "__main__":
    main()
