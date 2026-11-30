"""
Run a subset of the highway-env experiment grid of ``highwayenv_run.py``.

Each run is configured exactly as in ``highwayenv_run.py`` (same seeds,
prediction settings and save-folder names); this tool only lets the model,
scenario settings and rule options be chosen from the command line, and
writes every run below ``--out/<seed>/`` so that the scripts in
``experiments/`` can read the results with ``base_dir = --out``.

Runs recorded as done in ``--out/batch_log.jsonl`` are skipped, so an
interrupted batch can be restarted with the same command. The folder of an
unfinished run is renamed to ``<folder>.incomplete-<time>`` before it is
run again, because ``Decider`` appends to an existing ``evaluation.csv``.

Example (Phase 0, Table IV setting 1 with the local model):
    python tools/run_highenv_batch.py --ollama qwen3:8b --no-think \
        --settings 4:2.0 --rules off both --out outputs/highenv
"""

import argparse
import itertools
import json
import os
import time
import traceback

import matplotlib

matplotlib.use("Agg")

from sandra.config import SanDRAConfiguration
from sandra.highenv.decider import HighEnvDecider

SEEDS = [5838, 2421, 7294, 9650, 4176, 6382, 8765, 1348, 4213, 2572]
# rule options: (use_rules_in_prompt, use_rules_in_reach)
RULES = {"off": (False, False), "prompt": (True, False), "reach": (False, True), "both": (True, True)}


def parse_setting(text):
    lanes, density = text.split(":")
    return int(lanes), float(density)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--ollama", metavar="MODEL", help="use a local Ollama model")
    parser.add_argument("--no-think", action="store_true", help="disable model reasoning")
    parser.add_argument("--timeout", type=float, default=None, help="LLM timeout [s]")
    parser.add_argument("--seeds", type=int, nargs="+", default=SEEDS)
    parser.add_argument("--settings", type=parse_setting, nargs="+", default=[(4, 2.0)],
                        help="lanes:density pairs, e.g. 4:2.0 4:3.0 5:3.0")
    parser.add_argument("--pred", nargs="+", default=["set-based", "most-likely"],
                        choices=["set-based", "most-likely"])
    parser.add_argument("--rules", nargs="+", default=["off", "both"], choices=sorted(RULES))
    parser.add_argument("--duration", type=float, default=None,
                        help="override highway_env.duration (number of decision steps)")
    parser.add_argument("--out", default="outputs/highenv")
    args = parser.parse_args()

    log_path = os.path.join(args.out, "batch_log.jsonl")
    os.makedirs(args.out, exist_ok=True)
    done = set()
    if os.path.exists(log_path):
        with open(log_path) as handle:
            for line in handle:
                entry = json.loads(line)
                if entry.get("status") == "done":
                    done.add(entry["save_path"])

    for seed, rules, pred, (lanes, density) in itertools.product(
        args.seeds, args.rules, args.pred, args.settings
    ):
        config = SanDRAConfiguration()
        if args.ollama:
            config.use_ollama = True
            config.model_name = args.ollama
        if args.no_think:
            config.ollama_think = False
        if args.timeout is not None:
            config.llm_timeout = args.timeout
        config.use_rules_in_prompt, config.use_rules_in_reach = RULES[rules]
        config.visualize_reach = False
        if pred == "set-based":
            config.use_sonia = True
            config.h = 8
        else:
            config.use_sonia = False
            config.h = 15
        config.highway_env.lanes_count = lanes
        config.highway_env.vehicles_density = density
        config.highway_env.seeds = [seed]
        if args.duration is not None:
            config.highway_env.duration = args.duration

        folder = config.highway_env.get_save_folder(
            config.model_name, seed, config.use_sonia,
            config.use_rules_in_prompt, config.use_rules_in_reach,
        )
        save_path = os.path.join(args.out, str(seed), folder)
        label = f"seed={seed} rules={rules} pred={pred} lanes={lanes} density={density}"
        if save_path in done:
            print(f"=== Skipping finished run {label}", flush=True)
            continue
        if os.path.exists(save_path):
            os.rename(save_path, f"{save_path}.incomplete-{int(time.time())}")

        print(f"=== Running {label}", flush=True)
        start = time.time()
        entry = {"seed": seed, "rules": rules, "pred": pred, "lanes": lanes,
                 "density": density, "save_path": save_path}
        try:
            decider = HighEnvDecider.configure(config=config, save_path=save_path)
            decider.run()
            entry.update(status="done", steps=decider.time_step)
        except Exception as exc:  # keep going; the failure is logged
            traceback.print_exc()
            entry.update(status="error", error=f"{type(exc).__name__}: {exc}")
        entry["seconds"] = round(time.time() - start, 1)
        with open(log_path, "a") as handle:
            handle.write(json.dumps(entry) + "\n")
        print(f"=== {entry['status']} {label} in {entry['seconds']} s", flush=True)


if __name__ == "__main__":
    main()
