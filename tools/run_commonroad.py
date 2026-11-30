"""
Run one SanDRA decision on a single CommonRoad scenario.

The pipeline is the one in ``commonroad_run.py`` (same describer role,
road network and verifier settings); only the scenario selection and the
configuration are taken from the command line, so the original script stays
untouched.

Examples:
    # most-likely prediction, local model
    python tools/run_commonroad.py --scenario DEU_Goeppingen-37_1_T-4 \
        --ollama qwen3:8b --no-think
    # set-based prediction (SPOT), horizon 8 as in the paper
    python tools/run_commonroad.py --scenario DEU_Goeppingen-37_1_T-4 \
        --ollama qwen3:8b --no-think --sonia --horizon 8
"""

import argparse
import json
import os
import sys
import time

import matplotlib

matplotlib.use("Agg")

from sandra.config import PROJECT_ROOT, SanDRAConfiguration
from sandra.decider import Decider

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from golden_output import build_pipeline  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--scenario", default="DEU_Goeppingen-37_1_T-4")
    parser.add_argument("--scenario-dir", default=os.path.join(PROJECT_ROOT, "scenarios"))
    parser.add_argument("--ollama", metavar="MODEL", help="use a local Ollama model")
    parser.add_argument("--no-think", action="store_true", help="disable model reasoning")
    parser.add_argument("--timeout", type=float, default=None, help="LLM timeout [s]")
    parser.add_argument("--sonia", action="store_true", help="set-based prediction (SPOT)")
    parser.add_argument("--horizon", type=int, default=None, help="decision horizon h")
    parser.add_argument("--rules-in-prompt", action="store_true")
    parser.add_argument("--rules-in-reach", action="store_true")
    parser.add_argument("--save-path", default=None)
    args = parser.parse_args()

    config = SanDRAConfiguration()
    if args.ollama:
        config.use_ollama = True
        config.model_name = args.ollama
    if args.no_think:
        config.ollama_think = False
    if args.timeout is not None:
        config.llm_timeout = args.timeout
    config.use_sonia = args.sonia
    if args.horizon is not None:
        config.h = args.horizon
    config.use_rules_in_prompt = args.rules_in_prompt
    config.use_rules_in_reach = args.rules_in_reach

    scenario_path = os.path.join(args.scenario_dir, args.scenario + ".xml")
    describer, verifier = build_pipeline(scenario_path, config)
    mode = "spot" if config.use_sonia else "most_likely"
    save_path = args.save_path or os.path.join(
        PROJECT_ROOT, "outputs", "commonroad", f"{args.scenario}-{config.model_name}-{mode}"
    )
    decider = Decider(config, describer, verifier=verifier, save_path=save_path)

    start = time.perf_counter()
    action = decider.decide()
    print(json.dumps({
        "scenario": args.scenario,
        "model": config.model_name,
        "prediction": mode,
        "h": config.h,
        "action": [a.value for a in action] if action else None,
        "seconds": round(time.perf_counter() - start, 2),
        "save_path": save_path,
    }))


if __name__ == "__main__":
    main()
