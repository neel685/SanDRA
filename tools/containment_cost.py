"""
Verification time of the strip action encodings (strip_containment on/off).

For held-out scenarios, every available (longitudinal, strip) pair is
verified with both encodings, alternating per pair in the same process, so
background load affects both alike and the ratio of the times is the cost
of the containment encoding (Phase 4/5 correction).

Example:
    python tools/containment_cost.py --per-site 2 --strip-width 1 0.7
"""

import argparse
import contextlib
import io
import itertools
import os
import sys
import time

import numpy as np

from sandra.actions import LongitudinalAction
from sandra.config import PROJECT_ROOT, SanDRAConfiguration
from sandra.india.pipeline import build_pipeline
from sandra.india.spot_limits import load_limits

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from coverage_test import select_scenarios  # noqa: E402

LONGITUDINAL = [LongitudinalAction.KEEP, LongitudinalAction.ACCELERATE, LongitudinalAction.DECELERATE]


def timed(verifier, pair):
    start = time.perf_counter()
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            verifier.verify(list(pair))
    except Exception:
        pass
    return time.perf_counter() - start


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--scenarios", default=os.path.join(PROJECT_ROOT, "data", "scenarios", "india"))
    parser.add_argument("--site", nargs="+", default=["DEL2", "DEL3", "DEL4", "DEL5", "NDA1", "NDA2"])
    parser.add_argument("--per-site", type=int, default=2)
    parser.add_argument("--strip-width", nargs="+", default=["1"])
    parser.add_argument("--limits", default=os.path.join(PROJECT_ROOT, "data", "calibration", "limits.json"))
    args = parser.parse_args()
    for width in args.strip_width:
        chosen = select_scenarios(args.scenarios, load_limits(args.limits), args.site, args.per_site,
                                  f"strips-{width}")
        times = {True: [], False: []}
        for path, _ in chosen:
            verifiers, available = {}, {}
            for containment in (True, False):
                config = SanDRAConfiguration()
                config.use_strips, config.strip_containment, config.h = True, containment, 15
                with contextlib.redirect_stdout(io.StringIO()):
                    _, verifiers[containment], net = build_pipeline(path, config)
                available[containment] = net.available_actions()
            common = [a for a in available[True] if a in available[False]]  # available in both encodings
            for pair in itertools.product(LONGITUDINAL, common):
                for containment in (True, False):
                    times[containment].append(timed(verifiers[containment], pair))
        on, off = np.array(times[True]), np.array(times[False])
        print(f"strips {width} m: {len(chosen)} scenarios, {len(on)} pairs; verification mean "
              f"{on.mean():.3f} s (containment) vs {off.mean():.3f} s (Phase 4), ratio {on.mean() / off.mean():.2f}; "
              f"median ratio per pair {np.median(on / off):.2f}", flush=True)


if __name__ == "__main__":
    main()
