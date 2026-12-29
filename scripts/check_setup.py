"""Check that the SanDRA environment is complete.

    source scripts/env.sh
    python scripts/check_setup.py

Prints one line per component (OK / MISSING with a hint) and exits with
status 1 if a required component is missing. Optional components (local LLM,
rule monitor, datasets) only warn.
"""

import importlib
import os
import shutil
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

REQUIRED = [
    ("sandra", "the repository itself (run from the repo, or scripts/setup/01_python_env.sh)"),
    ("commonroad", "requirements/lock.txt (scripts/setup/01_python_env.sh)"),
    ("commonroad_dc", "commonroad-drivability-checker (requirements/lock.txt)"),
    ("commonroad_reach", "commonroad-reach (requirements/lock.txt)"),
    ("commonroad_rp", "commonroad-reactive-planner (requirements/lock.txt)"),
    ("commonroad_route_planner", "requirements/lock.txt"),
    ("commonroad_crime", "requirements/lock.txt"),
    ("highway_env", "requirements/lock.txt"),
    ("spot", "Spot LTL library (scripts/setup/02_spot_ltl.sh)"),
    ("commonroad_reach_semantic", "scripts/setup/03_reach_semantic.sh"),
    ("commonroad_spot.spot_interface", "SPOT / sonia (scripts/setup/04_spot_sonia.sh)"),
    ("ollama", "ollama Python client (requirements/lock.txt)"),
    ("openai", "openai Python client (requirements/lock.txt)"),
]


def check_import(name):
    try:
        importlib.import_module(name)
        return True, ""
    except Exception as e:  # report any import-time failure, not only ImportError
        return False, f"{type(e).__name__}: {e}"


def main() -> int:
    failed = 0
    print(f"Python {sys.version.split()[0]} at {sys.executable}")
    if sys.version_info[:2] not in ((3, 10), (3, 11)):
        print("  WARNING  SanDRA supports Python 3.10-3.11")

    for name, hint in REQUIRED:
        ok, err = check_import(name)
        print(f"  {'OK     ' if ok else 'MISSING'}  {name}" + ("" if ok else f"  -> {hint}\n           {err}"))
        failed += not ok

    root = os.environ.get("COMMONROAD_REACH_SEMANTIC_ROOT", "")
    ok = bool(root) and os.path.isdir(os.path.join(root, "configurations"))
    print(f"  {'OK     ' if ok else 'MISSING'}  COMMONROAD_REACH_SEMANTIC_ROOT={root or '(unset)'}"
          + ("" if ok else "  -> source scripts/env.sh (and build step 03)"))
    failed += not ok

    backend = os.environ.get("MPLBACKEND", "")
    print(f"  {'OK     ' if backend == 'Agg' else 'WARNING'}  MPLBACKEND={backend or '(unset)'}"
          + ("" if backend == "Agg" else "  -> source scripts/env.sh, or tests may open plot windows"))

    # optional parts
    if shutil.which("ollama"):
        try:
            out = subprocess.run(["ollama", "list"], capture_output=True, text=True, timeout=10).stdout
            has = "qwen3:8b" in out
            print(f"  {'OK     ' if has else 'WARNING'}  ollama" + ("" if has else ": qwen3:8b not pulled (scripts/setup/05_ollama.sh)"))
        except Exception:
            print("  WARNING  ollama installed but the server does not answer (ollama serve)")
    elif os.getenv("OPENAI_API_KEY"):
        print("  OK       OPENAI_API_KEY set (no local LLM)")
    else:
        print("  WARNING  no LLM: install Ollama (scripts/setup/05_ollama.sh) or export OPENAI_API_KEY")

    crm = os.path.join(os.environ.get("SANDRA_DEPS", ""), "crmonitor-site")
    print(f"  {'OK      ' if os.path.isdir(crm) else 'optional'} crmonitor-site"
          + ("" if os.path.isdir(crm) else " not installed (only for Phase 0 rule monitoring; 06_crmonitor_optional.sh)"))

    sumo = shutil.which("sumo") is not None and check_import("traci")[0]
    print(f"  {'OK      ' if sumo else 'optional'} SUMO"
          + ("" if sumo else " not installed (only for Level 3, --traffic sumo; 07_sumo_optional.sh)"))

    raw = os.path.join(ROOT, "data", "raw", "iitd")
    scen = os.path.join(ROOT, "data", "scenarios", "india")
    print(f"  {'OK      ' if os.path.isdir(raw) else 'optional'} IIT Delhi raw data"
          + ("" if os.path.isdir(raw) else " not found (data/README.md; needed for Phases 1-7)"))
    print(f"  {'OK      ' if os.path.isdir(scen) else 'optional'} converted scenarios"
          + ("" if os.path.isdir(scen) else " not found (scripts/reproduce/phase1_convert.sh)"))

    print("\nAll required components present." if not failed else f"\n{failed} required component(s) missing.")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
