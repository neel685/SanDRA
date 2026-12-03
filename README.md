<div align="center">
<img src="docs/static/images/sandra_logo_cut.png" width="180">
  <h1 style="
    font-size: 2.5em;
    font-weight: bold;
    background: linear-gradient(90deg, rgb(0,101,189), rgb(254,215,2));
    -webkit-background-clip: text;
    -webkit-text-fill-color: transparent;
    background-clip: text;
    color: transparent;">
    SanDRA
  </h1>
<h3>Safe LLM-based Decision-making for Automated Vehicles</h3>

[Yuanfei Lin](https://yuanfei-lin.github.io/)<sup>\*, ✉</sup>, [Sebastian Illing](https://www.linkedin.com/in/sebastian-illing-6099a4336/)<sup>\*</sup>, [Matthias Althoff](https://www.ce.cit.tum.de/cps/members/prof-dr-ing-matthias-althoff/)

Technical University of Munich

(\*) Equal contribution. (✉) Corresponding author.  

<a href="https://commonroad.github.io/SanDRA/">
  <img src="https://img.shields.io/badge/Project_Page-SanDRA-blue" alt="Project Page">
</a>
<a href="https://www.python.org/">
  <img src="https://img.shields.io/badge/Python-3776AB?logo=python&logoColor=white" alt="Python">
</a>
<a href="https://isocpp.org/">
  <img src="https://img.shields.io/badge/C++-00599C?logo=cplusplus&logoColor=white" alt="C++">
</a>
<a href="https://arxiv.org/abs/2510.06717">
  <img src="https://img.shields.io/badge/arXiv-2510.06717-orange" alt="arXiv Paper">
</a>

<p align="center">
  <img src="docs/static/videos/sandra_animation.gif" alt="SanDRA GIF" />
</p>
 </div>


## This fork: SanDRA for lane-less Indian mixed traffic

This fork (`neel685/SanDRA`, branch `feature/laneless-india`) extends SanDRA to
roads without lane discipline and tests it on drone recordings of traffic in
Delhi and Noida (the IIT Delhi UAV dataset). Each addition is switched on by a
configuration flag. With the flags at their defaults the code behaves like the
original SanDRA, and a golden-output regression test checks that. The original
README follows below [Setup](#️-setup).

Where to start:

| Document | Link |
|---|---|
| Manual: SanDRA from scratch, every phase, every bug fix, setup | [`docs/manual/sandra_india_manual.pdf`](docs/manual/sandra_india_manual.pdf) (LaTeX sources in the same folder) |
| Setup of everything except the datasets | [`docs/india/SETUP.md`](docs/india/SETUP.md), script `scripts/setup/setup_all.sh` |
| Results of each phase | [`docs/india/RESULTS.md`](docs/india/RESULTS.md) |
| Development log: decisions, bugs, deviations | [`docs/india/DEVLOG.md`](docs/india/DEVLOG.md) |
| Change log | [`CHANGELOG.md`](CHANGELOG.md) |
| Datasets (not committed) | [`data/README.md`](data/README.md) |

Quick start:

```bash
git checkout feature/laneless-india
scripts/setup/setup_all.sh      # system packages, .venv, Spot, reach-semantic, SPOT, Ollama
source scripts/env.sh           # in every new shell
python scripts/check_setup.py
scripts/run_tests.sh            # one pytest process per file
```

The fork adds six contributions, C1 to C6 (the manual explains each):

| | Contribution | Flag(s) in `SanDRAConfiguration` | Code |
|---|---|---|---|
| C1 | Virtual 1 m strips instead of lanes, with the actions KEEP_STRIPS, SHIFT_LEFT/RIGHT_k and ENTER_GAP | `use_strips`, `strip_width`, `max_shift_k`, `strip_containment` | `sandra/actions.py`, `sandra/verifier.py`, `sandra/utility/road_network.py`, `sandra/india/road.py` |
| C2 | Set-based prediction with limits per vehicle type, calibrated on the data | `spot_per_type`, `limits_file`, `spot_limit_level`, `spot_safe_distance`, `spot_entry_zone` | `sandra/india/set_based.py`, `sandra/india/spot_limits.py` |
| C3 | Indian traffic rules R_IN1-R_IN5 in LTLf | `rule_set = "india"`, `india_*`, `rule_target_*`, `follower_responsible` | `sandra/rules.py`, `sandra/india/rules.py`, `sandra/india/predicates.py` |
| C4 | Rules dropped in priority order when no action keeps them all; collision freedom is never dropped | `rule_priority` | `sandra/commonroad/reach.py`, `sandra/decider.py` |
| C5 | Scene descriptions in strips and road-user types; strip labels of recorded trajectories | `describer_mode = "strip"` | `sandra/india/describer.py`, `sandra/labeler.py` |
| C6 | Converter from IIT Delhi CSV files to lane-less CommonRoad scenarios | none | `sandra/india/iitd.py`, `tools/convert_iitd.py` |

Repository map:

```
sandra/                 the SanDRA package (original code + fork changes behind flags)
  india/                new modules of the fork (converter, strips, SPOT limits, rules, describer, monitor)
  commonroad/           CommonRoad describer and the reachability verifier (reach.py)
  highenv/              highway-env closed loop (original)
tools/                  command-line tools of the fork: conversion, calibration, evaluations, plots
experiments/            original analysis scripts + india_*_analysis.py (Phase 7)
test/                   original tests; test/india/ = the fork's tests
scripts/setup/          step-by-step environment setup
scripts/reproduce/      one script per phase, exactly the commands behind RESULTS.md
scripts/env.sh          environment to source in every shell
requirements/           exact package versions (lock.txt), optional rule monitor
data/                   datasets and generated scenarios (git-ignored; calibration files committed)
docs/india/             RESULTS, DEVLOG, SETUP, tables/ and figures/ of every phase
docs/manual/            the LaTeX manual and its PDF
scenarios/              original CommonRoad example scenarios
```

## ⚙️ Setup
For using **SanDRA** with OpenAI models, you need an OpenAI API-key. Make sure to export it as environment variable named **OPENAI_API_KEY**.
If you'd rather use local models, you can follow the instructions in section [Run with local LLMs](#run-with-local-llms).

## 📦 Dependencies for Reachability Analysis  
For leveraging reachability analysis you need to install
* [commonroad-reach-semantic](https://github.com/CommonRoad/commonroad-reach-semantic/tree/feature/sandra): branch `feature/sandra` 
(use `export CXX=/usr/bin/g++-10` before installation to use the correct compiler, the whole installation process might take **more than 10 minutes**.)
> **Note:** After installation, please go to `~/SanDRA/sandra/config.py` and update `COMMONROAD_REACH_SEMANTIC_ROOT` to the directory where you installed `commonroad-reach-semantic`.

##  📦 Dependencies for Set-based Predictions
For set-based predictions, you need to install
* [sonia (spot)](https://github.com/CommonRoad/spot-sonia): branch `master` (`python setup.py install`)

## 🔄 Roadmap  

- [x] 📄 Release Paper  
- [x] 📦 Release Code
- [x] 🌐 Release Project Page
- [x] ✅ Paper Accepted by T-ITS
- [x] 📑 Release [Updated Paper](https://arxiv.org/pdf/2510.06717)  


## ▶️ Main scripts
There are 2 ways to test SanDRA:
1. With a [CommonRoad](https://commonroad.in.tum.de/) scenario.
2. With the [highwayenv](https://highway-env.farama.org/).

*commonroad_run.py* and  *highwayenv_run.py* illustrate how to run SanDRA decision making in either of these cases. Please make sure to prepare the seeds for highwayenv / the scenarios for CommonRoad beforehand.

## 🖥️ Run with local LLMs <a id="run-with-local-llms"></a>
To run SanDRA with local models, you need to follow these steps:
1. 📥 Download [Ollama](https://ollama.com/download)
2. ⚙️ Install Go (Recommended):
```bash
sudo apt update
sudo apt install golang-go
```
3. 🤖 Download a model (We recommend using a model with >=8B parameters to avoid problems with structured outputs):
```bash
ollama pull qwen3:8b
```
4. ▶️ Start the Ollama server
```bash
ollama serve
```
## 📝 Cite Us  

If you use **SanDRA** in your research, please cite:  

```bibtex
@article{lin2026sandra,
  title     = {SanDRA: Safe Large-Language-Model-Based Decision Making for Automated Vehicles Using Reachability Analysis},
  author    = {Yuanfei Lin and Sebastian Illing and Matthias Althoff},
  journal   = {IEEE Transactions on Intelligent Transportation Systems}, 
  year      = {2026},
  note      = {Also available as arXiv preprint arXiv:2510.06717}
}
