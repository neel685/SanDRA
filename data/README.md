# Data layout (not committed)

Everything under `data/` is git-ignored except this file,
`data/calibration/class_map.yaml` and `data/calibration/limits.json` (the
calibrated limits, aggregate statistics only). The dataset licences have not
been confirmed for redistribution, so raw data must never be committed.

| Dataset | Source | Put files in |
|---|---|---|
| IIT Delhi UAV mixed traffic (primary) | https://doi.org/10.5281/zenodo.17745347 (all versions of the record) | `data/raw/iitd/DEL2/Micropscopic Vehicle Trajectories.csv`, `data/raw/iitd/DEL3/MVT_DEL 3.csv`, `data/raw/iitd/DEL4/DEL_4.csv`, `data/raw/iitd/DEL5/DEL_5.csv`, `data/raw/iitd/NDA/NDA_1.csv` and `NDA_2.csv`, with the original file names and one folder per Zenodo version. The paths are set in `sandra/india/iitd_sites.yaml`. |
| Chennai mixed traffic (Kanagaraj et al., TRR 2015) | https://toledo.net.technion.ac.il/?p=387 | `data/raw/chennai/` (both CSV files and the description file) |
| SkyEye Ahmedabad (optional, later) | https://sites.google.com/view/debadityaroy/datasets | `data/raw/skyeye/` |

The tools in `tools/` generate the following (also not committed, except
`limits.json`):

| Path | Produced by |
|---|---|
| `data/scenarios/india/<site>/dt<dt>/strips-<w>/IND_<site>-<carriageway>_<ego track>_T-<frame>.xml` (+ `.meta.json`), and the same under `lanes/` | `tools/convert_iitd.py` |
| `data/calibration/limits.json` | `tools/calibrate_limits.py` |
