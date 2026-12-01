"""Tests of the per-class limit calibration (Phase 2, C2)."""

import os
import sys

import numpy as np
import pandas as pd
import pytest

from sandra.config import PROJECT_ROOT

sys.path.insert(0, os.path.join(PROJECT_ROOT, "tools"))
from calibrate_limits import cautious_defaults, quantiles, spot_limits  # noqa: E402


def test_quantiles_of_signed_accelerations():
    rng = np.random.default_rng(1)
    a_lon = np.concatenate([rng.uniform(0, 2, 5000), -rng.uniform(0, 4, 5000)])
    g = pd.DataFrame({"v": rng.uniform(0, 10, 10000), "a_lon": a_lon, "a_lat_abs": np.zeros(10000),
                      "a_abs": np.abs(a_lon)})
    q = quantiles(g)["99"]
    assert q["a_lon_pos"] == pytest.approx(1.98, abs=0.03)  # among positive samples
    assert q["a_lon_neg"] == pytest.approx(3.96, abs=0.06)  # |a| among braking samples
    assert q["v"] == pytest.approx(9.9, abs=0.1)
    limits = spot_limits(q)
    assert limits["a_min_long"] == -q["a_lon_neg"] and limits["a_max"] == q["a_abs"]


def test_cautious_defaults_never_below_observed():
    observed = {"99.5": {"v": 3.65, "a_lon_pos": 0.9, "a_lon_neg": 0.8, "a_lat_abs": 0.6, "a_abs": 1.02}}
    pedestrian = cautious_defaults("Pedestrian", observed)
    assert pedestrian == {"v_max": 3.65, "a_max": 1.02}  # SPOT's 2.0 m/s is below the data
    bicycle = cautious_defaults("Bicycle", observed)
    assert bicycle == {"v_max": 30.0, "a_max": 12.0, "a_max_long": 12.0, "a_min_long": -12.0}
    assert cautious_defaults("PassengerCar") == bicycle
