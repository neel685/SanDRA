"""Tests of the lateral clearance calibration d(v, type) (Phase 5, R_IN2)."""

import json
import os
import sys

import pandas as pd

from sandra.config import PROJECT_ROOT

sys.path.insert(0, os.path.join(PROJECT_ROOT, "tools"))
from calibrate_clearance import SPEED_BINS, clearance_table, nearest_side_gaps, speed_bin  # noqa: E402


def test_nearest_side_gaps():
    # subject at y = 5; a car 1 m to its left edge-to-edge, a far one further left, one ahead (no overlap)
    frame = pd.DataFrame({
        "x": [10.0, 11.0, 10.0, 30.0], "y": [5.0, 8.0, 11.0, 2.0],
        "l": [4.0, 4.0, 4.0, 4.0], "w": [2.0, 2.0, 2.0, 2.0], "v": [7.0, 7.0, 7.0, 7.0],
        "code": ["Car", "M2W", "Bus", "Car"]})
    gaps = nearest_side_gaps(frame)
    subject = gaps[(gaps["v"] == 7.0) & (gaps["side"] == "left") & (gaps["neighbour_code"] == "M2W")]
    assert len(subject) == 1 and subject["gap"].iloc[0] == 1.0  # 3 m centre distance - 2 m half widths
    # only the nearest neighbour per side: the subject's left neighbour is the M2W, not the bus
    assert (gaps["gap"] == 1.0).all()
    # the vehicle 20 m ahead overlaps nobody: subject left, M2W left and right, bus right
    assert len(gaps) == 4


def test_speed_bins_and_fallback():
    assert list(speed_bin(pd.Series([0.0, 2.9, 3.0, 12.5]).to_numpy())) == [0, 0, 1, 4]
    gaps = pd.DataFrame({"gap": [0.1] * 300 + [0.5] * 10, "v": [7.0] * 300 + [1.0] * 10,
                         "neighbour_code": ["Car"] * 310})
    table = clearance_table(gaps, 5.0, 200)
    car = table["by_class"]["Car"]
    assert car["source"][2] == "cell" and car["d"][2] == 0.1
    assert car["source"][0] == "class" and len(car["d"]) == len(SPEED_BINS)


def test_limits_file_has_clearance():
    with open(os.path.join(PROJECT_ROOT, "data", "calibration", "limits.json")) as handle:
        limits = json.load(handle)
    entry = limits["lateral_clearance"]
    assert entry["meta"]["percentile"] == 5.0 and entry["meta"]["overlaps_dropped"]
    for code in ("Car", "M2W", "M3W", "Bus"):
        assert len(entry["by_class"][code]["d"]) == len(entry["meta"]["speed_bins_lower_mps"])
        assert all(d >= 0 for d in entry["by_class"][code]["d"])
