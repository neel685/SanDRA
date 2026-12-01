"""
SPOT update maps for set-based prediction (C2).

``sandra_default_update`` reproduces the map original SanDRA passes to SPOT
in ``ReachVerifier.verify_sonia``: one shared setting for all vehicles.
``per_type_update`` builds a map with one entry per obstacle ID from the
calibrated per-class limits (``data/calibration/limits.json``, written by
``tools/calibrate_limits.py``). SPOT accepts updates by class name or by
obstacle ID ("Vehicle" matches every vehicle class, "Pedestrian" the
pedestrians); per-ID entries also cover the autos, which are CommonRoad cars
but get their own limits.

SPOT has no separate lateral-acceleration limit: a_max bounds the total
acceleration, so the lateral spread grows with a_max.
"""

import contextlib
import json
import logging
from typing import Dict, Iterable, Optional

SANDRA_OTHER_A_MAX = 12.0  # ReachVerifier._other_a_max
SANDRA_V_MAX = 30.0
EGO_UPDATE = {"a_max": 6.0, "length": 5.0, "width": 2.0}  # as in verify_sonia
RELAXED_DEFAULT = ("M2W", "M3W")  # classes that weave: no lane constraints


def load_limits(path: str) -> dict:
    with open(path) as handle:
        return json.load(handle)


def sandra_default_update(only_in_lane: bool = False, lane_change: Optional[bool] = None) -> dict:
    """The update map of original SanDRA; ``lane_change=True`` also allows lane changes."""
    vehicle = {
        "a_max": SANDRA_OTHER_A_MAX,
        "v_max": SANDRA_V_MAX,
        "compute_occ_m1": True,
        "compute_occ_m2": True,
        "compute_occ_m3": True,
        "onlyInLane": only_in_lane,
    }
    if lane_change is not None:
        vehicle["constr_no_lane_change"] = not lane_change
    return {"Vehicle": {0: vehicle}, "EgoVehicle": {0: dict(EGO_UPDATE)}}


def class_limits(limits: dict, code: str, level: str = "99") -> dict:
    """SPOT limits of a class at a percentile level ("95", "99", "99.5")."""
    entry = limits["classes"][code]
    return dict(entry["spot"][level])


def per_type_update(
    limits: dict,
    obstacle_classes: Dict[int, str],
    pedestrian_ids: Iterable[int] = (),
    level: str = "99",
    relaxed: Iterable[str] = RELAXED_DEFAULT,
    safe_distance: bool = True,
) -> dict:
    """Per-obstacle SPOT update map from calibrated limits.

    ``obstacle_classes`` maps obstacle IDs (only those registered in SPOT) to
    class codes. Vehicles of a ``relaxed`` class may leave their lane
    (``constr_no_lane_change = False``); all vehicles have ``onlyInLane`` off,
    as in original SanDRA. ``safe_distance = False`` switches off SPOT's
    abstraction M3, which assumes that other vehicles keep a safe distance
    to the ego vehicle and removes occupancy in the ego vehicle's lane; cutting
    in violates it."""
    relaxed = set(relaxed)
    pedestrians = set(pedestrian_ids)
    update = {"Vehicle": {}, "Pedestrian": {}, "EgoVehicle": {0: dict(EGO_UPDATE)}}
    for obstacle_id, code in obstacle_classes.items():
        spot = class_limits(limits, code, level)
        if obstacle_id in pedestrians:
            update["Pedestrian"][int(obstacle_id)] = {"v_max": float(spot["v_max"]), "a_max": float(spot["a_max"])}
            continue
        update["Vehicle"][int(obstacle_id)] = vehicle_entry(spot, code in relaxed, safe_distance)
    return {key: value for key, value in update.items() if value}


def vehicle_entry(spot: dict, lane_change: bool, safe_distance: bool) -> dict:
    """SPOT properties of one vehicle from its limits."""
    return {
        "v_max": float(spot["v_max"]),
        "a_max": float(spot["a_max"]),
        "a_max_long": float(spot.get("a_max_long", spot["a_max"])),
        "a_min_long": float(spot.get("a_min_long", -spot["a_max"])),
        "compute_occ_m1": True,
        "compute_occ_m2": True,
        "compute_occ_m3": bool(safe_distance),
        "onlyInLane": False,
        "constr_no_lane_change": not lane_change,
    }


class _WarningCatcher(logging.Handler):
    def __init__(self):
        super().__init__(logging.WARNING)
        self.messages = []

    def emit(self, record):
        self.messages.append(record.getMessage())


@contextlib.contextmanager
def fail_on_rejected_update():
    """Raise if SPOT rejects an update map inside the block.

    SPOT only logs a warning when an update fails, and then predicts with
    its default properties."""
    catcher = _WarningCatcher()
    logger = logging.getLogger("commonroad_spot.spot_interface")
    logger.addHandler(catcher)
    try:
        yield
    finally:
        logger.removeHandler(catcher)
    failed = [m for m in catcher.messages if "could not update" in m]
    if failed:
        raise RuntimeError(f"SPOT rejected the update map: {failed[0]}")
