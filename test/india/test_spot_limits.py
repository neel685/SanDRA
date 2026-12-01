"""Tests of the SPOT update maps (Phase 2, C2)."""

from sandra.india.spot_limits import per_type_update, sandra_default_update

LIMITS = {
    "classes": {
        "M2W": {"spot": {"99": {"v_max": 15.0, "a_max": 2.0, "a_max_long": 1.5, "a_min_long": -2.0}}},
        "Car": {"spot": {"99": {"v_max": 16.0, "a_max": 2.5, "a_max_long": 2.0, "a_min_long": -3.0}}},
        "Pedestrian": {"spot": {"99": {"v_max": 3.6, "a_max": 1.0}}},
    }
}


def test_sandra_default_update_matches_verify_sonia():
    update = sandra_default_update()
    assert update["Vehicle"] == {0: {"a_max": 12.0, "v_max": 30.0, "compute_occ_m1": True,
                                     "compute_occ_m2": True, "compute_occ_m3": True, "onlyInLane": False}}
    assert update["EgoVehicle"] == {0: {"a_max": 6.0, "length": 5.0, "width": 2.0}}
    assert sandra_default_update(lane_change=True)["Vehicle"][0]["constr_no_lane_change"] is False


def test_per_type_update_has_one_entry_per_obstacle():
    update = per_type_update(LIMITS, {1001: "M2W", 1002: "Car", 1003: "Pedestrian"}, pedestrian_ids=[1003])
    assert set(update["Vehicle"]) == {1001, 1002}
    assert update["Vehicle"][1001]["v_max"] == 15.0 and update["Vehicle"][1002]["a_min_long"] == -3.0
    assert update["Vehicle"][1001]["constr_no_lane_change"] is False  # two-wheelers weave
    assert update["Vehicle"][1002]["constr_no_lane_change"] is True
    assert update["Pedestrian"] == {1003: {"v_max": 3.6, "a_max": 1.0}}
    assert all(isinstance(v, (bool, float)) for e in update["Vehicle"].values() for v in e.values())
    free = per_type_update(LIMITS, {1002: "Car"}, relaxed=["Car"], safe_distance=False)
    assert free["Vehicle"][1002]["compute_occ_m3"] is False
    assert free["Vehicle"][1002]["constr_no_lane_change"] is False
    assert "Pedestrian" not in free
