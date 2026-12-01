"""Tests of the Indian rules R_IN1-R_IN5, follower responsibility and rule
priority relaxation (Phase 5, C3/C4) on synthetic strip-map scenarios."""

from sandra.rules import INDIAN_RULE_INFO, INDIAN_RULES, IndianRule as R, InterstateRule, relaxation_order


# ---------------------------------------------------------------------- #
def test_rule_table_and_relaxation_order():
    assert INDIAN_RULES == [R.RIN_1, R.RIN_2, R.RIN_3, R.RIN_4, R.RIN_5]
    assert [INDIAN_RULE_INFO[r]["priority"] for r in INDIAN_RULES] == ["safety"] * 3 + ["convenience"] * 2
    assert all(INDIAN_RULE_INFO[r]["verified"] == "UNVERIFIED" for r in INDIAN_RULES)
    # convenience first, then safety, each in reverse priority order
    assert relaxation_order(INDIAN_RULES) == [R.RIN_5, R.RIN_4, R.RIN_3, R.RIN_2, R.RIN_1]
    assert relaxation_order([R.RIN_1, R.RIN_4]) == [R.RIN_4, R.RIN_1]
    rg = [InterstateRule.RG_1, InterstateRule.RG_2, InterstateRule.RG_3]
    assert relaxation_order(rg) == rg[::-1]
