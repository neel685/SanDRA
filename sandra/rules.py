from enum import Enum


class InterstateRule(Enum):
    # Safe distance to preceding vehicle
    RG_1 = ("The distance to a vehicle ahead must generally be large enough "
            "that one can stop safely even if that vehicle brakes suddenly.")
    # Unnecessary braking
    RG_2 = "The ego vehicle is not allowed to brake abruptly without reason."
    # Maximum speed limit
    RG_3 = "The ego vehicle must not exceed the speed limit."

class IndianRule(Enum):
    """Traffic rules for lane-less Indian traffic (C3).

    The value is the rule text for the prompt, as for InterstateRule.
    Source clauses refer to the Motor Vehicles (Driving) Regulations, 2017
    (G.S.R. 634(E), 23 June 2017); see INDIAN_RULE_INFO for the clause, the
    priority class and whether the clause was checked against the official
    text. The formalisation is in sandra.india.rules."""

    # Safe distance to the vehicle ahead (strip-aware)
    RIN_1 = ("Keep a sufficient distance from the vehicle ahead in your strips so that you can stop safely "
             "if it suddenly slows down or stops.")
    # Lateral clearance to road users beside the ego vehicle
    RIN_2 = ("Keep a lateral clearance to road users beside you that depends on your speed and on their type "
             "(more to buses, three-wheelers and two-wheelers at speed).")
    # Speed limit
    RIN_3 = "Do not exceed the speed limit."
    # Overtake on the right
    RIN_4 = "Overtake other vehicles only on their right side."
    # Keep left unless overtaking
    RIN_5 = "Keep to the left of the carriageway as far as possible unless you are overtaking."


SOURCE = ("Motor Vehicles (Driving) Regulations, 2017, G.S.R. 634(E); text from https://indiankanoon.org/doc/164893636/ "
          "(marked there as not verified); the official MoRTH/Gazette PDF could not be retrieved")

#: clause, priority class and verification status per rule; the order of
#: INDIAN_RULES is the priority order (first = highest)
INDIAN_RULE_INFO = {
    IndianRule.RIN_1: {"clause": "17(1); 17(3) in adverse weather", "priority": "safety", "verified": "UNVERIFIED"},
    IndianRule.RIN_2: {"clause": "none: no clause sets a lateral clearance; related 5(4) (care for vulnerable road "
                                 "users) and 14(1) (overtake only when safe); d(v, type) calibrated from data",
                       "priority": "safety", "verified": "UNVERIFIED"},
    IndianRule.RIN_3: {"clause": "16(3); 16(5) for 25 km/h zones", "priority": "safety", "verified": "UNVERIFIED"},
    IndianRule.RIN_4: {"clause": "14(2) and provisos (stationary vehicle, vehicle turning right, marked lanes)",
                       "priority": "convenience", "verified": "UNVERIFIED"},
    IndianRule.RIN_5: {"clause": "4(3); 4(4), 14(6) (return to the left after overtaking)", "priority": "convenience",
                       "verified": "UNVERIFIED"},
}

INDIAN_RULES = [IndianRule.RIN_1, IndianRule.RIN_2, IndianRule.RIN_3, IndianRule.RIN_4, IndianRule.RIN_5]


def relaxation_order(rules):
    """Order in which rule priority relaxation drops rules: convenience rules
    first, then safety rules, each in reverse priority order (the order of
    ``rules``, first = highest). Rules without a priority class
    (InterstateRule) count as safety rules. Collision freedom is not a rule
    and is never dropped."""
    rules = list(rules)

    def key(rule):
        info = INDIAN_RULE_INFO.get(rule, {"priority": "safety"})
        return (0 if info["priority"] == "convenience" else 1, -rules.index(rule))
    return sorted(rules, key=key)
