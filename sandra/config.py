import os
from typing import List, Optional
from dataclasses import dataclass, field


@dataclass
class HighwayEnvConfig:
    seeds: List[int] = field(default_factory=lambda: [4213])

    simulation_frequency: int = 15
    policy_frequency: int = 5
    lanes_count: int = 4
    duration: float = 30  # [s]
    vehicles_density: float = 3.0

    maximum_lanelet_length: float = 1500.0

    action_input: bool = True
    save_frame: bool = False

    def get_save_folder(
        self, model_name: str, seed: int, use_sonia: bool = False, rule_in_prompt: bool = False, rule_in_reach: bool = False,
    ) -> str:
        if use_sonia:
            return f"results-{self.action_input}-{model_name}-{self.lanes_count}-{self.vehicles_density}-{seed}-spot-rule_prompt-{rule_in_prompt}-reach-{rule_in_reach}"
        else:
            return f"results-{self.action_input}-{model_name}-{self.lanes_count}-{self.vehicles_density}-{seed}-rule_prompt-{rule_in_prompt}-reach-{rule_in_reach}"


@dataclass
class SanDRAConfiguration:
    api_key = os.getenv("OPENAI_API_KEY")
    model_name = "gpt-4o"  # "ft:gpt-4o-2024-08-06:tum::BsuinSqR" #"gpt-4o" # "qwen3:14b"  # systemctl stop ollama

    use_ollama: bool = False
    # Local-LLM options; the defaults reproduce the original request exactly.
    # ollama_think: None keeps Ollama's default, False disables Qwen3 reasoning.
    ollama_think: Optional[bool] = None
    llm_timeout: float = 30.0  # seconds allowed per offline LLM call
    use_sonia: bool = False
    use_rules_in_prompt: bool = False
    use_rules_in_reach: bool = False
    visualize_reach: bool = False

    # Lane-less India extension. The defaults keep original SanDRA unchanged.
    # Strip-based actions (Phase 4, C1):
    use_strips: bool = False  # strip map with KEEP_STRIPS / SHIFT_LEFT|RIGHT_k / ENTER_GAP
    strip_width: float = 1.0  # [m], width of the strips of converted scenarios
    max_shift_k: int = 2  # largest k of SHIFT_LEFT_k / SHIFT_RIGHT_k (at most 3)
    # strip actions keep the ego footprint within their strip set (no other strip touched);
    # False: Phase 4 encoding, footprint touches the set (a shift then holds without moving)
    strip_containment: bool = True
    # Per-type set-based prediction (Phase 3, C2), used with use_sonia = True:
    spot_per_type: bool = False  # calibrated limits per vehicle class instead of one shared setting
    limits_file: str = "data/calibration/limits.json"  # relative to the project root, or absolute
    spot_limit_level: str = "99"  # percentile level of the limits: "95", "99" or "99.5"
    spot_safe_distance: bool = False  # SPOT's M3 (others keep a safe distance to the ego); off: Phase 2 coverage
    spot_entry_zone: float = 15.0  # [m] unobserved zone at the road start covered by phantoms; 0 = none
    # Indian traffic rules and priority relaxation (Phase 5, C3/C4), used with use_rules_in_reach:
    describer_mode: str = "lane"  # "strip": sandra.india.describer.StripDescriber (strips, road-user types)
    describer_max_road_users: int = 15  # strip describer: nearest road users described
    rule_set: str = "interstate"  # "india": R_IN1-R_IN5 (sandra.rules.IndianRule) instead of R_G1-R_G3
    rule_priority: bool = False  # drop rules (convenience first) until a candidate verifies; never collisions
    follower_responsible: bool = False  # vehicles fully behind the ego must avoid it within its strips
    india_speed_limit: float = 50.0 / 3.6  # [m/s] R_IN3; no signed limits in the converted scenarios
    india_speed_decelerate: bool = True  # R_IN3 above the limit at t = 0: kept by decelerating (False: violated)
    india_left_portion: float = 0.5  # R_IN5: left share of the carriageway that counts as "left"
    rule_target_range: float = 40.0  # [m] longitudinal range of rule targets (leader, vehicles to pass)
    rule_max_targets: int = 3  # vehicles to pass considered by R_IN4/R_IN5 (nearest first)

    a_lim = 0.2
    v_err = 0.1

    k = 3  # number of returned actions
    h: int = 15  # time horizon of decision-making
    dt: float = 0.2

    length: float = 5.0
    width: float = 2.0

    perception_radius: float = 100.0

    plot_limits: list = field(default_factory=lambda: [-6.36, 79.56, 4.07, 25.65])

    highway_env: HighwayEnvConfig = field(default_factory=HighwayEnvConfig)


# Root of the commonroad-reach-semantic checkout. Set the environment variable
# COMMONROAD_REACH_SEMANTIC_ROOT to override; the fallback is the original path.
COMMONROAD_REACH_SEMANTIC_ROOT = os.getenv(
    "COMMONROAD_REACH_SEMANTIC_ROOT",
    "/home/sebastian/Documents/Uni/Sandra/commonroad-reach-semantic",
)
PROJECT_ROOT = os.path.dirname(
    os.path.dirname(os.path.abspath(__file__))
)
SUPPRESS_PLOTS = False
