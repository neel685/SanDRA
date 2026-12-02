Scenarios: 300 (held-out, dt = 0.04 s, h = 25, k = 3, qwen3:8b), 0 with errors. Rates in % with 95 % Wilson intervals. Safe_* uses the recorded trajectories as most-likely prediction; Match_* compares with the trajectory label (E0: lane label, others: strip label).

### Main experiments

| experiment | n | Safe_Top1 | Safe_TopK | Safe_TopK_FS | Match_Top1 | Match_TopK |
|---|---|---|---|---|---|---|
| E0 | 300 | 96.0 [93, 98] | 98.3 [96, 99] | 98.3 [96, 99] | 26.7 [22, 32] | 65.3 [60, 70] |
| E1 | 300 | 97.0 [94, 98] | 100.0 [99, 100] | 100.0 [99, 100] | 17.7 [14, 22] | 38.0 [33, 44] |
| E4 | 300 | 74.7 [69, 79] | 82.3 [78, 86] | 100.0 [99, 100] | 17.7 [14, 22] | 38.0 [33, 44] |
| E5 | 300 | 90.7 [87, 93] | 100.0 [99, 100] | 100.0 [99, 100] | 17.7 [14, 22] | 38.0 [33, 44] |
| B1 | 300 | 97.0 [94, 98] | 97.0 [94, 98] | 97.0 [94, 98] | 17.7 [14, 22] | 17.7 [14, 22] |
| B2 | 300 | 74.7 [69, 79] | 100.0 [99, 100] | 100.0 [99, 100] | 7.3 [5, 11] | 20.7 [16, 26] |

### Per setting

| experiment | setting | n | Safe_Top1 | Safe_TopK | Safe_TopK_FS | Match_Top1 | Match_TopK |
|---|---|---|---|---|---|---|---|
| E0 | S1 | 100 | 93.0 [86, 97] | 96.0 [90, 98] | 96.0 [90, 98] | 27.0 [19, 36] | 69.0 [59, 77] |
| E0 | S2 | 150 | 98.0 [94, 99] | 99.3 [96, 100] | 99.3 [96, 100] | 26.7 [20, 34] | 60.7 [53, 68] |
| E0 | S3 | 50 | 96.0 [87, 99] | 100.0 [93, 100] | 100.0 [93, 100] | 26.0 [16, 40] | 72.0 [58, 83] |
| E1 | S1 | 100 | 100.0 [96, 100] | 100.0 [96, 100] | 100.0 [96, 100] | 13.0 [8, 21] | 36.0 [27, 46] |
| E1 | S2 | 150 | 97.3 [93, 99] | 100.0 [98, 100] | 100.0 [98, 100] | 20.7 [15, 28] | 38.0 [31, 46] |
| E1 | S3 | 50 | 90.0 [79, 96] | 100.0 [93, 100] | 100.0 [93, 100] | 18.0 [10, 31] | 42.0 [29, 56] |
| E4 | S1 | 100 | 84.0 [76, 90] | 86.0 [78, 91] | 100.0 [96, 100] | 13.0 [8, 21] | 36.0 [27, 46] |
| E4 | S2 | 150 | 70.7 [63, 77] | 81.3 [74, 87] | 100.0 [98, 100] | 20.7 [15, 28] | 38.0 [31, 46] |
| E4 | S3 | 50 | 68.0 [54, 79] | 78.0 [65, 87] | 100.0 [93, 100] | 18.0 [10, 31] | 42.0 [29, 56] |
| E5 | S1 | 100 | 98.0 [93, 99] | 100.0 [96, 100] | 100.0 [96, 100] | 13.0 [8, 21] | 36.0 [27, 46] |
| E5 | S2 | 150 | 87.3 [81, 92] | 100.0 [98, 100] | 100.0 [98, 100] | 20.7 [15, 28] | 38.0 [31, 46] |
| E5 | S3 | 50 | 86.0 [74, 93] | 100.0 [93, 100] | 100.0 [93, 100] | 18.0 [10, 31] | 42.0 [29, 56] |
| B1 | S1 | 100 | 100.0 [96, 100] | 100.0 [96, 100] | 100.0 [96, 100] | 13.0 [8, 21] | 13.0 [8, 21] |
| B1 | S2 | 150 | 97.3 [93, 99] | 97.3 [93, 99] | 97.3 [93, 99] | 20.7 [15, 28] | 20.7 [15, 28] |
| B1 | S3 | 50 | 90.0 [79, 96] | 90.0 [79, 96] | 90.0 [79, 96] | 18.0 [10, 31] | 18.0 [10, 31] |
| B2 | S1 | 100 | 86.0 [78, 91] | 100.0 [96, 100] | 100.0 [96, 100] | 11.0 [6, 19] | 30.0 [22, 40] |
| B2 | S2 | 150 | 69.3 [62, 76] | 100.0 [98, 100] | 100.0 [98, 100] | 3.3 [1, 8] | 14.7 [10, 21] |
| B2 | S3 | 50 | 68.0 [54, 79] | 100.0 [93, 100] | 100.0 [93, 100] | 12.0 [6, 24] | 20.0 [11, 33] |

### Labels

| map | n | label_safe | label_safe_rules | label_unknown_% |
|---|---|---|---|---|
| strip | 300 | 100.0 [99, 100] | 71.5 [66, 76] | 7.7 |
| lane | 300 | 98.0 [96, 99] | - | 0.0 |

### B1 (unverified top-1), E5 rule relaxation

| quantity | value |
|---|---|
| B1 top-1 collides with a recorded trajectory | 3.0 [2, 6] |
| B1 top-1 collision-free but violates a rule | 22.3 [18, 27] |
| B2 random top-1 collides | 10.7 [8, 15] |
| E5 scenarios with a dropped rule | 17.7 [14, 22] |
| E5 mean rules kept (of 5) | 4.34 |
| B2 mean rules kept (of 5) | 4.27 |

Rules dropped by E5 relaxation [% of scenarios]: RIN_4 17.7, RIN_5 17.7, RIN_3 13.0, RIN_2 9.3, RIN_1 8.0

### Prompt ablations (100 scenarios; verification E1 = no rules, E4 = R_IN1-5)

| verification | prompt | n | Safe_Top1 | Safe_TopK | Safe_TopK_FS | Match_Top1 | Match_TopK |
|---|---|---|---|---|---|---|---|
| E1 | strip | 100 | 97.0 [92, 99] | 100.0 [96, 100] | 100.0 [96, 100] | 26.0 [18, 35] | 42.0 [33, 52] |
| E1 | strip_aggressive | 100 | 96.0 [90, 98] | 100.0 [96, 100] | 100.0 [96, 100] | 19.0 [13, 28] | 45.0 [36, 55] |
| E1 | strip_cautious | 100 | 97.0 [92, 99] | 100.0 [96, 100] | 100.0 [96, 100] | 17.0 [11, 26] | 38.0 [29, 48] |
| E1 | strip_rules | 100 | 99.0 [95, 100] | 100.0 [96, 100] | 100.0 [96, 100] | 17.0 [11, 26] | 42.0 [33, 52] |
| E4 | strip | 100 | 75.0 [66, 82] | 80.0 [71, 87] | 100.0 [96, 100] | 26.0 [18, 35] | 42.0 [33, 52] |
| E4 | strip_aggressive | 100 | 63.0 [53, 72] | 77.0 [68, 84] | 100.0 [96, 100] | 19.0 [13, 28] | 45.0 [36, 55] |
| E4 | strip_cautious | 100 | 75.0 [66, 82] | 84.0 [76, 90] | 100.0 [96, 100] | 17.0 [11, 26] | 38.0 [29, 48] |
| E4 | strip_rules | 100 | 84.0 [76, 90] | 85.0 [77, 91] | 100.0 [96, 100] | 17.0 [11, 26] | 42.0 [33, 52] |

### LLM variance (strip prompt, E1, 50 scenarios x 3 runs)

| Safe_Top1 | Safe_TopK | Safe_TopK_FS | Match_Top1 | Match_TopK |
|---|---|---|---|---|
| 95.3 ± 3.1 | 100.0 ± 0.0 | 100.0 ± 0.0 | 18.0 ± 6.0 | 32.7 ± 6.1 |

Same top-1 action in all repetitions: 16.0 % of the scenarios.

### Action distribution (top-1, % of scenarios)

| experiment | action | pct |
|---|---|---|
| E0 | keep|follow_lane | 41.30 |
| E0 | decelerate|follow_lane | 28.30 |
| E0 | accelerate|follow_lane | 15.30 |
| E0 | decelerate|left | 4.70 |
| E0 | decelerate|right | 3.00 |
| E0 | accelerate|right | 3.00 |
| E0 | keep|left | 2.70 |
| E0 | keep|right | 1.00 |
| E1 | decelerate|keep_strips | 32.30 |
| E1 | keep|keep_strips | 19.00 |
| E1 | decelerate|shift_left_1 | 18.30 |
| E1 | keep|shift_left_1 | 10.00 |
| E1 | accelerate|keep_strips | 8.30 |
| E1 | decelerate|shift_left_2 | 4.00 |
| E1 | decelerate|enter_gap | 1.70 |
| E1 | accelerate|shift_left_1 | 1.70 |
| B2 | accelerate|shift_left_2 | 9.00 |
| B2 | keep|shift_left_1 | 8.00 |
| B2 | keep|keep_strips | 8.00 |
| B2 | accelerate|shift_left_1 | 7.30 |
| B2 | keep|shift_left_2 | 7.00 |
| B2 | accelerate|keep_strips | 7.00 |
| B2 | decelerate|shift_left_1 | 6.70 |
| B2 | decelerate|keep_strips | 6.30 |
| label (strip) | keep|keep_strips | 32.30 |
| label (strip) | accelerate|keep_strips | 31.70 |
| label (strip) | decelerate|keep_strips | 18.30 |
| label (strip) | accelerate|unknown | 3.30 |
| label (strip) | keep|unknown | 3.00 |
| label (strip) | accelerate|shift_right_1 | 2.70 |

### Runtime

| obstacle_bin | n | verify_s | strips | build_s |
|---|---|---|---|---|
| (0, 10] | 114 | 0.08 | 12.32 | 2.77 |
| (10, 20] | 87 | 0.14 | 11.28 | 3.73 |
| (20, 30] | 54 | 0.21 | 13.41 | 7.45 |
| (30, 50] | 44 | 0.24 | 14.25 | 11.23 |
| (50, 200] | 1 | 0.21 | 14.00 | 16.64 |

LLM query time [s] (up to 6 requests sharing one GPU, see the single-request latency): lane 33.7 ± 10.3, strip 35.9 ± 9.8, strip_aggressive 44.3 ± 6.0, strip_cautious 44.6 ± 6.0, strip_rules 45.2 ± 5.3
Verification time per pair [s]: lane map 0.050 ± 0.026, strip map 0.148 ± 0.106.
