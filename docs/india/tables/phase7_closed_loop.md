Runs: 78 finished, 2 crashed (process error). dt = 0.2 s, 30 decisions per run, h = 8 (set-based), k = 3, qwen3:8b. Mean ± std over runs (one run per ego vehicle; 5 egos per setting). Success = 30 steps without an at-fault collision (with a road user ahead or beside). A recorded follower cannot react to the ego vehicle; when it runs into it from behind the hit is counted (rear hits), the follower is taken out of the replay and the run goes on.

### Table IV format

| experiment | runs | success_% | at-fault collisions | rear hits by followers (runs) | collision_free_steps | RIN_1_steps | RIN_2_steps | RIN_3_steps | RIN_4_steps | RIN_5_steps | success_steps | distance_m (successful) | fail_safe_% |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| E0 | 15 | 100.0 [80, 100] | 0 | 18 (6) | 30.0 ± 0.0 | 30.0 ± 0.0 | 27.7 ± 4.7 | 28.5 ± 5.7 | 30.0 ± 0.0 | 16.5 ± 13.5 | 12.9 ± 11.4 | 39.0 ± 25.9 | 35.6 ± 29.1 |
| E3 | 13 | 100.0 [77, 100] | 0 | 20 (9) | 30.0 ± 0.0 | 30.0 ± 0.0 | 27.1 ± 4.7 | 29.1 ± 3.3 | 30.0 ± 0.0 | 20.7 ± 14.0 | 18.0 ± 13.3 | 23.0 ± 18.3 | 22.6 ± 16.2 |
| E4 | 5 | 100.0 [57, 100] | 0 | 12 (4) | 30.0 ± 0.0 | 30.0 ± 0.0 | 27.0 ± 3.2 | 30.0 ± 0.0 | 30.0 ± 0.0 | 24.0 ± 13.4 | 21.2 ± 12.2 | 17.1 ± 3.8 | 24.0 ± 13.8 |
| E5 | 15 | 100.0 [80, 100] | 0 | 23 (11) | 30.0 ± 0.0 | 30.0 ± 0.0 | 27.5 ± 4.4 | 29.7 ± 1.0 | 30.0 ± 0.0 | 18.5 ± 13.8 | 16.5 ± 13.0 | 25.2 ± 19.1 | 24.7 ± 25.8 |
| B1 | 15 | 100.0 [80, 100] | 0 | 23 (10) | 30.0 ± 0.0 | 30.0 ± 0.0 | 27.9 ± 2.7 | 29.4 ± 1.6 | 30.0 ± 0.0 | 19.1 ± 13.5 | 17.3 ± 12.7 | 22.1 ± 11.0 | 16.7 ± 8.5 |
| B2 | 15 | 100.0 [80, 100] | 0 | 14 (7) | 30.0 ± 0.0 | 29.9 ± 0.3 | 28.1 ± 4.6 | 29.7 ± 1.3 | 30.0 ± 0.0 | 18.6 ± 13.3 | 16.6 ± 12.7 | 35.8 ± 16.0 | 25.3 ± 17.4 |

### Per setting (success %, fail-safe %, distance of successful runs)

| experiment | setting | runs | success_% | collisions | rear_hits | fail_safe_% | distance_m | v_mean |
|---|---|---|---|---|---|---|---|---|
| E0 | S1 | 5 | 100 | 0 | 5 | 26.7 ± 33.9 | 45.6 ± 25.0 | 7.58 ± 4.20 |
| E0 | S2 | 5 | 100 | 0 | 0 | 31.3 ± 27.2 | 48.6 ± 29.1 | 8.03 ± 4.91 |
| E0 | S3 | 5 | 100 | 0 | 13 | 48.7 ± 27.2 | 22.8 ± 19.5 | 3.69 ± 3.32 |
| E3 | S1 | 5 | 100 | 0 | 8 | 24.0 ± 21.3 | 20.4 ± 13.5 | 3.26 ± 2.21 |
| E3 | S2 | 4 | 100 | 0 | 4 | 22.5 ± 19.5 | 32.8 ± 29.6 | 5.33 ± 4.93 |
| E3 | S3 | 4 | 100 | 0 | 8 | 20.8 ± 7.4 | 16.4 ± 4.5 | 2.58 ± 0.71 |
| E4 | S3 | 5 | 100 | 0 | 12 | 24.0 ± 13.8 | 17.1 ± 3.8 | 2.69 ± 0.61 |
| E5 | S1 | 5 | 100 | 0 | 10 | 44.7 ± 37.3 | 14.8 ± 11.2 | 2.32 ± 1.82 |
| E5 | S2 | 5 | 100 | 0 | 4 | 8.0 ± 9.0 | 42.7 ± 23.6 | 6.98 ± 4.02 |
| E5 | S3 | 5 | 100 | 0 | 9 | 21.3 ± 1.8 | 18.2 ± 3.6 | 2.88 ± 0.60 |
| B1 | S1 | 5 | 100 | 0 | 9 | 14.0 ± 5.5 | 18.6 ± 9.7 | 2.96 ± 1.56 |
| B1 | S2 | 5 | 100 | 0 | 4 | 16.0 ± 10.4 | 29.6 ± 14.7 | 4.75 ± 2.40 |
| B1 | S3 | 5 | 100 | 0 | 10 | 20.0 ± 9.4 | 18.3 ± 3.1 | 2.89 ± 0.52 |
| B2 | S1 | 5 | 100 | 0 | 5 | 30.7 ± 27.6 | 29.7 ± 21.2 | 4.87 ± 3.56 |
| B2 | S2 | 5 | 100 | 0 | 3 | 24.7 ± 10.2 | 40.9 ± 16.1 | 6.69 ± 2.66 |
| B2 | S3 | 5 | 100 | 0 | 6 | 20.7 ± 11.4 | 36.8 ± 10.5 | 6.04 ± 1.77 |

### Rule robustness of G(rule) over a run (min over steps; > 0 satisfied) and rule relaxation (% of the steps with a verified action on which rules were dropped)

| experiment | RIN_1_rob | RIN_2_rob | RIN_3_rob | RIN_4_rob | RIN_5_rob | steps_with_dropped_rule_% | drop_RIN_1_% | drop_RIN_2_% | drop_RIN_3_% | drop_RIN_4_% | drop_RIN_5_% |
|---|---|---|---|---|---|---|---|---|---|---|---|
| E0 | 10.76 ± 8.90 | 0.79 ± 3.55 | 3.34 ± 3.05 | 5.36 ± 3.51 | -0.58 ± 1.23 | 0.0 ± 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| E3 | 10.15 ± 6.78 | -0.15 ± 2.86 | 3.52 ± 3.33 | 4.62 ± 6.13 | -0.01 ± 0.97 | 0.0 ± 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| E4 | 6.48 ± 6.33 | -0.83 ± 1.27 | 3.99 ± 1.53 | - | 0.36 ± 0.96 | 0.0 ± 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| E5 | 9.18 ± 8.87 | -0.30 ± 2.70 | 3.58 ± 2.99 | 4.76 ± 4.25 | 0.05 ± 0.87 | 8.3 ± 15.6 | 0.3 | 8.3 | 8.3 | 8.3 | 8.3 |
| B1 | 11.10 ± 9.23 | -0.21 ± 2.65 | 3.23 ± 3.10 | 4.59 ± 4.49 | 0.01 ± 0.77 | 0.0 ± 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| B2 | 6.12 ± 8.41 | 0.84 ± 3.70 | 3.42 ± 2.98 | 5.05 ± 4.67 | -0.09 ± 0.91 | 13.0 ± 16.4 | 1.4 | 11.1 | 11.8 | 11.8 | 13.0 |

### Runtime and robustness of the runner

| experiment | llm_s | verify_s (all candidates of a step) | emergency_stop_% | off_road_steps | llm_errors | step_errors |
|---|---|---|---|---|---|---|
| E0 | 27.71 ± 9.04 | 0.122 ± 0.152 | 24.4 ± 32.4 | 0 | 0 | 0 |
| E3 | 34.65 ± 10.69 | 0.256 ± 0.472 | 19.7 ± 14.9 | 0 | 0 | 0 |
| E4 | 42.74 ± 4.80 | 0.341 ± 0.173 | 16.7 ± 5.3 | 0 | 0 | 0 |
| E5 | 35.70 ± 9.90 | 0.546 ± 0.686 | 23.1 ± 25.8 | 0 | 0 | 0 |
| B1 | 34.88 ± 10.36 | 0.000 ± 0.000 | 12.4 ± 8.2 | 0 | 0 | 0 |
| B2 | - | 0.437 ± 0.382 | 12.7 ± 15.5 | 0 | 0 | 0 |

### Executed actions (% of steps)

| experiment | action | pct |
|---|---|---|
| E0 | decelerate|follow_lane | 52.00 |
| E0 | accelerate|follow_lane | 22.40 |
| E0 | keep|follow_lane | 20.40 |
| E0 | keep|right | 1.30 |
| E0 | accelerate|right | 1.30 |
| E0 | stop|follow_lane | 0.70 |
| E3 | decelerate|keep_strips | 46.50 |
| E3 | decelerate|shift_left_1 | 22.50 |
| E3 | stop|keep_strips | 5.60 |
| E3 | accelerate|keep_strips | 5.10 |
| E3 | accelerate|shift_left_1 | 4.90 |
| E3 | keep|keep_strips | 3.00 |
| E4 | decelerate|keep_strips | 58.00 |
| E4 | decelerate|shift_left_1 | 17.30 |
| E4 | stop|keep_strips | 9.30 |
| E4 | accelerate|keep_strips | 5.30 |
| E4 | accelerate|shift_left_1 | 2.70 |
| E4 | stop|shift_left_1 | 2.00 |
| E5 | decelerate|keep_strips | 51.30 |
| E5 | decelerate|shift_left_1 | 17.80 |
| E5 | keep|keep_strips | 8.70 |
| E5 | accelerate|keep_strips | 4.00 |
| E5 | stop|keep_strips | 3.60 |
| E5 | accelerate|shift_left_1 | 3.10 |
| B1 | decelerate|keep_strips | 44.20 |
| B1 | decelerate|shift_left_1 | 32.90 |
| B1 | accelerate|shift_left_1 | 4.40 |
| B1 | stop|keep_strips | 3.80 |
| B1 | decelerate|shift_right_2 | 3.60 |
| B1 | decelerate|shift_left_2 | 2.90 |
| B2 | decelerate|keep_strips | 34.40 |
| B2 | accelerate|keep_strips | 8.90 |
| B2 | accelerate|shift_left_1 | 6.70 |
| B2 | decelerate|shift_right_1 | 6.70 |
| B2 | keep|shift_left_1 | 6.20 |
| B2 | keep|keep_strips | 6.00 |

### Hypotheses

- H2: fail-safe rate E0 35.6 %, E3 22.6 %, E5 24.7 %; distance E0 39.0 m, E3 23.0 m, E5 25.2 m (all runs); collisions E3 0, E5 0.
- H4 (S3): fail-safe rate E4 24.0 %, E5 21.3 %.
- H5: collisions B1 0 vs E5 0; success steps B1 17.3 vs E5 16.5.
