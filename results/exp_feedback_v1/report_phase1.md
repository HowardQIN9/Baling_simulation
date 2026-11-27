# EXP_FEEDBACK_V1 · Phase 1

## Pre-grid spike analysis

The existing center A and B logs were sampled at each 1 ms physics step. A jump exceeds 200 N in absolute axial force change in the preceding 1–5 ms. After a detection the detector restarts from the new sample, counting separate drops and rebounds. Cutting and material engagement come from the 1 ms log. Controller mode and valve changes use the aligned 50 Hz controller log, with a ±20 ms association window. Causes can overlap. Ground was the only rigid counterpart.

| Jump association | A | B |
| --- | ---: | ---: |
| Cutting switched on | 320 | 1,259 |
| Cutting switched off | 320 | 1,260 |
| Material or rigid contact start/end | 0 | 0 |
| Controller mode change | 0 | 0 |
| Lift or tilt valve change | 0 | 0 |
| Other or unclassified | 0 | 0 |
| **Total** | **640** | **2,519** |

**The traces reject whole-bale stop-and-restart as the mechanism.** During forward sliding above 0.03 m/s, cutting interruptions lasted one physics step, then cutting resumed while the bale was still moving. Median speed at the off/on edges was 0.0913/0.0914 m/s for A and 0.1987/0.1995 m/s for B. Cutting was active for 95.2% of A's sliding steps and 69.1% of B's. B also switched outside the sliding window. The model's cutting gate requires positive local tip velocity and advancement beyond the historical maximum. These logs do not distinguish which subcondition disabled cutting on each step.

[Two-second plots](figures/phase1_spikes.png) show cutting, tine friction, bale velocity and tip advance. Bale-relative depth comes from 50 Hz samples interpolated onto the 1 ms time grid, and the world-X proxy adds bale X. [Jump event CSV](figures/phase1_spike_events.csv)

## Predictions registered before the grid

The three corrected Phase 0.5 measurements and two supplemental measurements at μ_g = 2.0 use first-passage depth interpolation over 0.10–0.60 m.

| Cutting (N/tine) | Cutting (N) | Tine friction (N) | Total R (N) | A boundary μ_g | B boundary μ_g |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 105 | 420 | 80.9 | 500.9 | 0.170 | 0.268 |
| 135 | 540 | 77.8 | 617.8 | 0.210 | 0.296 |
| 165 | 660 | 92.3 | 752.3 | 0.256 | 0.328 |
| 195 | 780 | 89.0 | 869.0 | 0.296 | 0.356 |
| 225 | 900 | 93.8 | 993.8 | 0.338 | 0.386 |

A is predicted to hold the bale where μ_g > R/(mg), with m = 300 kg and g = 9.8 m/s². The predicted change in B's margin is μ_g·ΔF_ground − μ_ins·ΔN_wall. Center B driving medians before and after pressing give ΔF_ground = 1,238.7 N and ΔN_wall = 1,547.8 N. At μ_ins = 0.40, the estimate adds 619.1 N of tine friction, so B helps the force margin only for **μ_g > 0.500**. With a sustained 1,000 N increase in ground reaction instead, break-even would be 0.619. The B boundary is (R + 619.1)/(mg + 1,238.7). This uses center-point press increments across the grid and the friction-cap increase as a proxy for added friction. Shallow-entry failure, transient cutting and payload retention are outside this force prediction.

[Prediction lines](figures/prediction_lines.csv)

## Grid protocol

Five friction levels × five cutting levels × A/B × five shared perturbations gives 250 runs with the corrected axial channel. [Configuration and perturbations](config.yaml)

An action passes a cell with at least three of five successful insertion-and-hold runs. Mark cells with at least three B no_shallow outcomes. Compare paired cost on perturbations with successful A and B within cells where both actions pass. Compare predictions to the three-of-five result for each action. Simulation errors retain their slots and are reported separately.

## Grid results

All 250 planned rows are present and every perturbation and seed matches its paired inputs. The grid used run commit `f4cf7e0bd7aca25b027b0278c1e7b3effcf03e9a`, which already contained the prediction CSV. A succeeded in **40/125 runs (32.0%)** and B in **16/125 (12.8%)**. These rates describe the equally weighted grid, with simulation errors included in the denominators. The grid contained successful and unsuccessful regions, so the range remained as registered. The 247 runs that reached contact recorded 127,672 samples with no gaps in their 50 Hz sample sequence. The signed axial channel equals the negative of cutting plus signed tine friction in every recorded sample.

| Cell category (at least 3/5) | Cells |
| --- | ---: |
| Both succeed | 4 |
| Only A | 5 |
| Only B | 0 |
| Both fail | 16 |

Four cells passed both actions. They were (μ_g, cutting N/tine) = (0.30, 105), (0.35, 105), (0.35, 135), and (0.35, 165). Of 125 paired trials, 26 passed only A, one passed only B, 14 passed both, 81 failed both, and three contained a simulation error. The single B-only pair was μ_g = 0.35, 135 N/tine, perturbation 3, where A hit the push limit and B passed. A separate B success paired with an A startup error is counted among the three error pairs.

### Predicted versus observed regions

The corrected predicted lines agreed with **22/25 A cells** and **24/25 B cells** under the 3-of-5 rule. All disagreements were cases where the static model predicted sufficient hold but the observed success count was below three.

| Action | μ_g | Cutting (N/tine) | Observed successes |
| --- | ---: | ---: | ---: |
| A | 0.20 | 105 | 2/5 |
| A | 0.30 | 195 | 1/5 |
| A | 0.35 | 225 | 2/5 |
| B | 0.30 | 135 | 0/5 |

A's disagreements are near its predicted line. The B disagreement at μ_g = 0.30 and 135 N/tine lies just above the predicted 0.296 boundary. The affected trials reached the push limit. The model uses depth-averaged resistance and a single center-point press increment, while the controller and force gate act during a time-varying insertion. The data show that the static line can overpredict complete success near the transition. The predicted B break-even μ_g ≈ 0.50 lies outside the scanned range, so the grid does not test that threshold directly.

[Cell success counts, regions and prediction lines](figures/phase1_boundary.png)

### Failure patterns and startup

| Outcome | A | B |
| --- | ---: | ---: |
| push_limit | 83 | 108 |
| no_shallow | 0 | 0 |
| stalled | 0 | 0 |
| downforce_limit | 0 | 0 |
| drop_after_lift | 0 | 0 |
| timeout | 0 | 0 |
| safety_limit | 0 | 0 |
| sim_error | 2 | 1 |

The push limit dominated. B reached it before the 0.10 m checkpoint in 39 trials. The controller gives the push guard priority, so those rows have `push_limit` and a false `reached_shallow` flag. No cell had a majority of the formal `no_shallow` outcome, which is used when the time budget expires below the shallow depth.

The runner made 70 automatic retries across 59 trials. Three runs exhausted both retries at startup. Their IDs are `p1_mu0.15_fc165_B_k2`, `p1_mu0.30_fc105_A_k3`, and `p1_mu0.35_fc105_A_k5`. Timing out reflected missing drive and valve subscriptions or the material telemetry topic. All attempt reasons and paths are retained in [runs.csv](runs.csv).

[Failure counts per cell and action](figures/phase1_failures.png)

### Cost when both actions succeed

The table reports A/B medians among the paired successes in each cell. Across those 14 pairs, B added a median **4.29 s**, **0.018 m** peak displacement and **1,423 N** peak downward load.

| μ_g | Cutting (N/tine) | Shared successes | A time (s) | B time (s) | A push (m) | B push (m) | A peak load (N) | B peak load (N) |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 0.30 | 105 | 3 | 13.740 | 18.020 | 0.112 | 0.130 | 155.102 | 1565.724 |
| 0.35 | 105 | 4 | 13.750 | 18.050 | 0.112 | 0.129 | 126.061 | 1542.259 |
| 0.35 | 135 | 4 | 13.750 | 18.020 | 0.112 | 0.129 | 193.566 | 1531.972 |
| 0.35 | 165 | 3 | 13.760 | 18.060 | 0.112 | 0.129 | 123.403 | 1536.112 |

[Paired cost comparison](figures/phase1_cost.png)

### Cylinder estimate

The errors below use every available finite B sample. Mean error is estimated minus measured load. The samples are serially correlated and the errors summarize the recorded sample distribution.

| Controller state | Samples | Mean error (N) | RMSE (N) |
| --- | ---: | ---: | ---: |
| press and settle | 13,133 | -13 | 105 |
| driving insertion | 54,675 | -380 | 429 |
| other states | 6,706 | -408 | 437 |

Cylinder load tracked the ground-derived value more closely during braking, pressing and settling than during driving insertion. The moving estimates tended to be low by about 380 N. The observed difference matters for using this channel to make decisions while driving.

[Ground and cylinder load comparison](figures/phase1_fn_tracking.png)

## Reproduction and stop

The runner is `.venv/bin/python -B spear_handling/experiments/feedback_v1/batch.py --workers 6 --phase1`. It requires the committed prediction file and skips run IDs already in the table. The analysis command is `.venv/bin/python -B spear_handling/experiments/feedback_v1/analyze_grid.py`. The configuration contains the realized perturbation vectors as well as the generating seed and run assumptions. [50 Hz run traces](timeseries/)

Phase 1 ended here. Phase 2 was not started.
