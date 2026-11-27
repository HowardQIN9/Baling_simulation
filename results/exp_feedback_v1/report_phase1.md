# EXP_FEEDBACK_V1 · Phase 1

## Pre-grid spike analysis

The existing center A and B logs were sampled at each 1 ms physics step. A jump exceeds 200 N in absolute axial force change in the preceding 1–5 ms. After a detection the detector restarts from the new sample, counting separate drops and rebounds. Cutting and material engagement come from the 1 ms log. Controller mode and valve changes use the aligned 50 Hz controller log, with a ±20 ms association window. Causes can overlap. Ground was the only rigid counterpart.

| Jump association | A | B |
| --- | ---: | ---: |
| Cutting switched on | 320 | 1,259 |
| Cutting switched off | 320 | 1,260 |
| Material contact start/end | 0 | 0 |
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

<!-- GRID_RESULTS -->
