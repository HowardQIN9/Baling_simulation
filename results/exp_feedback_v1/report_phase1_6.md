# EXP_FEEDBACK_V1 · Phase 1.6

## Fixed speed, two control profiles

The same five Phase 1 perturbations and seeds were paired at each of the five boundary cells. Both groups commanded horizontal action A at a 0.20 m/s cap. The extended profile adopts the Phase 1.5 run-up formula, adding 0.133 m at this cap, and its 1 m/s² stopping bound. The original controller starts easing off the cap at roughly 0.35 m insertion because of its remaining-depth gain. The extended stopping bound permits the cap until about 0.58 m when the bale stays still. This comparison changes the run-up and terminal controller together.

| Ground μ | Cutting (N/tine) | Original profile | Extended profile | Paired failures recovered |
| ---: | ---: | ---: | ---: | ---: |
| 0.20 | 135 | 0/5 | 0/5 | 0 |
| 0.25 | 135 | 3/5 | 4/5 | 1 |
| 0.25 | 165 | 0/5 | 1/5 | 1 |
| 0.30 | 195 | 1/5 | 2/5 | 1 |
| 0.35 | 225 | 2/5 | 2/5 | 0 |
| **Total** | | **6/25** | **9/25** | **3** |

No previously successful pair changed to failure in this comparison. The profile accounts for part of the Phase 1.5 gain. The horizontal 1.20 m/s treatments with the same extended profile still scored **20/25**, compared with **9/25** at 0.20 m/s. At the center point the counts were **4/5** and **1/5**. The run-up distance scales with cap in both extended conditions, so this compares speed treatments using the same control law and enough space to accelerate. This design does not isolate the run-up distance from terminal braking.

[Paired profile results](figures/phase1_6_profiles.csv) · [Control and angle figure](figures/phase1_6_profile_angle.png)

## Angle tolerance at the center cell

Center means μ_g = 0.25 and 165 N/tine. Both speeds use the extended profile with the original five paired perturbations. The horizontal 0.20 m/s rows are also in the profile comparison. Horizontal 1.20 m/s reuses the identical Phase 1.5 runs.

| Nominal entry offset | 0.20 m/s | 1.20 m/s |
| ---: | ---: | ---: |
| -2° | 0/5 | 0/5 |
| -1.5° | 0/5 | 0/5 |
| -1° | 0/5 | 0/5 |
| -0.5° | 1/5 | 1/5 |
| +0° | 1/5 | 4/5 |
| +0.5° | 0/5 | 4/5 |
| +1° | 0/5 | 1/5 |
| +1.5° | 0/5 | 0/5 |
| +2° | 0/5 | 0/5 |

**At 1.20 m/s the largest passing offset was +0.5°**, tip up, at 4/5. A 0° command also passed at 4/5. A +1° or −0.5° command each fell to 1/5. The negative-side tolerance therefore lies inside the first tested 0.5° step, and no nonzero symmetric tolerance passed. At 0.20 m/s no setting met 3/5, including the horizontal command.

The angles in the table are nominal commands with the five original pitch perturbations superimposed. Among successful runs at nominal 0° and +0.5° at 1.20 m/s, measured contact angles ranged from **−0.11° to +0.60°**. The four failures commanded at −0.5° entered at about **−1.14° to −0.38°**. Its one successful run entered at **+0.002°**. This supports a requirement to resolve and control offsets smaller than **0.5° on the tip-down side**. It does not establish a validated symmetric sensor-accuracy specification. The sensing error, actuator tracking and variation in the entry pose share that allowance.

[Angle data with measured entry ranges](figures/phase1_6_angles.csv)

## Transverse stiffness diagnostic

These 30 runs executed in the separate `exp/feedback-v1-stiffness` worktree at **9806b84**. Only the per-world transverse stiffness changed from its nominal 200,000 N/m². The damping, bearing cap, drive profile and other physics parameters retained their original values. Early wall load and tine friction are medians across per-run medians in the common 0.05–0.15 m insertion band. Peak wall load is the median of per-run insertion peaks. The band includes all five runs per group.

| Angle | Stiffness | Early wall load (N) | Peak wall load (N) | Early tine friction (N) | Successful pickups |
| ---: | ---: | ---: | ---: | ---: | ---: |
| +0° | ×0.5 | 61 | 259 | 41 | 4/5 |
| +0° | ×1 | 86 | 379 | 50 | 4/5 |
| +0° | ×2 | 137 | 490 | 71 | 3/5 |
| +3° | ×0.5 | 311 | 2057 | 139 | 0/5 |
| +3° | ×1 | 455 | 2593 | 197 | 0/5 |
| +3° | ×2 | 705 | 3128 | 281 | 0/5 |

At +3°, halving stiffness reduced the early wall load from **455 N to 311 N** and the tine friction from **197 N to 139 N**. All five runs still hit the push limit. Doubling stiffness increased early wall load to **705 N** and tine friction to **281 N**. Horizontal insertion remained above the pass criterion at each stiffness. Its count fell from 4/5 at nominal stiffness to 3/5 at ×2. The tested tilted condition is sensitive in force and insensitive in its binary outcome across this range.

[Stiffness measurements](figures/phase1_6_stiffness.csv)

## Speed costs in the Phase 1.5 horizontal screen

Each entry reports **median / maximum** of the per-run peaks across 25 runs. Axial force is positive forward resistance. Tractor deceleration and bale acceleration come from unsmoothed finite differences of position at 50 Hz, from first contact through insertion and braking before lift. Push is the run's maximum bale displacement. These are sampled peaks, and brief sub-sample events can be missed.

| Cap (m/s) | Successes | Axial resistance (N) | Tractor deceleration (m/s²) | Forward bale acceleration (m/s²) | Push (m) |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 0.20 | 6/25 | 812 / 1,238 | 0.155 / 0.165 | 0.140 / 0.376 | 0.601 / 0.604 |
| 0.40 | 11/25 | 887 / 1,324 | 0.881 / 1.001 | 0.333 / 0.771 | 0.601 / 0.606 |
| 0.80 | 11/25 | 940 / 1,328 | 1.000 / 1.000 | 0.308 / 1.068 | 0.600 / 0.608 |
| 1.20 | 20/25 | 960 / 1,420 | 1.000 / 1.000 | 0.391 / 1.156 | 0.187 / 0.604 |

Faster treatments had higher peak loads and braking demand. The successful 1.20 m/s runs pulled down median push even though a failure could still exceed the 0.60 m guard. The 0.20 m/s row in this table is the original low-speed control profile. The higher-speed rows are the extended profile used in Phase 1.5.

[Per-run cost data](figures/phase1_6_speed_cost.csv)

## Velocity-regularized cutting pilot

The isolated branch `exp/feedback-v1-cutting-velocity` at **ab2b289** replaces the previous hysteresis proposal for this test. It multiplies the original cutting magnitude by `tanh(v_rel / v0)` using positive shaft-relative tip speed. It retains the virgin-material test, the 0.02 m entry ramp and zero cutting on withdrawal. Each variant ran one center A trial at 0.20 m/s using the original controller, seed 16525 and zero perturbations. The original reference is the archived Phase 0.5 1 ms trace.

Jumps exceed 200 N within 1–5 ms in driving insertion. The acceptance window is ±5% around the original mean cutting during forward sliding above 0.03 m/s with positive overlap.

| v0 (mm/s) | Axial jumps | Mean cutting while sliding (N) | Change | Mean cutting during insertion (N) | Outcome |
| ---: | ---: | ---: | ---: | ---: | --- |
| Original | 640 | 628.3 | — | 633.6 | Push limit |
| 1 | 0 | 616.6 | −1.86% | 625.1 | Push limit |
| 3 | 0 | 610.9 | −2.77% | 620.3 | Push limit |
| 5 | 0 | 633.3 | +0.79% | 632.5 | Success |

All three met the force-preservation criterion and eliminated the measured jumps in their individual trials. The 5 mm/s trial is a candidate for repetition because its mean cutting was closest to the reference and it passed pickup. The single success cannot establish a success-rate gain. The prototype was excluded from all screening runs and remains on its separate branch.

[Cutting pilot comparison](figures/phase1_6_chatter.csv) · [Runs and prototype inputs](runs.csv)

## Completion

The profile and angle screens completed 105 new runs at commit **9806b84**. The separate stiffness screen completed 30. The three cutting trials used **ab2b289**. All 138 runs are recorded, with no startup retries or simulation errors. The 101 existing Python tests and both spear C++ tests passed. The cut prototype and the stiffness overrides were confined to their diagnostic runs.

Phase 1.6 ended at this report. Phase 2 was not started.
