# EXP_FEEDBACK_V1 · Phase 0.5 force diagnostic

**Finding.** At the center point, the embedded spear model pushes the bale. The ground opposes motion at the configured friction ratio of 0.25. The earlier 43–98 N resistance values and B's 1,654 N peak were readings of compressive wall-normal load from a mislabeled field. The corrected center B peak was 1,289 N of axial resistance, comprising 660 N of cutting and 629 N of tine friction.

The five headless runs used seed 16525 and code commit `6ca90b3913ca819183f7a0711e85bfaf277eece6`. Center A and B share a 300 kg bale, μ_g = 0.25 and 165 N cutting force per tine. The other three runs use μ_g = 2.0 and the original three cutting settings. The logger reads the solver outputs at the existing 1 ms physics step and stores both sides of every reported rigid contact wrench involving the bale, plus the material model's resultant on the bale. Physics and original scenario defaults retain their existing settings.

## A · horizontal force balance and effective ground friction

Positive X is the insertion direction. For each step, subtract the previous bale X velocity from the current velocity and multiply by 300 kg / Δt. Compare that with the sum of the signed X components of the material resultant and all rigid wrenches on the bale. The native contact log includes collision names, so the ground, rigid shafts and any carrier or chassis contact can be identified independently.

| Quantity during forward sliding | Median |
| --- | ---: |
| Embedded-material force on bale, X | +769.1 N |
| Ground force on bale, X | −735.4 N |
| Ground force on bale, Z | +2,941.8 N |
| Rigid shaft force, X | 0 N |
| Carrier or other rigid force, X | 0 N |
| Bale mass × acceleration, X | +33.4 N |

The only rigid counterpart observed was `ground_collision`. The embedded-material resultant accounts for the forward push. Across 9.033 s of material engagement, the horizontal force balance RMSE was **0.75 N**, with a maximum residual of 34.8 N. During the 6.667 s selected sliding window, the RMSE was below **10⁻⁸ N** at the precision of the logs. Component medians summarize each independently and need not add exactly.

Sliding means positive overlap, forward bale speed above 0.03 m/s and ground normal above 500 N. The median signed `ground Fx / ground Fz` was **−0.250000**. The tangential magnitude divided by the normal force was **0.250000** throughout that window to six decimals. A exceeded the ground's roughly 735 N sliding resistance through the embedded model, reaching 0.486 m insertion and 0.601 m push before the push guard stopped the run.

## Cutting and tine friction

[EmbeddedSpear.hh](../../spear_handling/src/EmbeddedSpear.hh) applies cutting to a tine when the physical tip is inside the clipped bale segment, advances beyond its previous maximum along the passage's reference axis by more than 10⁻⁷ m, and has positive local axial velocity relative to the bale. The cutting term ramps as `F_cut × min(1, overlap / 0.02 m)`. Four tines with at least 0.02 m overlap, all entering virgin material, therefore contribute `4 × F_cut`. Cutting can switch off when the bale follows the tool, a tine retraces a passage, or tip advancement otherwise stops. [Material model documentation](../../docs/spear_material_model.md)

Shaft friction is calculated separately for each active segment. The axial bristle spring and damper produce a signed trial force, clamped at `μ × (wall normal + confinement per metre × embedded length)`. The model uses μ = 0.40 for positive axial trial force and 0.30 for reverse trial force. The wall normal is the sum of local compressive magnitudes around the shafts. The external downward load is inferred from ground reaction minus weight.

The Phase 0 Python logger read packet index 14, the wall-normal sum, when it recorded axial force. Index 13 is the signed total axial force and index 16 is cutting. The corrected experiment records signed tine friction as total axial force minus cutting, with positive resistance defined as force resisting forward motion of the spears. The original 43–98 N load values therefore cannot establish a cutting duty cycle or an axial resistance.

| Commanded cutting per tine | Cutting, all tines | Signed tine friction | Total axial resistance | Wall-normal load |
| ---: | ---: | ---: | ---: | ---: |
| 105 N | 420.0 N | 80.9 N | **500.9 N** | 62.4 N |
| 165 N | 660.0 N | 92.3 N | **752.3 N** | 90.9 N |
| 225 N | 900.0 N | 93.8 N | **993.8 N** | 94.6 N |

These are depth-weighted means over 0.10–0.60 m in the three μ_g = 2.0 runs, using first-passage depth interpolation on the same 501-point grid as Phase 0. Cutting stayed at four times the commanded per-tine value throughout the depth grid in all three runs. At the center cutting setting the corrected resistance is 752.3 N, close to the 735 N nominal holding force. Future comparisons with a predicted boundary should use this corrected axial series.

## B · why pressing increased the push

The center B replay increased the measured downward load by **1,016 N** during the press. It reached **0.237 m insertion** and **0.602 m push** before the same guard as A. At the post-press peak, the 1 ms logger measured the following.

| B post-press peak term | Value |
| --- | ---: |
| Total axial resistance | **1,289.1 N** |
| Virgin cutting | 660.0 N |
| Tine friction | 629.1 N |
| Compressive wall-normal load | 1,648.6 N |
| Insertion-branch friction cap across shafts, including confinement | 697.1 N |

The replay's highest post-press wall-normal reading was **1,654.8 N**. At that instant the actual axial force was **1,288.1 N**, split into **660.0 N cutting** and **628.1 N friction**. Phase 0 retained only the mislabeled wall-normal series, so its exact historical cutting/friction split cannot be recovered. The replay supplies both components directly.

During driving insertion, median tine friction increased from **29 N before the press to 621 N after it**. Median compressive wall-normal load increased from **50 N to 1,598 N**. At the resistance peak the measured friction was **90% of the 697 N cap**, which includes the model's confinement term. The median post-press ratio of tine friction to wall normal plus confinement was **0.366**, below the coefficient of 0.40 because the cap is a bound on the bristle force. At the nearby 50 Hz peak sample the ground normal was 4,258 N, giving about 1,065 N of ground hold at μ_g = 0.25. Shaft resistance reached 1,289 N. The press strengthened ground hold and raised shaft friction enough that B pushed the bale at a much shallower depth than A.

## Lift and startup behavior

The lift valve now returns to neutral when the bale bottom reaches **0.25 m**, and success still requires clearance of at least **0.20 m throughout a 3 s hold**. All three high-friction runs passed, with minimum hold heights between 0.248 and 0.250 m. Center A and B reached the push limit before lift.

On startup timeout, the runner can retry up to twice with the same inputs and seed in a fresh process and Gazebo partition. The summary records `startup_retries` and, when present, the timeout reason and attempt directory. All five reported runs recorded zero retries. An isolated runner check exercised timeout followed by success, retry exhaustion, and an error after startup. The existing suite passed 101 Python tests and two C++ tests.

## Files and replay

- [Force figure](figures/phase0_5_forces.png)
- [Run table](runs.csv) and [configuration](config.yaml)
- [Compressed 1 ms force and contact records](force_traces/) and [50 Hz controller traces](timeseries/)

From the repository root, build with `cmake --build spear_handling/build -j2`, run `.venv/bin/python -B spear_handling/experiments/feedback_v1/batch.py --workers 3 --force-diagnostic`, then run `.venv/bin/python -B spear_handling/experiments/feedback_v1/analyze_force.py`. The batch skips IDs already present in the run table. This diagnostic stopped before Phase 1.
