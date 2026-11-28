# Active angle hold during insertion

## Paired design

This experiment uses the five Phase 1.5 boundary cells and action A with the **v1.1 cutting law** at v₀ = 5 mm/s. Each terrain and speed treatment uses the five original perturbation vectors and their seeds. Compare neutral lift and tilt valves after contact with active tilt correction during forward insertion. The five cells, two speed caps, two controllers, three terrain settings and five repeats give **300 runs**, or 150 paired comparisons. Both speeds use the Phase 1.6 extended approach and stopping profile. No lateral-yield change is present.

In the two pitch conditions, a short terrain ramp changes the front-wheel support height by ±46.1 mm, the 2.642 m wheelbase times tan(1°). The rear wheels and the bale stay on the original level plane in the tested insertion region. The plateau produces approximately ±1° of measured tractor pitch after the approach. This is a physical terrain disturbance. It also changes the position of the fork linkage and tire loads, so the disturbed runs include terrain effects besides pitch. The collision geometry and measured pitch are shared across each A/B controller pair.

## Controller and measurements

Both arms use the original alignment procedure before contact, including the paired entry perturbation. The target during insertion is the horizontal longitudinal direction toward the bale. The controller estimates tine elevation from **tractor pitch + lift angle + tilt angle + the fixed mount offset**. It uses the estimated angle and joint and chassis rates after contact. World tine elevation from carrier pose is measured independently for scoring.

The active controller uses a 0.04 s angle look-ahead and a 0.22° initiation deadband. It applies a corrective opening of 0.08–0.12 for up to 0.06 s and leaves at least 0.10 s at neutral before another pulse. Pulse commands end early if the projected error drops below 0.10° or changes sign. Lift stays neutral during driving insertion. Tilt returns to neutral through stopping and lifting. The six archived preflight runs used continuous correction to check pitch exposure and actuator behavior. In one of them continuous opening amplified angle deviation, motivating the short corrections and neutral intervals. [Preflight runs](angle_hold_controller_pilot/runs.csv)

Report successes using the existing insertion tolerance and the 0.20 m, three-second lift hold. Angle RMSE is relative to the target direction, computed per run from measured carrier elevation during the insert state. The tables use medians of per-run angle RMSE, 95th-percentile absolute error and valve effort. Valve effort includes mean absolute opening and the time integral of absolute opening in fraction-seconds. The equivalent tilt-cylinder torque is recorded separately, since a closed valve can still exert holding torque. Startup and alignment failures keep their outcome slots.

## Results

All **300 runs** completed using controller revision **135c684** and the opt-in v1.1 law from **ab2b289**. There were no startup retries or simulation errors. A measured angle trace exists for every run. All disturbed runs reached their intended pitch sign and exceeded 0.99° in magnitude during insertion. The median run spent roughly 50–66% of its insertion time at or above 0.8° in the prescribed direction.

**Active angle hold changed the tine angle but did not improve pickup in this experiment.** On flat ground, neutral succeeded in **28/50** runs and active tilt in **27/50**. The high-speed flat groups succeeded on the same 20 matched trials. At 0.20 m/s on flat ground, one pair succeeded only with neutral. No pair succeeded only with active tilt. Every run on the pitch tracks hit the 0.60 m push limit with either controller.

| Pitch | Speed (m/s) | Neutral success | Active success | Angle RMSE, neutral → active (°) | 95th-percentile absolute angle, neutral → active (°) | Median paired change in RMSE (°) |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| -1° | 0.20 | 0/25 | 0/25 | 0.213 → 0.757 | 0.297 → 1.300 | +0.512 |
| -1° | 1.20 | 0/25 | 0/25 | 0.225 → 1.688 | 0.337 → 2.166 | +1.454 |
| +0° | 0.20 | 8/25 | 7/25 | 0.235 → 0.165 | 0.251 → 0.173 | -0.087 |
| +0° | 1.20 | 20/25 | 20/25 | 0.202 → 0.210 | 0.215 → 0.217 | -0.041 |
| +1° | 0.20 | 0/25 | 0/25 | 0.628 → 0.213 | 0.865 → 0.316 | -0.449 |
| +1° | 1.20 | 0/25 | 0/25 | 0.709 → 0.411 | 0.940 → 0.697 | -0.392 |

The two error columns are medians of per-run statistics. The last column first subtracts neutral from active within each matched pair and then takes the median, so it can differ from subtracting the two group medians.

**At +1°**, the controller reduced errors at both speeds. Median final depth moved only **0.170 → 0.171 m** at 0.20 m/s and **0.271 → 0.273 m** at 1.20 m/s. **At −1°**, neutral already kept the tines closer to horizontal. Active control worsened the error, particularly at 1.20 m/s, where mean signed angle rose to a median of **+1.48°**. Median peak equivalent tilt torque also fell there, from **7.19 to 5.67 kN·m**. This is consistent with the controller opening the valve and leaving the stronger neutral-holding mode under load. These terrain trials combine a pitch change with a change in fork height and contact history, so the angle result alone does not identify the cause of the pickup failures. The estimator tracked the carrier angle with a median per-run RMSE of 0.123° even in that high-speed −1° active group.

[Summary figure](figures/angle_hold_summary.png) · [Center-point traces](figures/angle_hold_center_traces.png)

### Tilt valve effort

The columns below are medians across the 25 trials in each active group. Neutral commanded **zero tilt valve opening** throughout driving insertion in every run. The maximum active opening anywhere in the experiment was **0.12**. Zero median active effort on flat ground at 0.20 m/s reflects that 13 of the 25 runs stayed inside the pulse initiation rule throughout insertion.

| Pitch | Speed (m/s) | Active mean absolute opening | Active integrated opening (fraction·s) | Active time with valve open | Peak tilt torque, neutral → active (kN·m) |
| ---: | ---: | ---: | ---: | ---: | ---: |
| -1° | 0.20 | 2.8% | 0.135 | 30.3% | 6.40 → 6.14 |
| -1° | 1.20 | 4.1% | 0.056 | 39.0% | 7.19 → 5.67 |
| +0° | 0.20 | 0.0% | 0.000 | 0.0% | 0.53 → 0.53 |
| +0° | 1.20 | 0.7% | 0.005 | 8.3% | 0.53 → 0.53 |
| +1° | 0.20 | 1.0% | 0.040 | 12.8% | 2.00 → 2.07 |
| +1° | 1.20 | 2.7% | 0.027 | 33.3% | 2.35 → 2.27 |

### Success counts by boundary cell

Each entry is neutral / active, out of five runs for each controller.

| Ground μ | Cutting (N/tine) | −1°, 0.20 | −1°, 1.20 | Flat, 0.20 | Flat, 1.20 | +1°, 0.20 | +1°, 1.20 |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 0.20 | 135 | 0 / 0 | 0 / 0 | 0 / 0 | 3 / 3 | 0 / 0 | 0 / 0 |
| 0.25 | 135 | 0 / 0 | 0 / 0 | 4 / 3 | 5 / 5 | 0 / 0 | 0 / 0 |
| 0.25 | 165 | 0 / 0 | 0 / 0 | 0 / 0 | 4 / 4 | 0 / 0 | 0 / 0 |
| 0.30 | 195 | 0 / 0 | 0 / 0 | 2 / 2 | 4 / 4 | 0 / 0 | 0 / 0 |
| 0.35 | 225 | 0 / 0 | 0 / 0 | 2 / 2 | 4 / 4 | 0 / 0 | 0 / 0 |

[Runs](angle_hold/runs.csv) · [Per-run angle and effort](angle_hold/trial_metrics.csv) · [Per-cell summary](angle_hold/cells.csv) · [Controller and terrain settings](config.yaml)

The experiment stops at this report.
