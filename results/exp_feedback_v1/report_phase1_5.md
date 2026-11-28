# EXP_FEEDBACK_V1 · Phase 1.5

## Drive audit and preregistration

The historical audit used all 123 Phase 1 A traces that reached contact. During samples commanded at at least 0.195 m/s and loaded to at least 500 N axial resistance, the median X-speed tracking error was +0.00000015 m/s. The maximum logged axial resistance was 1,238 N, and 1,115 N occurred while tracking the near-0.20 m/s command within 0.01 m/s. This demonstrates push under the 0.5–1.0 kN insertion loads. A maximum drawbar force cannot be identified from those traces. The Ackermann controller commands rear axle velocity, with a ±2.0 m/s speed limit and ±1.0 m/s² acceleration limit. The driven joints have no configured finite effort limit. Wheel traction saturation and wheel torque were not separately instrumented in Phase 1, and the speed traces show no drive saturation under the observed insertion loads. A real tractor force limit would need a measured drawbar curve for the tractor and surface. [Drive plot](figures/phase1_5_drive.png) · [Repository drive model](../../docs/physics_parameters.md) · [Gazebo Ackermann documentation](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1AckermannSteering.html)

### Race estimate

Use corrected R from Phase 1. Predict bale acceleration as max(0, (R cos θ − μ_g(mg − R sin θ))/m). A tractor advancing at constant nominal speed v then gains relative depth v·t − a·t²/2. Compare its maximum before the bale travels 0.60 m with 0.60 m target depth. This idealization uses the speed cap through the race, and has no terminal braking, variation in load, velocity dependence or lift check.

A tip-up angle directs an axial force component upward on the bale, which reduces ground normal and ground hold. Tip-down raises ground normal and improves the axial-only hold estimate. Either sign can also load the passage walls if the physical fork trajectory departs from the passage axis. The resulting added axial friction is bounded by 0.40 times the added wall-normal load plus any change in confinement. The ground gets only μ_g times its normal gain. Consequently tip-down is predicted to help in the axial-only estimate, but it can hurt overall if the induced wall load overwhelms that gain. The CSV records the angle-induced axial ground-normal projection and uses zero incremental wall load as an explicit screening assumption. [Pre-run predictions](figures/phase1_5_predictions.csv)

### Execution rules

Use nominal angle plus the original pitch perturbation and retain the other Phase 1 perturbations, initial half-height and seed pairing. Both hydraulic valves return to neutral through contact and insertion. The 0.20 m/s controller and nominal 0° baseline use the original Phase 1 profile. The faster commands require extra run-up and use a terminal deceleration bound at the existing drive acceleration limit. The world, material, contact and drive configurations otherwise follow Phase 1. The physical speed is measured from the tractor's world X, including braking. Compare both depth-before-push and the complete lift-and-hold outcome. A condition passes with at least three of five.

The three sweep tables reference 285 run slots. Reusing the same matched treatment within multiple sweeps leaves 230 unique run rows, including 25 original Phase 1 A baselines and **205 new runs**. Original baseline errors, if any, retain their slots. The higher-speed controller, force diagnosis and readiness handshake are experimental and scoped to the feedback runner.

## Speed screening

All 205 planned new runs are present. The 25 exact Phase 1 A treatments supplied the horizontal 0.20 m/s baseline. The new core sweep produced 42 complete successes, 156 push-limit stops and seven alignment stops. Its simulation code and preregistration commit was **17a0d7b**. Supplementary runs for force illustrations and the cutting-gate test are reported separately from these counts.

| Ground μ | Cutting (N/tine) | 0.20 m/s | 0.40 m/s | 0.80 m/s | 1.20 m/s |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 0.20 | 135 | 0/5 | 0/5 | 0/5 | **3/5** |
| 0.25 | 135 | 3/5 | 4/5 | 4/5 | **5/5** |
| 0.25 | 165 | 0/5 | 2/5 | 2/5 | **4/5** |
| 0.30 | 195 | 1/5 | 2/5 | 2/5 | **4/5** |
| 0.35 | 225 | 2/5 | 3/5 | 3/5 | **4/5** |

The horizontal 1.20 m/s treatment passed all five cells under the 3-of-5 rule. All three faster horizontal treatments reached their nominal contact speed. At the center point, the improvement from 0/5 to 4/5 came with the extra run-up and faster stopping profile specified for the faster treatments. The low-speed control schedule stays in the comparison.

The race model agreed with **8/20** horizontal speed cells when the observed threshold was exactly 0.60 m and **12/20** when using the controller's 0.59 m acceptance threshold. The exact-depth model counted all five 1.20 m/s cells correctly. It also predicted depth at 0.40 and 0.80 m/s in some cells where the bale followed the tractor and hit the push guard. At 0.20 m/s, the controller can complete a pickup after recording a depth between 0.59 and 0.60 m. The CSV supplies both count definitions for every cell. The race estimate captures the benefit of having more travel speed available, while its constant-force, constant-speed assumptions are too optimistic at intermediate speeds.

[Speed sweep](figures/phase1_5_speed.png) · [Predicted and observed depth for every cell](figures/phase1_5_observed_vs_predicted.csv)

## Angle screening

At 0.20 m/s, **none of the 100 nonzero-angle treatments completed a pickup**. The 25 reused horizontal runs produced six successes. The seven pre-contact alignment stops were all commanded at +5°. The other 93 angled runs reached the bale and hit the push guard. At half height the +5° target is near the lower end of boom travel. The nominal tip height at the lower boom joint limit and +5° is about 0.453 m, close to the nominal 0.457 m entry height, and the height and angle perturbations can make the combined target difficult to reach. The archived alignment data do not establish a joint-limit cause for each stop.

The ground-normal changes had the opposite sign from the pre-registered axial projection. At the center point, adding +3° increased the early ground normal by about 434 N relative to horizontal and increased tine friction by about 235 N. At μ_g = 0.25 the extra normal gives only about 109 N of extra ground hold. With −3°, ground hold fell and tine friction increased. A tilted shaft advancing on a nearly horizontal trajectory develops loads transverse to the shaft and against the passage walls. Those loads can dominate the vertical projection of the axial cutting force. The table summarizes medians across trial medians during 0.05–0.30 m of driving insertion.

| Nominal angle | Actual angle at contact | Ground normal above weight (N) | Wall-normal load (N) | Tine friction (N) |
| ---: | ---: | ---: | ---: | ---: |
| +5° | +5.04° | +479 | 709 | 301 |
| +3° | +3.05° | +475 | 661 | 291 |
| 0° | +0.04° | +41 | 70 | 56 |
| −3° | −2.92° | −281 | 406 | 172 |
| −5° | −4.87° | −298 | 464 | 189 |

At the 0.20 m/s cap, the legacy approach schedule also delivered roughly 0.19 m/s at −3° and 0.17 m/s at −5° at the center point. The faster crossed treatments reached their nominal contact speeds at these angles and still failed. The 25-cell angle screening prediction matched **8/25** on exact depth and **9/25** on the 0.59 m acceptance threshold.

The angle force panel uses a separate replay of the horizontal μ_g = 0.25, 135 N/tine reference with the new ground-X logger. The first replay hit the push limit. The other two passed under the same settings as their respective successful Phase 1 counterparts. The plotted replay uses perturbation 2, paired against the +3° failure. All three replay outcomes are in the run table and leave the original baseline counts intact.

[Angle sweep](figures/phase1_5_angle.png) · [Success and failure force traces for each sweep](figures/phase1_5_forces.png)

## Center speed × angle

| Speed | +3° | 0° | −3° | −5° |
| ---: | ---: | ---: | ---: | ---: |
| 0.20 m/s | 0/5 | 0/5 | 0/5 | 0/5 |
| 0.40 m/s | 0/5 | 2/5 | 0/5 | 0/5 |
| 0.80 m/s | 0/5 | 2/5 | 0/5 | 0/5 |

The center point reproduced the qualitative operator contrast at the tested faster caps. Horizontal insertion sometimes worked while the three angled settings pushed the bale even at 0.80 m/s. At 0.20 m/s the screen found no angle that recovered the center point. Horizontal at 1.20 m/s in the separate speed screen passed four of five. Field speed and entry angle have not been measured here, so this is evidence for a plausible simulated regime with a speed and angle dependence.

[Center speed × angle](figures/phase1_5_speed_angle.png)

## Housekeeping

### Startup handshake

The Phase 1 startup logs show intermittent partial discovery. Gazebo could already be publishing telemetry while the Python side was missing the material stream, a drive subscription or one or both valve subscriptions. The prior runner waited on the original discovery registrations and restarted the whole server after 60 s. The new handshake refreshes unmatched registrations every two seconds, requires all command subscribers and fresh pose and telemetry, and sends neutral commands while that readiness persists for 0.10 s of simulation time. It retains process-level retry as a fallback.

Phase 1 required retries in **59/250 runs (23.6%)**, for 70 total retries, and three ultimately failed startup. Phase 1.5 required **0/205 retries** and had zero startup errors at the same six-worker concurrency. The handshake logged one refresh cycle in 189 runs and two in 16. The Phase 1 and Phase 1.5 workloads differ, so these are observed reliability rates rather than a randomized comparison.

### Phase 1 B split by actual press

The derived `pressed` column is true when a recorded press-state sample has a downward lift-valve command. The Phase 1 startup error has no observed press state.

| B group | Runs | Success | Push limit | Startup error |
| --- | ---: | ---: | ---: | ---: |
| Pressed | 85 | 16 (18.8%) | 69 | 0 |
| Never pressed | 39 | 0 | 39 | 0 |
| Unknown | 1 | 0 | 0 | 1 |

The 39 runs without a press hit the push limit before 0.10 m. The pressed subset is selected by shallow entry and stopping, so its 18.8% rate does not isolate the effect of pressing.

### Cutting-gate pilot

The isolated branch `exp/feedback-v1-cutting-hysteresis` at **f642e19** used a 10 ms history of virgin tip advance. The gate opened above 1.0 mm, stayed open above 0.5 mm, and closed if the tip left the material or retracted more than 0.5 mm from its historical maximum. The pilot used center A, 0.20 m/s, horizontal, seed 16525 and zero perturbation, matching the Phase 0.5 1 ms reference.

| Insertion metric | Original gate | Hysteresis pilot |
| --- | ---: | ---: |
| Cutting active during forward sliding above 0.03 m/s | 95.2% | 92.5% |
| Cutting active over all driving-insertion steps | 96.5% | 50.1% |
| Mean cutting over driving insertion | 634 N | 327 N |
| Axial jumps above 200 N within 5 ms | 640 | 9 |
| Outcome | Push limit | Success |

The pilot reduced chatter and materially decreased the average load, so its pickup success cannot be attributed to smoothing alone. A gate intended only to suppress chatter would also need to check mean cutting force or cutting work against the original. The prototype plugin was built separately and used only in this one run. [Pilot inputs and raw records](force_traces/p15_cutting_hysteresis/)

### Two-cylinder load estimate

Use the unloaded lift and tilt effort baselines from immediately before contact. At the nominal midpoint of target overlap, the horizontal and vertical moment arms about the two pivots are known from the carrier pose and boom geometry. For each pivot, the effort change is r_x times downward force on the bale plus r_z times forward force on the bale. Solving the two equations yields the estimated downward and axial loads. The comparison uses the same 27,224 finite driving-insertion samples from the new core grid.

| Comparison | Mean estimate error (N) | RMSE (N) |
| --- | ---: | ---: |
| Lift only vs. measured downward load | −361 | 380 |
| Two cylinders vs. measured downward load | +1 | 78 |
| Two-cylinder axial vs. material world-X force | −47 | 290 |

The two-cylinder estimate substantially reduced the vertical error in this simulation. The axial estimate still has appreciable error. The lever arms assume a fixed representative contact point and a quasi-static planar load, while the actual force distribution moves along the tines.

## Recommendation and stop

Use **A with a nominally horizontal entry** as the forward action. For Phase 2, retain **0.20 m/s at 0°** as the reference where it must refine Phase 1's existing boundary. If Phase 2 is intended to map the faster operator-like regime, use **1.20 m/s at 0°** as a separately labeled A condition so the success surfaces can be compared. Keep B as a historical comparator or a small matched control, given its lower Phase 1 success and higher measured cost. Treat 0.40 and 0.80 m/s as transition conditions. The tested ±3° and ±5° conditions gave no evidence for using nonzero tilt as the primary action.

Run screen analysis with `.venv/bin/python -B spear_handling/experiments/feedback_v1/analyze15.py`. The [run table](runs.csv) contains the commanded settings, actual driving-insertion mean and minimum speeds, startup counts and derived press flag. [Configuration and assumptions](config.yaml) · [50 Hz traces](timeseries/)

Phase 1.5 ended here. Phase 2 was not started.
