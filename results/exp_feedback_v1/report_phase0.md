# EXP_FEEDBACK_V1 · Phase 0

> Phase 0.5 found that the historical `axial_force_on_spear_n` column read the compressive wall-normal load field. The 43–98 N resistance values and the 1,654 N B peak were both wall-normal readings. Use the corrected force and resistance measurements in [report_phase0_5.md](report_phase0_5.md). The original outcomes, depth, displacement and ground-reaction measurements retain their original meanings.

Phase 0 checks repeatability, whether each action can execute, and whether the simulation can measure the forces needed for the prediction. Phase 1 requires approval after review.

## Repository mapping

| Experiment item | Repository parameter, implementation or signal |
| --- | --- |
| Flat ground and long-side approach | `worlds/simple_tractor.sdf` ground and tractor; `generate.py::generate` places the bale along +X with its long axis along Y. The generated trial world removes the second bale. |
| 300 kg and lateral offset | `spear_handling/config.json` → `bale.mass`, `test.bale_y` |
| Ground friction and cutting | `friction.bale_ground` sets the native bale/ground pair coefficient in `SpearContact.cc`; `interaction.cutting_force` sets the per-tine force in `EmbeddedSpear.hh`. |
| Fixed material and spear geometry | Full generator inputs in [config.yaml](config.yaml). Four elliptical 1 m shafts, 0.10 × 0.04 m section, insertion friction 0.40 and withdrawal friction 0.30. Transverse stiffness/damping 200,000/4,200 and axial stiffness/damping 10,000/200 in the model's existing units. |
| Half height, horizontal entry | Same height as `four_bale_mission.py::align_empty`. Nominal tip Z is 0.4572 m; the existing PD alignment logic uses carrier pose, measured joint rates and SDF-derived frame geometry. |
| Forward motion and neutral | `/model/simple_tractor/cmd_vel` through Ackermann steering, with `insertion_experiment.py::approach_speed` capped at 0.20 m/s. Both valves are neutral on approach and during insertion after the initial PD alignment. B opens the lift valve while pressing and returns both valves to neutral before continuing. Actual angle is logged. |
| Relative insertion depth | `geometry.py::engagement` uses the minimum signed tip depth in the bale frame across all four shafts. A/B transition to lift at 0.60 m with a 0.01 m tolerance, based on `four_bale_mission.py::insert`. |
| B action | Brake at the first sample with at least 0.10 m depth, confirm stopped, measure the baseline and press to at least 1000 N above it using ground reaction minus weight. The old C-mode absolute material-force preload is a different control path. |
| Lift check | `geometry.py::bale_attitude` measures bale bottom. Lift then hold the bale at ≥0.20 m for 3 s while retaining shaft overlap. |
| Push and time limits | 0.60 m along the insertion axis, and common 180 s from first contact, based on the four-bale insertion limits. |
| Pose and time | `/spear/world_poses` supplies simulation-stamped tractor, carrier and bale poses. The experimental flag requests 50 Hz pose, material and force publishing. |
| `fn_ground_truth` | Opt-in `/feedback_v1/ground_force` reads DART's `ContactSensorData` for the bale collision, filters the ground pair and sums the vertical contact wrench. Subtract 2940 N of bale weight. After lift, the ground reading can reach zero, so the derived signal goes to −2940 N. |
| `fn_cylinder` | `/tractor/loader/lift/state` supplies equivalent joint torque in N·m and pressure in bar. Estimate load from the pre-contact torque minus current torque divided by a nominal horizontal lever in metres. The true axial spear force is also logged from `/spear/material/bale_1` for analysis. A separate onboard axial-force estimate remains to be validated before O2. |
| Seed and execution | Gazebo `--seed`, DART, headless server, and a separate `GZ_PARTITION` for each run. A row in [runs.csv](runs.csv) plus the configuration at that row's commit specifies a replay. A batch skips existing run IDs. |

## Outcome precedence

Invalid simulation state or process failure is `sim_error`. During control, evaluate push limit, safety guards, payload loss, completed hold, and the common deadline in that order. At the deadline a B that never saw 0.10 m is `no_shallow`; otherwise use the final-window stall test or `timeout`. A press that reaches the joint or pressure limit before the deadline or force target returns `downforce_limit`.

## Results

The 10 planned runs used code commit `277b4d6313c03f17f5cfd0a02516d09de8b6e0a8`. The startup retry and lift check used `1fe5267460c6879a4f62538464dfde89c0393961`. The corrected B check used `71e00b96b4b98b9a5ea46fd20f6199acf6615b77`. Each of the 12 runs that reached first contact had an uninterrupted 0.020 s pose/force sample grid. Hydraulic effort uses the latest published actuator packet on each sample.

### Same-seed repeatability

| A repeat | Outcome | Final depth (mm) | Maximum push (mm) |
| --- | --- | ---: | ---: |
| 1 | push_limit | 452 | 601 |
| 2 | sim_error | — | — |
| 2 retry | push_limit | 475 | 602 |
| 3 | push_limit | 508 | 600 |
| 4 | push_limit | 441 | 602 |
| 5 | push_limit | 506 | 601 |

The five completed repeats agreed on the outcome but differed by 67 mm in final depth and about 2 mm in maximum push. Seed 16525 therefore failed the 1 mm repeatability criterion. Repeat 2 timed out during startup with the ground, material and actuator messages already present. The exact failing readiness condition was not captured. The retry ran with the same setup and seed. Operating-system scheduling and asynchronous commands can vary even with a fixed Gazebo seed.

### Center-point action check

| Action | Outcome | Final depth (m) | Maximum push (m) | Peak downward load (N) |
| --- | --- | ---: | ---: | ---: |
| A | push_limit | 0.456 | 0.602 | 47 |
| B (matched approach) | push_limit | 0.237 | 0.603 | 1,322 |

The first B run slowed for the shallow checkpoint before first contact. Its row remains in the data. The corrected run uses the same approach speed as A through first contact. In that run, B requested braking at 0.10 m and began pressing at 0.1113 m after deceleration and settling. Filtered downward load went from −41 N to 973 N, a **1,014 N increase**, and was 1,079 N after the one-second neutral settle. B resumed driving, reached 0.237 m and stopped on push. A and B both ended during insertion. Absolute fork-angle deviation from horizontal stayed within 0.05° for A and 0.29° for B.

For corrected B, the cylinder estimate had 113 N RMSE and −23 N mean error during braking, pressing and neutral settling, with Pearson r = 0.995. The press alone had 41 N RMSE. Across the B insertion samples before and after pressing, RMSE rose to 406 N and mean error to −380 N. That difference matters for O2, which needs the signal while moving. The estimate uses equivalent simulated torque and omits dynamic and axial-load compensation.

### Resistance and lift verification

| Cutting force (N/tine) | Mean wall-normal load across all four tines (N) | Peak sampled wall-normal load in the interval (N) |
| ---: | ---: | ---: |
| 105 | 42.8 | 51.4 |
| 165 | 90.9 | 138.4 |
| 225 | 97.9 | 117.0 |

At μ_g = 2.0, the bale had zero recorded forward displacement through the first crossing of 0.60 m in each resistance trial. The original table labeled the measured compressive load as axial resistance. Phase 0.5 measured axial resistance and its cutting and friction components directly.

All three original resistance trials subsequently reached lift and crossed below 0.20 m during the neutral hold. The check recorded them as `drop_after_lift`; at termination the bottoms were 0.1994–0.2000 m above ground. A supplemental run with the existing standalone pickup's 0.25 m valve-neutral transition passed the 0.20 m, 3 s hold in 13.34 s from first contact, with a minimum logged hold clearance of 0.250 m. Use this result when reviewing the lift command target for Phase 1.

At the center point, the static formula gives nominal holding forces of 735 N for A and 985 N after B pressing. The 1,654 N recorded for B and 129 N for A were the peak compressive wall-normal loads. See Phase 0.5 for the corrected force balance and resistance.

- [Center-point depth, displacement, advance and load](figures/phase0_center.png)
- [Historical wall-normal load versus depth](figures/phase0_resistance.png)

## Replay

Build with `cmake --build spear_handling/build -j2`. Run `.venv/bin/python -B spear_handling/experiments/feedback_v1/batch.py --workers 6` for the main set. Add `--diagnostics` to include the supplemental IDs or `--run-id NAME` to select an individual row. Use a new output directory with the desired commit's config to replay IDs that already have a result. Run `.venv/bin/python -B spear_handling/experiments/feedback_v1/analyze.py` to regenerate the figures and summaries.

Before this phase, the first instrumentation probe using the standard contact topic timed out in startup. The measured runs use the opt-in direct contact-data logger. The existing Python suite passed 101 tests and the spear CTest suite passed 2 tests.

## Assumptions

- The four-bale insertion budget of 180 s applies from first contact through lift hold.
- The Phase 0 seed is 16525. No perturbations are applied during Phase 0.
- Resistance trials use ground friction 2.0 and require coverage to 0.60 m.
- First contact is the first material sample with positive spear overlap.
- Use a trailing mean of 10 50 Hz ground samples for the press baseline and trigger, and a one-second neutral settle.
- Cylinder estimate uses unloaded pre-contact joint effort, current equivalent lift effort and a fixed nominal mid-overlap lever, without a dynamic wrench model.
- Declare stalled at budget expiry if the tractor advanced at least 0.05 m with less than 0.01 m depth progress over the final 5 s.
- Aim 5 mm above lift clearance before entering hold, retain at least 0.25 m shaft overlap as in the standalone pickup.
- Use existing slow boom valves -0.06 to press and +0.10 to lift. Brake shallow at 0.50 m/s², require one second stopped.
- The supplemental lift diagnostic uses the standalone pickup's 0.25 m stop target to test clearance margin. Its 0.20 m, 3 s success criterion is unchanged.
- Estimate the resistance mean by interpolating first-passage samples onto 501 equally spaced depths including 0.10 m and 0.60 m.
