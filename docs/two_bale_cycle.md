# Two-bale stacking and field-edge transport

This is the manipulation stage of the four-bale mission: a fixed straight route,
with simulator-truth poses. It does not yet detect bales, build a map or plan a
turning route. The existing recovery pickup demo is unchanged.

```bash
cd /home/howard/bale_pickup_sim/Baling_simulation
.venv/bin/python -B spear_handling/two_bale_cycle.py
```

The default opens Gazebo and retains the final scene. Use `--headless` for an
automated run, `--close-on-finish` to close the GUI automatically, or
`--stop-after stack` to inspect just the first stacking and withdrawal sequence.
A stack-only run is explicitly a partial result, not a completed transport.

The sequence is: align and insert the first bale; raise it above the second;
drive over the second; correct horizontal alignment while lowering; pause about
0.035 m above the support and fine-align to 0.003 m; stop driving, lower until
weight is transferred, and withdraw completely;
align with and insert the lower bale; lift both; transport to the green field-edge
marker; lower and transfer weight to the ground; withdraw and observe the stack.
The marker is visual only and has no collision or support effect.

Each run saves the resolved config, settings, generated world, source hashes,
server log, full pose/force/joint/command trajectory and a stage-by-stage report
under `runs/two_bale_*`. Only `two_bale_cycle_completed` with `passed: true`
means that the complete sequence passed the checks. Failed experiments remain
available for diagnosis.

## Fixed material parameters

- Two 300 kg bales, each 1.2192 m in the insertion direction, 2.4384 m wide,
  0.9144 m high.
- Existing four elliptical 1 m spears: 0.10 m wide, 0.04 m thick.
- Ground friction 0.25 (the separate slip-recovery demonstration uses 0.20).
  Historical runs below, including the alignment refinement tests, used 0.30.
- Internal insertion friction 0.10; withdrawal friction 0.30; bale/bale 0.20.
- Cutting resistance 165 N per shaft in virgin material, with the existing
  0.02 m entry ramp. No extra artificial attachment or weld is introduced.
- Insertion targets: first bale 0.60 m; lower bale before lifting the 600 kg pair
  0.80 m (`--pair-depth`, allowed 0.60..0.85 m). Completion tolerance is 0.01 m.
- Driving limits: insertion 0.20 m/s, loaded transport 0.30 m/s, withdrawal
  0.10 m/s, longitudinal command acceleration 0.12 m/s².

These are demonstration parameters, not a calibration to measured straw data.
Material properties are fixed throughout each run. Actuator commands change as
part of the handling task. Boom and tilt are separate hydraulic controls;
leveling is an explicit tilt-valve command, and neutral holds the relative joint
angle using the existing finite-stiffness hydraulic model.

## Acceptance checks

The controller monitors finite shaft overlap, bale bottom-corner clearance,
stack offset/height/tilt, insertion pushing, withdrawal displacement, telemetry
freshness and unexpected native spear/bale collisions. After upper-bale placement and withdrawal, relative horizontal stack offset must
be at most 0.03 m. The same precision is required after the final unload.
Final placement also requires a stable pair on the ground within 0.15 m of the
destination. The broader 0.15 m relative-offset guard during movement remains
a stability guard, separate from the stricter settled-placement requirement. Logs distinguish
physical completion from the Gazebo server's shutdown return code.

## Development observations

The first complete attempt successfully stacked the first bale, withdrew and
inserted the lower bale. It stopped during the pair lift at the 8-degree stack
inclination limit. Holding the tool horizontal during this loaded lift did not
keep the pair horizontal. The failed run is
`two_bale_20261109_002523_47e4d4`; it is not reported as a successful cycle.

The second trial (`two_bale_20261109_002746_9754f5`) kept tilt neutral during
pair lifting but still failed the tilt guard with 0.60 m insertion. The third
(`two_bale_20261109_003004_174c85`) increased only the lower-bale insertion
target to 0.80 m, successfully lifted and transported the pair, but failed
while abruptly leveling the tool before placement. The next control revision
keeps tilt neutral during pair lowering as well as pair lifting. This changes
operator actions, not material coefficients.

Stack offset and height are measured in the lower bale's frame so shared carry
tilt is not mistaken for relative sliding. World-frame horizontal offset is
also recorded. Both bales still have an 8-degree inclination limit during pair
handling, and a separate 15-degree emergency limit applies throughout.

## Initial controller results (before placement refinement)

The final controller completed both a headless run and a GUI repeat. Both
Gazebo processes exited cleanly with code 0. All 79 Python tests passed.

| Run | Mode | First / lower insertion (m) | Minimum pair carry clearance (m) | Maximum carry tilt (deg) | Final destination error (m) |
| --- | --- | --- | --- | --- | --- |
| `two_bale_20261109_003247_e33151` | headless | 0.591 / 0.791 | 0.254 | 3.41 | 0.130 |
| `two_bale_20261109_003538_3a3fcd` | GUI | 0.591 / 0.790 | 0.253 | 3.38 | 0.129 |

Both final stacks were level, with approximately 0.08 m relative horizontal
offset. Withdrawal did not measurably drag the stack in these two trials. The
sequence took approximately 146 simulation seconds. Two repeats establish a
working demonstration, not broad robustness across layouts or material values.

See [machine-readable results](two_bale_cycle_results.json) for all five trials,
including the three failures, and [trajectory plot](two_bale_cycle_results.png)
for the successful headless run. The default command opens a live simulation;
it does not export a video. Four-bale routing and perception/mapping remain the
next separate development stage.

## Placement alignment refinement

The original controller aligned centers within 0.02 m above the destination,
then lowered with the tractor stationary. The boom arc and bale settling caused
approximately 0.08 m final offset. The refined controller uses the same simulator
truth poses and fixed material parameters, but corrects X position during the
clearance portion of lowering. Descent pauses if X error exceeds 0.015 m.
Corrections are limited to 0.06 m/s, then 0.04 m/s during fine alignment.

At approximately 0.035 m lowest-corner clearance it stops descending, fine-aligns
within 0.003 m for one second with low vehicle speed, and stops driving before
contact. It then completes the short final descent and weight transfer. Actual
settled placement, not just the airborne alignment, must pass the new 0.03 m
limit. The remaining difference comes from the final boom motion and settling;
0.003 m airborne alignment is not a claim of 0.003 m placement accuracy.

The correction handles longitudinal alignment in this existing straight layout.
It does not add lateral steering, yaw alignment, camera detection or SLAM.

Refinement verification (2026-11-09):

- `two_bale_20261109_113245_825477`: `two_bale_cycle_completed`; after upper withdrawal, offset 2.21 cm; final transported stack offset 2.12 cm.
- `two_bale_20261109_113545_797b82`: `stack_verified`; after upper withdrawal, offset 2.59 cm.

The first test completed the full cycle headlessly. The second repeated only
the stacking/withdrawal stage with the GUI; it is not a second full-cycle test.
Neither run recorded bale/bale contact during horizontal correction. Both
servers exited with code 0, and all 79 Python tests passed. Exact values are
in [alignment results](two_bale_alignment_results.json). Friction, cutting
resistance, insertion depths and material properties were unchanged by this
refinement.

## Ground friction 0.25 trial

The default ground coefficient was changed from 0.30 to 0.25, with no other
resolved configuration changes relative to the alignment-refined run.
`two_bale_20261109_114424_6e5566` completed the full headless cycle and exited with
server code 0. After upper withdrawal, stack offset was
2.30 cm; after final unload it was
2.20 cm.
This one trial did not show appreciable insertion or withdrawal sliding.
See [trial measurements](two_bale_mu025_results.json). Earlier results retain
their original 0.30 coefficient; the separate D recovery preset is unchanged.
