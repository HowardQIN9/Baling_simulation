# D: reactive handling experiments

D uses simulator poses and material force telemetry. It is a rule-based agent,
not a trained policy or a validated real-world perception system. Material and
friction parameters remain hypotheses. A/B/C retain fixed operator controls.

## Scenes

| `--scene` | Initial scene and task |
|---|---|
| `insert` | One bale on ground; insert to 0.7 m. |
| `insert2` | Two stacked 300 kg bales; insert into the lower bale to 0.7 m. No lift/carry is performed. |
| `withdraw-ground` | Actually insert into a ground-supported bale, stop, then withdraw. |
| `withdraw-bale` | Actually insert into an upper bale supported by another bale, stop, then withdraw. Extra approach clearance avoids contact during boom raising. |

Withdrawal preparation defaults to 0.7 m; `--withdraw-depth 0.4` gives a shorter
preparation experiment. It runs at up to 0.1 m/s, with actual contact history.
Withdrawal speed is capped at 0.12 m/s. Fully clear is depth <= -0.09 m and zero
shaft overlap, followed by a 2 s hold. These are standalone initial scenes,
not a pickup/transport/place mission; support and payload are present initially.
All scenes handle `bale_1`; `bale_2` is the upper payload or lower support.

## Recovery logic

- Monitor 0.8 s of signed vehicle travel, bale following, and relative depth
  progress. Trigger if vehicle travel >= 0.03 m, bale follows >= 0.015 m,
  and depth progress < 35% of vehicle travel. Reverse signs during withdrawal.
- Stop with a 0.5 m/s² command ramp; confirm actual speed < 0.01 m/s and command
  < 0.005 m/s continuously for one second. Normal acceleration remains 0.15 m/s².
- Verify geometric support and at least 0.02 m engagement. Apply the selected action with valve -0.06: `--recovery-action boom` lowers
  the boom with tilt neutral; `--recovery-action tilt` tilts the front down with
  lift neutral. For insertion this adds downward contact;
  for withdrawal it first relieves upward loading if present, then applies a
  small downward load to the supported bale. This is a testable recovery action,
  not guaranteed to reduce shaft drag.
- Target = min(cap, max(previous target, entry downward force, 0) + step),
  default CLI step 2000 N, cap 10000 N. The cap limits the target, not physical force overshoot.
- At target, return to neutral for one second; retry with both valves neutral.
  Assess progress again and log the result. No continuous force servo is used.
- Maximum five attempts by default, 0.06 m tip drop per press, 15 s press/stop timeout;
  tilt action additionally has a 3 degree per-attempt rotation budget (configurable
  with `--recovery-max-tilt-deg`, maximum 5 degrees) and its joint lower limit;
  report missing support, inadequate engagement, boom lower limit or exhausted
  force budget explicitly. Total movement phase timeout is 120 s for D.
  Existing displacement/tilt/lift limits remain. No peak force stop is added.

Support checks use relative geometry and tilt, not independently measured
per-contact ground reaction. The agent does not move unsupported suspended bales
through the withdrawal recovery branch. Changes in angle during boom lowering
and force after returning to neutral are measured, not constrained away.

`--no-recovery` supplies the D baseline: identical scene and motion parameters,
without reactive actions. Compare using the same command plus this flag, rather
than changing angle or material parameters between groups.

## Commands (GUI retained at end)

From the repository root:

```bash
.venv/bin/python spear_handling/insertion_experiment.py --case D --scene insert --angle-deg 5 --cutting-force 150 --ground-mu 0.3 --speed 0.5 --max-push 1
.venv/bin/python spear_handling/insertion_experiment.py --case D --scene insert2 --angle-deg 5 --cutting-force 150 --ground-mu 0.3 --bale-mu 0.2 --speed 0.5 --max-push 1
.venv/bin/python spear_handling/insertion_experiment.py --case D --scene withdraw-ground --angle-deg 0 --cutting-force 60 --ground-mu 0.3 --speed 0.1 --withdraw-depth 0.4 --max-push 1
.venv/bin/python spear_handling/insertion_experiment.py --case D --scene withdraw-bale --angle-deg 0 --cutting-force 60 --ground-mu 0.3 --bale-mu 0.2 --speed 0.1 --withdraw-depth 0.4 --max-push 1
```

The withdrawal commands are flow checks with shorter preparation and lower
cutting resistance, not a matched comparison to the insertion commands.
To exercise slip detection, explicitly try `--ground-mu 0.15` on insertion;
this is a stress scenario, not an estimate of actual soil friction. At 0 degree
initial angle and 2/5 height the boom may already be at its lower limit, leaving
no downward recovery travel. The agent reports that rather than altering limits.

## Results

Settings and source hashes are saved per run. `trajectory.jsonl` includes phase,
recovery state, applied valves, force components, poses and depth. `report.json`
contains `recovery_events` (slip, brake-to-press, threshold, retry and assessment),
attempt count, achieved depth, maximum bale displacement and force. An action
being triggered does not prove it worked; inspect `progress_restored` and the
final outcome. Preparation can fail before a withdrawal trial begins; check
`withdrawal_start_depth_m` exists before interpreting withdrawal performance.

Implemented checks: signed forward/reverse progress detection, no false trigger
at rest or in short windows, brake before pressing, force/drop/attempt/support
bounds, boom lower limit, neutral retry and progress assessment.

## Verification on 2026-11-06

65 Python tests passed. Live checks (single runs, not statistical validation):

| Scene / run suffix | Conditions | Outcome |
|---|---|---|
| insert / `012024_D_9efacc` | 0 degrees, mu 0.3, cutting 150 N/shaft | Depth 0.691 m, no recovery needed. |
| insert2 / `012212_D_e8084a` | Same | Depth 0.689 m; stack retained. |
| withdraw-ground / `012021_D_cfd1bb` | 0 degrees, cutting 60, preparation 0.4 m | Fully withdrawn; reported bale displacement zero. |
| withdraw-bale / `012352_D_9a39fd` | Same, updated approach clearance | Fully withdrawn; no contact during alignment; reported bale displacement zero. |
| D stress / `012352_D_b031d8` | 5 degrees, mu 0.15, cutting 150, speed ceiling 0.5 | Two press/retry actions; third slip encounter stops on force budget. Max depth 0.134 m, displacement 0.431 m. |
| Baseline / `012532_D_9fa7db` | Same stress parameters, `--no-recovery` | Displacement stop 1.009 m; max depth 0.079 m. |

In the stress run the short retry windows reported restored progress, but slip
returned shortly afterward. These local assessments are not sustained recovery
success. The D run did not reach the insertion target. Its smaller displacement
also reflects earlier stopping, not proof of better completed-task performance.
Withdrawal recovery has unit coverage in reverse direction; live withdrawal
checks above did not trigger slip recovery. Full-depth 0.7 m withdrawal and
successful recovery under all friction settings are not verified.

Retry budget is shared across preparation and withdrawal in a single run.
A lower-limit failure was also reproduced with horizontal insertion in the
stress scene; explicit lower-limit reporting was added afterward. Previously
recorded runs may use earlier controller revisions; source hashes identify them.

## Independent recovery actions and neutral holding (2026-11-06 update)

Add `--recovery-action boom` (default) or `--recovery-action tilt` to the same
D command. These options apply across all four scenes. No simultaneous actuation
or automatic choice between them is implemented. C still uses boom lowering.

Spear worlds now opt into a pressure-limited closed-port equivalent holding
spring/damper. Neutral captures the joint position and stops reference flow;
valve opening retains its existing lag. This replaces the previous soft neutral
servo and residual reference motion. It is NOT a fluid circuit model or rigid
joint lock. Other worlds without neutral gain fields retain their old behavior.

Provisional gains (not measured hydraulic properties): lift 2e6 Nm/rad and
60000 Nm s/rad; tilt 1e6 Nm/rad and 12000 Nm s/rad. Existing 200 bar relief and
asymmetric cylinder-area effort limits still apply. Finite compliance remains,
and overload can move the joint. Future real-machine data should calibrate this.

Live same-condition tests: 5 degrees initial angle, mu 0.15, cutting 150 N/shaft,
speed ceiling 0.5 m/s. For first boom press through neutral settling, relative
tilt changed from -7.5881 to -7.5590 degrees (0.0290 degree change); world angle
changed from -5.0057 to -5.1447 degrees as the boom lowered. Maximum relative
hold error during all press samples was 0.0489 degrees. The earlier soft-hold
run changed relative tilt by about 0.93 degrees over its first recovery.

For the tilt action, first relative tilt changed -7.5290 to -8.0892 degrees;
boom angle changed 2.5454 to 2.5891 degrees (finite holding compliance). Traces
confirmed boom action uses only the lift valve and tilt action only the tilt
valve. Runs: `insertion_20261106_013352_D_62d48d` (boom) and
`insertion_20261106_013353_D_b3b8a7` (tilt). Both exhausted three retries without
reaching target: max depths 0.112/0.092 m, displacement 0.416/0.409 m. These
verify actuation separation and improved holding, not successful recovery or
superiority of either action. No repeatability statistics were collected.

Diagnostics include relative tilt, hold error and tilt pressure; world angle
alone cannot establish whether an uncommanded tilt-joint motion occurred.
C++ tests verify a finite-compliance load-step response and pressure-limit
availability; Python tests verify routing and tilt travel budget. 3 CTests and
67 Python tests passed after this update.

## Higher-force trial defaults

The interactive CLI now defaults to `--recovery-step 600 --recovery-cap 2000`.
This follows the mu=0.2 tilt run `insertion_20261106_014026_D_728a9b`, whose
three targets were about 300, 300 and 325 N and whose post-neutral forces were
about 185, 146 and 179 N. Historical runs above used the previous defaults.
The target formula is unchanged: increments are relative to current measured
force, not accumulated across attempts. Existing angle, tip-drop, joint and
retry limits are unchanged. The new defaults have not yet been validated in a
live run. Use explicit flags for repeatable comparisons.

## Larger, cumulative recovery targets

Current CLI defaults are `--recovery-step 2000 --recovery-cap 6000`. Unlike the
previous policy, every retry increases from the larger of the previous target
and current downward force. Force relaxation no longer resets the target to the
first level. For entry forces below previous targets, the three goals are
2000, 4000 and 6000 N. An already higher entry force raises the next target,
still capped at 6000 N. These are exploratory user-requested targets, not
validated successful forces or peak-force clamps. Existing hydraulic pressure,
3-degree per-press tilt, 0.06 m tip-drop and timeout limits remain in force and
may prevent reaching a target. Motion rate/valve opening is unchanged; the
selected action continues longer to reach a larger target. No live validation
of these larger targets has yet been run.

## Extension after the 0.2-friction trial

`insertion_20261106_014723_D_515211` reached all 2000/4000/6000 N targets,
maximum depth 0.378 m and displacement 0.675 m, then exhausted three attempts.
New interactive defaults extend the same 2000 N step to five attempts and a
10000 N target cap (2000/4000/6000/8000/10000 when current force is below the
previous target). Motion, material, per-attempt angle/drop and hydraulic pressure
limits are unchanged. This extends the experiment, not a claim that larger
force necessarily solves insertion. Specify flags explicitly to reproduce old
three-attempt experiments. Previous sections describing three attempts and a
6000 N cap refer to historical revisions.

Live extended trial: `insertion_20261106_015031_D_70c5fb` (mu 0.2, cutting
150 N/shaft, initial -5 degrees, tilt action, 2000 N increments, 10000 N cap,
five attempts) ended `recovery_exhausted`. Maximum depth 0.574 m, displacement
0.909 m, downward peak 10057 N. Shaft angle reached about -16.34 degrees.
The added attempts increased progress but did not reach 0.7 m. Force and angle
changed together: this does not establish that force alone caused improvement,
or that further escalation would complete insertion. Ten recovery tests passed.
