# Tractor spear handling

**2026-10-27 loader calibration:** the shared loader now uses measured A/C/D/E/F
pins in a rear-axle ground reference, with fixed-length barrel and moving rod
visuals. Spear geometry and bale-contact parameters are unchanged. See
[geometry calibration and limits](../docs/l115_geometry_calibration.md).
The automatic handling routine below retains assumptions from the old loader
geometry; archived pickup/stack successes do not validate it for this revision.

The default experiment uses **solid bales with no pre-cut channels**. A local
material model supplies penetration resistance, yielding shaft support and
withdrawal friction while the overall bale shape remains rigid.

The controller applies the operator's technique: engage, lower the boom slightly,
continue entry along the shaft direction, lift with a modest carrying angle,
and press the placed bale down before withdrawing. Surface friction coefficients
stay constant; physical force transfer changes the support load.

The original tractor, L115-inspired hydraulic limits and independent bale bodies
are retained. The runner uses simulator truth for physics experiments. Material
parameters are provisional; this is not calibrated real-straw simulation or
camera-guided spear autonomy.

## Run

From the repository root, using system Python with Gazebo bindings:

```bash
cmake -S spear_handling -B spear_handling/build -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build spear_handling/build -j 2
python3 spear_handling/validate.py --case A --entry-angle 0 --no-insertion-preload
python3 spear_handling/validate.py --case sequence --entry-angle 0 --no-insertion-preload --gui --start-delay 15 --keep-open
```

The GUI command allows 15 seconds to arrange the view and saves results before
leaving the window open. Close it when finished. Run validation trials one at a
time: simultaneous development trials showed missing actuator responses, and
startup now checks command connections and actuator positioning before driving.

Additional cases and comparisons:

```bash
# Laterally shifted entry; no hole alignment is required:
python3 spear_handling/validate.py --case C
# Shallow entry; outcome is determined by forces and checked after lifting:
python3 spear_handling/validate.py --case B
# Stop after stacking and withdrawal:
python3 spear_handling/validate.py --case release
# Deliberately omit the operator corrections (may fail; nonzero exit expected):
python3 spear_handling/validate.py --case A --no-insertion-preload
python3 spear_handling/validate.py --case release --no-release-preload
# Historical pre-cut-channel model:
python3 spear_handling/validate.py --case A --config spear_handling/config_channels.json
```

Current friction coefficients in `config.json` are ground **0.2**, bale-to-bale
**0.2**, and spear **0.4** (updated 2026-10-22). All four vertical bale faces
share the same penetration, bearing and withdrawal material properties.
Tip cutting resistance was increased on 2026-10-23 from 20 to **60 N per spear**
to make fresh penetration harder; the latest revision sets withdrawal friction separately to 0.3.
Restart the scene after changing config: an open Gazebo world retains the old
values. Archived full-sequence results used the earlier friction settings and
have not been revalidated with this adjustment.

Configure mass, dimensions, shaft geometry, material stiffness/capacity, friction,
entry angle, carrying angle and preload targets in `config.json`. There is no
single calibrated maximum angle or universal penetration percentage for success.

## Manual driving and spear control

Start the spear scene without any automatic handling commands:

```bash
bash scripts/run_spear.sh
```

In another terminal, from the project root:

```bash
python3 scripts/teleop_loader.py --spear
```

The launcher checks the desktop renderer. If it reports llvmpipe/softpipe, it
selects Mesa software rendering automatically. To select it explicitly:

```bash
SPEAR_RENDER_MODE=software bash scripts/run_spear.sh
```

Use `SPEAR_RENDER_MODE=native` to leave graphics driver selection to the system.
This only affects the launcher process; no device permissions or drivers change.
Software rendering may be slower. EGL device-probe warnings can still appear
while the 3D scene works. This follows the software-rendering workaround in
[Gazebo troubleshooting](https://gazebosim.org/docs/harmonic/troubleshooting/).
If the launcher says a manual scene is already running, use that window or close
it first. The launcher prevents a second manual scene on the same partition.

Both default to `GZ_PARTITION=spear_manual`; if overriding it, use the same value
in both terminals. Focus the teleop terminal for keyboard input. W/S adjust
forward/reverse speed, A/D adjust turning, C straightens steering, U/J operate
the boom, and I/K tilt the spears. N neutralizes loader valves; Space stops the
tractor and neutralizes the loader. Commands latch until changed. Q exits the
controller with stop/neutral commands. Grip O/P controls are inactive in spear
mode. Do not run the automatic validator or another teleop on this partition.
The original grip launcher and default teleop remain available.

## Current handling and camera settings

The 2026-10-23 revision doubles transverse stiffness to 200,000 N/m² and uses
4,200 N·s/m² damping, retaining the finite 5,000 N/m bearing cap. Insertion uses
shaft friction 0.4 plus 60 N/shaft virgin cutting resistance; withdrawal uses a
separate configurable friction factor of 0.3, with no cutting term. Ground and
bale-to-bale friction remain 0.2. These are provisional engineering values.

Hydraulic branch flow and maximum speeds are reduced to 75%; spool response is
0.22 s. Pressure/load limits are retained. Keyboard targets change in smaller
steps and ramp: W/S by 0.05 m/s, A/D by 0.04 rad steering, and U/J/I/K by 0.10
valve units. C straightens gradually; N and Space immediately clear their
commands. Steering takes effect while rolling. Commands still latch.

The manual launcher enables the original RGB and depth cameras. Two small yellow
visual housings mark their shared ideal RGB-D mount. Optical poses remain
registered and the markers do not add collision forces. The launcher opens an
RGB camera panel automatically. Camera topics are:

- RGB: `/tractor/camera/rgb`
- Depth: `/tractor/camera/depth`

For a separate depth viewer, from another terminal:

```bash
GZ_PARTITION=spear_manual gz gui -c worlds/depth_camera.config
```

To reproduce the level-entry comparison with current material settings:

```bash
python3 spear_handling/validate.py --case release --entry-angle 0 --no-insertion-preload
```

Add `--gui --start-delay 15 --keep-open` to watch it. This is an automatic physics
test; close manual mode and teleop first.

Image Display must use the same partition as the server. Headless validation
still omits camera rendering for speed; GUI validation enables the cameras.
The level-entry full sequence passed with force-guided placement and ramped
travel commands: pickup, stack, full withdrawal, lower-bale insertion, two-bale
lift, forward/brake/reverse and hold. Maximum logged travel tilt was 3.49° and
upper/lower XY gap 0.115 m; upper-bale direct material force was zero. This is
one successful trial, not a reliability study. The default scripted downward
entry/600 N preload approach pushed the bale under the new friction balance;
that failure is retained. Do not assume more boom pressure always improves entry.
[Current validation results](../docs/handling_revision_results.json) distinguish
physical failures, passing comparisons and runtime errors.

See the [model revision](../docs/spear_material_model.md) for force assumptions,
acceptance evidence and limitations. Old success reports predate this revision.

## Withdrawal contact correction — 2026-10-26

Fixed an artificial binding mechanism after lateral crushing: plastic deformation
now widens unilateral passage walls rather than shifting a bilateral spring
center. Walls cannot pull across opened gaps. Axial friction uses actual summed
compressive wall loads; all configured friction, stiffness, capacity and cutting
values are unchanged. Genuine oblique extraction still has finite resistance.

The regression's false unloading force dropped from 3,048 N/shaft to zero. A
live release test and a full level-entry mission passed; a separate insertion
failure is retained. See the [investigation](../docs/spear_withdrawal_fix.md) and
[current results](../docs/withdrawal_results.json). Earlier results in this file
predate this correction. Rebuild and restart the scene to load it.

## Evidence and implementation

- [Material model, force laws, telemetry and limitations](../docs/spear_material_model.md)
- [Withdrawal binding investigation](../docs/spear_withdrawal_fix.md)
- [Withdrawal fix results](../docs/withdrawal_results.json)
- [Material trial results](../docs/material_results.json)
- [Operator videos and interpretation](../docs/field_video_review.md)
- [Historical channel baseline](../docs/spear_channels_baseline.md)
- [Project handoff](../HANDOFF.md)

Each run writes its config, world, telemetry, result and source/binary hashes
under a unique `runs/spear_*` directory. Raw runs are ignored by Git. A passed
physical task and a clean process shutdown are separate outcomes. The existing
Gazebo allocator/teardown fault remains unresolved and also reproduces without
project plugins.

## Checks

```bash
ctest --test-dir spear_handling/build --output-on-failure
python3 tests/test_spear_geometry.py
python3 spear_handling/check_friction.py
```

The C++ material checks cover virgin/off-channel/angled entry, length-dependent
bearing, downward load transfer, yielding, axial resistance, release and balanced
point-force reactions. Python checks cover frame geometry, whole-bale clearance,
collision filtering, legacy generation, parameter validation and tilt tracking.
The friction fixtures verify native contact overrides independently of material
force calibration. Broader force measurements and timestep/sample convergence
remain future work.

## Interactive reactive experiments

See [D handling experiments](../docs/reactive_handling_experiments.md) for single-bale insertion, lower-bale insertion into a stack, ground/stack withdrawal, matched baselines and bounded slip recovery. These cases are separate from the historical `validate.py` cases.

For the revised partial-retreat → preload → insertion → pickup sequence, see [recovery pickup demo](../docs/recovery_pickup_demo.md). Run `.venv/bin/python scripts/recovery_pickup_demo.py` from the repository root.

For the fixed-route two-bale stacking, lower-bale pickup and field-edge unload sequence, see [two-bale cycle](../docs/two_bale_cycle.md). Run `.venv/bin/python -B spear_handling/two_bale_cycle.py` from the repository root.

For the [four-bale reference scene](../docs/four_bale_scene.md), run `.venv/bin/python -B spear_handling/four_bale_scene.py`. This is a layout/manual preview; the autonomous four-bale mission is not yet connected.

For candidate RGB-D camera placement, live image panels and recorded occlusion comparisons, see [sensor placement](../docs/sensor_placement.md).
