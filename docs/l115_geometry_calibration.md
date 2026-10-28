# L115 field geometry calibration — 2026-10-27

This update applies the operator's original field coordinates to the existing
Maxxum 150 tractor model. It does **not** validate the hydraulics, stroke limits,
MSL topology, lifting capacity, or straw model. No bale-contact law or coefficient
was changed. Field photographs were not supplied to the workspace; E/F are
recorded as visually confirmed by the operator, not independently photo-verified.

![Measured side profile and approximate arm outline](assets/l115_geometry_calibration.png)

## Reference and preserved tractor geometry

`vehicle_reference` is a massless SDF frame attached to `chassis`:

- Origin: nominal ground projection of the rear axle center.
- +X forward, +Y left, +Z up.
- Pose relative to the existing chassis: **(-1.321, 0, -1.05) m**, zero rotation.
- Pose relative to the tractor model: **(-1.321, 0, 0) m**.

The existing chassis origin remains at model `(0, 0, 1.05)` m and the rear wheel
centers at model X = -1.321 m. Wheel joints, chassis inertia, Ackermann settings,
camera mounts, existing joint names, valve/state topics and ROS interfaces were
preserved. This fixed vehicle frame follows the body; it is a nominal flat-ground
reference, not a continuously computed terrain projection during tractor pitch.

For these parallel axes:

```text
model_X = field_X - 1.321
model_Z = field_Z
chassis_X = field_X - 1.321
chassis_Z = field_Z - 1.05
```

The main boom link's initial pose explicitly references `vehicle_reference`.
`loader_pin_A/C/D/E/F` frames are fixed to the appropriate physical links and
retain the original pin locations in the lowered configuration.

| Pin | Original field X / Z (m) | Tractor model X / Z (m) | Attached to |
|---|---|---|---|
| A | 1.9202 / 1.9202 | 0.5992 / 1.9202 | fixed loader mount; boom hinge |
| C | 2.1031 / 1.5545 | 0.7821 / 1.5545 | fixed loader mount |
| D | 3.0175 / 1.4630 | 1.6965 / 1.4630 | moving boom |
| E | 3.6576 / 1.7678 | 2.3366 / 1.7678 | moving boom, provisional cylinder base |
| F | 4.1758 / 0.4877 | 2.8548 / 0.4877 | independently tilting carrier, provisional rod pin |

The pin frames have Y = 0 as a side-profile convention because field Y values
were not measured. Twin cylinder visuals use **Y = ±0.7 m**, retained from the
existing arm spacing and explicitly classified as approximate. This is not a
claim that lateral pin locations were measured.

## Conflicting measurements retained

The JSON source is [field_measurements.json](../loader_model/field_measurements.json).
No coordinates were adjusted to match the direct lengths or the incorrect old
C photo annotation.

| Cylinder | Length from supplied coordinates | Direct pin-to-pin measurement | Difference (coordinate − direct) | Measured barrel |
|---|---:|---:|---:|---:|
| Lift C–D | 0.918966599 m | 0.9754 m | -0.056433401 m | 0.7163 m |
| Tilt E–F | 1.381009504 m | 1.3411 m | +0.039909504 m | 0.6858 m |

These are calculations from the exact four-decimal coordinates, which explains
the small difference from the initially supplied rounded calculated lengths.
Both measurements remain in the record. Visual cylinder axes follow C–D and
E–F. Barrel lengths stay fixed at their measured values. Neither direct length
nor barrel length is used to infer actuator stroke, pressure, bore, force or flow.

## Measured and approximate parts

Measured: five X/Z pin coordinates, two direct pin-to-pin distances (retained as
independent checks), and two barrel lengths.

Approximate / retained:

- The attachment hinge stays at model `(2.8572311733, 0, 0.2076084919)` m.
  **F is a cylinder pin, not a measured attachment hinge.** Moving the hinge to F
  would invent a linkage relationship and move the spear geometry unnecessarily.
- The arm outline is a simple two-segment shape from A through the region of E
  to that retained hinge. Cross-sections, pin lugs, mount brackets, lateral
  spacing and visual tube diameters are provisional, not photograph-matched CAD.
- A short approximate lug connects the D pin to the arm; a fixed bracket connects
  C to the mount. These supports do not change the measured pin coordinates.
  The lower mount leg retains the legacy X = 0.4 m station and reaches the new
  pivot through an upper bracket. A first straight-leg attempt under A intersected
  the conservative steered tire envelope; that unmeasured shape was revised.
- Boom and mount masses remain **300 / 140 kg**. Their approximate mass
  distribution/inertia follows the changed box geometry. The chassis inertia and
  attachment geometry are untouched. Cylinder visuals add no mass.
- The new pivot plus retained hinge gives a **2.834020899 m** pivot-to-hinge
  distance and **-0.648883771 rad** initial boom direction. These are inferred
  geometry values, not additional field measurements.
- Existing lift/tilt joint limits, pump/pressure settings, bore/rod assumptions,
  constant effective actuator moment arms, flow limits and valve response remain
  **unvalidated legacy settings**. No new hydraulic capacity claim follows.

## Moving cylinder visuals without a closed chain

`src/LoaderCylinderVisuals.cc` is a separate Gazebo system. It reads the two
physical link poses and computes the pin-to-pin line each update. It creates
only visual entities—no links, joints, collision shapes, pose commands on
physical bodies, masses, or forces.

The barrel is a rigid cylinder of measured length, with its base at C or E.
Its orientation follows the current rod pin. The exposed rod ends at D or F.
Harmonic's renderer updates visual poses but does not support general runtime
geometry scaling through VisualCmd (that path currently updates material).
Therefore the rod is drawn with small fixed-length overlapping visual sections;
unused sections sit hidden inside the opaque barrel. This changes the visible
extension without stretching the barrel or introducing a kinematic constraint.
The sections are purely a rendering method, not a physical rod/stroke model.

The simplified `attachment_tilt_joint` remains independent. There is no mechanical
self-leveling parallelogram, rigid connection between E/F, or artificial constraint
to enforce incompatible measured lengths.

An added native diagnostic topic, `/tractor/loader/geometry/state`
(`gz.msgs.Double_V`), contains:

```text
[sim_time,
 lift_left_length, exposed_rod, shorter_than_barrel,
 lift_right_length, exposed_rod, shorter_than_barrel,
 tilt_left_length, exposed_rod, shorter_than_barrel,
 tilt_right_length, exposed_rod, shorter_than_barrel]
```

These are geometric diagnostics, not hydraulic sensor measurements. A warning is
issued if a requested pose exceeds the visual display envelope. It does not
restrict physical motion or silently turn the barrel length into a stroke limit.

The ROS observer now reads dynamic cylinder visual poses by entity ID. RViz draws
them from the measured poses without publishing hundreds of extra TF axes. The
existing tractor/bale topics stay intact; `tractor/vehicle_reference` is added as
a static child of `tractor/base_link` on the calibrated model. Restart the ROS
visualization after restarting Gazebo to load the new geometry and entity IDs.

## Build and run

Build both plugin locations if you use both grip and spear scenes:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build -j 2
cmake -S spear_handling -B spear_handling/build -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build spear_handling/build -j 2
```

Restart the existing scene to load the calibrated model:

```bash
bash scripts/run_spear.sh
```

Separate terminals, using the existing controls and visualization:

```bash
GZ_PARTITION=spear_manual python3 scripts/teleop_loader.py --spear
bash ros2_viz/run.sh
```

Use a separate `GZ_PARTITION` / `ROS_DOMAIN_ID` if keeping another scene open.
Do not run two controllers against one tractor. Old open demos retain their
generated old worlds and do not pick up edits to the source SDF automatically.

To regenerate the source loader blocks from the measured JSON:

```bash
python3 -m loader_model.calibrate --in-place --report docs/loader_geometry_calibration.json
```

Only loader mount/boom geometry, generated frame definitions and the cylinder
visual plugin block are regenerated. Unrelated tractor/world XML is preserved.

## Validation and remaining work

```bash
gz sdf -k worlds/simple_tractor.sdf
python3 tests/test_loader_calibration.py
python3 tests/check_loader_clearance.py
python3 -m loader_model.check_live
```

The isolated live check creates a sensor-free world on its own partition, moves
lift and tilt using the existing valve topics, and compares actual visual
endpoints with actual moving pin positions. No user scene is controlled.
Reviewed results are recorded in [loader geometry results](loader_geometry_results.json).

The final isolated motion run passed all nine checks, with maximum rod-end
tracking discrepancy below 0.25 mm in the sampled motion. The final conservative
clearance sweep checked 899,652 wheel pairs (minimum gap .100 m) and 50,589
moving-loader/body pairs (minimum gap .040 m). A separate camera-enabled calibrated
scene passed all seven ROS interface checks, including exact-time pose matching,
camera calibration, TF and cloud consistency. This is not a new full handling
mission or proof of repaired Gazebo GUI synchronization.

Current checks cover original coordinate round trips, the rear-axle reference,
unchanged chassis/Ackermann/actuator settings, SDF regeneration without duplicate
frames, fixed barrel lengths, moving-pin alignment, independent tilt, and sampled
wheel/body clearances. The fixed mount intentionally meets the chassis; the
moving loader must clear the retained body envelopes. Collision checks are
sampled conservative boxes, not a continuous clearance proof or real tractor CAD.

The prior bale pickup/stack controller was tuned to the old geometry and still
contains old reach/angle and placement assumptions. Its full sequence has **not**
been recalibrated or validated for this geometry. Do not treat archived successes
as proof of calibrated-loader handling. The bale/contact implementation itself
is unchanged.

Remaining measurements: actual carrier hinge and complete MSL topology; lateral
pin spacing; lift/tilt travel and cylinder stroke; cylinder bore/rod diameters;
pressure/flow/response and installed hydraulic power. Photographs are still
needed for independent shape/pin overlay verification. Gazebo's existing stale
GUI-state and allocator/teardown issues remain separate from these geometry
checks; no claim of a permanent GUI repair is made.
