# Elliptical spear penetration regression and friction references

## Diagnosis and correction (2026-11-02)

The elliptical visual/collision mesh introduced a regression which the initial
10-step loading check did not catch. Gazebo Harmonic creates mesh collisions via
AttachMeshShape, rather than ConstructSdfCollision. The category bitmask applied
in the latter route was not reliably applied to the mesh. The old shaft
category/mask 4/5 and bale category/mask 2/3 depended on explicit categories;
with the mesh category falling back to its collision mask, the shared bit 1
allowed rigid spear/bale contact and prevented penetration.

The generator now sets shaft category/mask 4/4 and bale category/mask 2/2.
Ground and attachment-frame masks retain their default all-bit values, so their
contacts remain enabled. Geometry, mass, friction, material resistance and
controller trajectories are unchanged by this correction. The runner records
native contact telemetry and stops with a collision-configuration error if
native shaft/bale contact occurs in material mode.

Upstream implementation references:
- https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/physics/Physics.cc
- https://github.com/gazebosim/gz-physics/blob/gz-physics7/dartsim/src/SDFFeatures.cc

## Observed diagnostic evidence

User run `runs/insertion_20261102_232724_A_f4e1c4`: A, 300 kg, cutting 50 N/shaft,
ground friction 0.2, speed limit 0.5 m/s, tip height 0.36576 m. Bale displacement
0.51595 m; maximum insertion 0.0000241 m; maximum material horizontal force
0.000923 N. This movement cannot be explained by the logged material force.

After the collision-mask correction, one headless diagnostic with those same
settings (`runs/insertion_20261102_233023_A_155562`) reached 0.689118 m (within
the configured 0.012 m stopping tolerance of 0.70 m), reported zero horizontal
bale displacement, zero native shaft/bale contact callbacks, and 137440 native
bale/ground callbacks. Maximum material horizontal force was 463.849 N.
Gazebo exited cleanly. This is a software regression check, not friction
calibration or validation of all A/B/C controllers. Raw runs are locally ignored.
Earlier elliptical runs with rigid contact should not be used to fit cutting
or ground-friction coefficients.

At the current 0.5 m/s speed limit, gradual braking can also advance insertion
well past the 0.15 m phase trigger before the six-second dwell. In the diagnostic
run the dwell reached approximately 0.557 m. C's preload timing and tracking
remain an independent control limitation to inspect before interpreting C as
a controlled small-preload comparison.

## Friction research: do not conflate particle and whole-bale measurements

- *Modeling and Parameter Selection of the Corn Straw–Soil Composite Model
  Based on the DEM* (Agriculture 2024, 14, 2075): reports an inclined-test mean
  straw/soil static coefficient 0.21 and a fitted DEM value 0.25. This concerns
  straw specimens/soil, not the present 300 kg, approximately 18%-moisture bale.
  https://www.mdpi.com/2077-0472/14/11/2075
- *Design and Optimization for Straw Treatment Device Using Discrete Element
  Method (DEM)* (Agriculture 2025, 15, 152), Table 3, uses straw/soil static
  coefficient 0.489. This is a DEM contact parameter, not direct validation of
  whole-bale sliding on the user's ground.
  https://www.mdpi.com/2077-0472/15/2/152

Search did not establish a directly matching whole-bale measurement for this
crop, moisture, density and ground condition. Thus 0.5 can be an explicitly
labelled sensitivity trial, not a sourced universal calibrated coefficient.
The default remains 0.2. At 300 kg and no vertical spear force, mu=0.2 and 0.5
correspond approximately to 589 N and 1472 N friction limits. Measured pull-to-
slide forces on the actual surface would provide a better basis for calibration.
