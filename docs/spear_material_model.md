# Spear penetration and support model

## Purpose

The default spear experiment now uses solid rigid bales with a local yielding
material interaction around each embedded shaft. It implements the handling
behavior discussed with the operator and recorded in
[field_video_review.md](field_video_review.md): relatively easy entry, a small
boom-down adjustment to maintain support friction, lifting at modest angles,
and extra downward loading before withdrawing from a placed bale.

This is a reduced-order interaction model. Bale shape, mass and inertia remain
rigid; individual straws, visual deformation, damage and binding twine are not
simulated. Parameters are provisional engineering values, not measured material
properties or a quantitative fit to the videos.

## Geometry and contact

- Each bale has one full-box collision: there are no pre-existing entry channels.
- Native collisions remain for bale/ground, bale/bale, attachment frame/bale and
  spear/ground. Only native spear/bale contact is filtered in material mode.
- Shaft and bale categories are 4 and 2, with collision masks 4 and 2.
  Identical category/mask values preserve exclusion when mesh loading falls
  back to the collide mask as its category (Harmonic mesh attachment path). Both sides
  exclude the native shaft/bale pair under DART's category/mask filtering.
- All shaft/material forces use actual finite overlap with the bale volume.
  Each shaft creates its own passage where it enters, including laterally
  shifted and modestly angled entries.
- The original channel baseline is available using
  `--config spear_handling/config_channels.json`; historical channel results
  must not be reported as material-model validation.

The generator is `spear_handling/generate.py`. The installed DART backend's
[collision-filter handling](https://raw.githubusercontent.com/gazebosim/gz-physics/gz-physics7/dartsim/src/SDFFeatures.cc)
was inspected, and live material trials report zero native shaft/bale callbacks
while material forces support the payload. Frame and ground collisions remain
physical rather than being replaced with synthetic forces.

## Material interaction

`src/EmbeddedSpear.hh` is independent of the Gazebo entity manager. Each passage
uses a configurable set of material cells distributed through the bale along
the initial entry ray (32 by default).

A cell becomes active as the finite shaft covers its interval. Virgin material
starts with no transverse spring strain at the shaft's actual location. Each
cell remembers a fixed passage anchor in bale coordinates and 16 unilateral
wall directions around the shaft. Walls transmit compressive spring/damping
forces only; their nonnegative clearances grow outward under plastic crushing.
They cannot pull across an open gap. Wall quadrature preserves the configured
small-displacement transverse stiffness and bounds the resultant bearing force
by the configured capacity times actual covered length.

Axial resistance uses a bristle spring/damper with a Coulomb cap based on
configured confinement plus the **sum of compressive wall loads**. Insertion
and withdrawal use their configured directional friction factors. Cutting
resistance is added only during virgin tip advancement. Static shaft friction
remains; uncovering cells progressively removes their support. There is no
universal penetration-percentage success threshold or fixed attachment.

The 2026-10-26 withdrawal fix replaces the former translated-center plastic
spring, which could create false reverse bearing after crushing. Material slabs
now cover the entire box projection; finite shaft/slab intersections are
integrated for either projection sign and perpendicular alignment without an
angle-triggered history reset. Forces are applied at covered shaft points.
The transported wall cross-sections remain a slender-foundation approximation,
not a full spatial damage/compaction field. See the
[withdrawal investigation](spear_withdrawal_fix.md) for regression evidence.

As the shaft withdraws, covered material length and available support decrease.
Full withdrawal removes all forces and resets the passage. Passage damage and
persistent holes after complete withdrawal are not retained in this version.
The finite-cell quadrature and simplified plasticity require convergence and
energy-accounting study before use as a high-fidelity material solver.

`src/SpearContact.cc` transforms the local forces into world coordinates and
applies an equal/opposite reaction to the implement **at the same world point**.
It accumulates each body's force and moment about its link origin and calls
`Link::AddWorldWrench`. This follows the inspected Gazebo
[link wrench implementation](https://raw.githubusercontent.com/gazebosim/gz-sim/gz-sim8/src/Link.cc).
The older optional drag path was also corrected to avoid treating an offset
from the link origin as an offset from the implement's center of mass.

## Boom motion and surface friction

Ground/deck and bale/bale friction coefficients remain constant. Extra resistance
comes from increased normal reaction when the embedded spears press down.

For a nearly stationary supported bale, the approximate vertical balance is
`support normal ≈ bale weight − vertical spear force on bale`.
A negative (downward) spear force therefore increases support reaction; an
upward force unloads it. This balance is an estimate, not a measured native
contact force. Turning moments, acceleration and multiple support contacts
must also be considered.

During first-bale insertion, the runner establishes partial engagement, lowers
the boom until a measured downward-force target is reached, and then follows
an entry trajectory aligned with the shaft direction. With downward-pointing
spears, merely driving horizontally while holding boom height makes an existing
passage rise; it can unload and push the bale. The compensating boom motion
handles this geometry without requiring perfectly level spears. The same
technique is used for lower-bale insertion in the two-bale sequence.

After placement, the runner lowers until the upper bale receives a downward
preload. It then holds the achieved boom position while withdrawing. Native
contact transfers the upper bale's weight and added load to the lower bale.
If the upper bale follows the spears by more than 0.15 m, withdrawal stops and
reports failure. `--no-insertion-preload` and `--no-release-preload` expose the
uncorrected motions as controlled comparisons; neither changes friction values.

During lifting, tilt control includes feedforward for boom velocity so the shaft
can maintain its requested world angle while the boom moves. Merely tracking
the changing tilt target produced excessive lag and tripped the 8-degree load
tilt guard in an intermediate two-bale trial, even after strengthening the
material parameters. The final sequence uses a modest +0.06 rad carrying angle,
a reduced combined-load lift command, and continuous alignment/tilt guards
during the lift as well as travel. These are controller choices, not measured
limits on real bale handling.

The lift/tilt joints, hydraulic controller, pressure limits and tractor platform
are reused. Boom targets and force targets are provisional. The runner still
uses simulator truth and force telemetry for physics experiments, not camera
perception or a real tractor interface.

## Parameters and telemetry

Default material values in `spear_handling/config.json`:

| Parameter | Default | Meaning |
| --- | ---: | --- |
| Transverse stiffness | 200,000 N/m² | Force per shaft displacement per embedded length |
| Transverse damping | 4,200 N·s/m² | Damping per embedded length |
| Bearing limit | 5,000 N/m | Bounded transverse force per embedded length |
| Axial stiffness | 10,000 N/m² | Bristle stiffness per embedded length |
| Axial damping | 200 N·s/m² | Bristle damping per embedded length |
| Confinement | 100 N/m | Unresolved radial load per embedded length |
| Cutting resistance | 60 N/shaft | Resistance during virgin advancement |
| Spear insertion friction | 0.4 | Axial Coulomb factor |
| Spear withdrawal friction | 0.3 | Independent reverse-slip Coulomb factor |
| Ground / bale friction | 0.2 / 0.2 | Native contact pair overrides |

Updated on 2026-10-22 at the operator's request: the spear friction coefficient
is now 0.4 and ground/bale-to-bale coefficients are both 0.2. All four vertical
faces (±X and ±Y) share the same material law; a regression compares equal
embedded length for entry, bearing and withdrawal on the rectangular bale.
Different face dimensions still change available penetration and contact geometry.
Coefficient ordering does not guarantee force ordering: surface friction depends
on support normal load, and spear resistance depends on confinement, bearing load,
embedded length and cutting resistance. These remain provisional values.

On 2026-10-23 the operator requested stronger penetration resistance. The tip
cutting term was increased from 20 to 60 N per shaft (up to 240 N across four
shafts, in addition to axial sliding resistance). The existing 0.02 m entry
ramp remains. This term acts only during advancement into virgin material;
withdrawal friction, bearing parameters and the shared four-face law are
unchanged. Bale/ground remains 0.2. This is a provisional tuning step, without
a new full-sequence validation or measured force calibration.

The first weaker setting (50,000 N/m² and 2,400 N/m) supported one bale but
failed the subsequent two-bale load/moment. That failed run is preserved. The
higher current setting was chosen to accommodate the combined load and moment
with less local compliance; it is not a measured calibration. Shallow or
poorly oriented engagement can still yield or tip because capacity and moment
support remain finite.

`/spear/material/bale_1` and `/spear/material/bale_2` publish `Double_V`:

`[sim_time, link_entity_id, summed_overlap_m, Fx, Fy, Fz, Tx, Ty, Tz,
active_cells, yielded_cells_this_step, summed_absolute_axial_force_N,
uncapped_viscous_power_proxy_W,
signed_axial_force_N, compressive_wall_normal_load_N, active_wall_contacts,
virgin_cutting_force_N]`.

The last four fields were appended by the withdrawal fix; existing field indices
are preserved. Signed axial force is along each shaft's forward axis and summed
over shafts. Positive compressive load sums local wall pressure magnitudes, so
it need not equal the net lateral force. The viscous proxy now includes active
compressive contacts only.

Forces and torques are on the bale in world coordinates; moments are about the
bale link origin. Overlap is summed over all shafts. The viscous power field is
a damping diagnostic, not a complete dissipated-energy or conservation score.
The existing `/spear/contact/state` format is preserved. Its shaft-contact
counter is normally zero in material mode because that native pair is filtered;
material force evidence is used for pickup verification instead.

Reports, generated SDF, config, traces and source/binary hashes are saved in
unique `runs/spear_*` folders. Small reviewed results are in
[material_results.json](material_results.json). Raw data remains git-ignored.
The existing Gazebo allocator/teardown problem is recorded separately from task
outcome; successful motion does not establish clean process shutdown.

## Support, directional resistance and control revision — 2026-10-23

Transverse stiffness is now 200,000 N/m² and damping 4,200 N·s/m². At 0.72 m
engagement of four shafts, pure-translation stiffness is about 576,000 N/m.
The 400 kg translational elastic-deflection estimate is approximately 6.8 mm,
versus 13.6 mm before this revision. This is not a full bale sag prediction:
eccentric loading, pitch, plasticity and slipping also matter. A material bench
check supports 400 kg in translation at 7 mm deflection without yielding.

The existing 5,000 N/m bearing cap is retained. It allows about 14.4 kN of total
transverse force at that overlap; the distribution and available moment can
still limit lifting. Doubling the cap merely to make a demo pass would hide
these limits. No rigid attachment or new success condition was introduced.

Insertion and withdrawal now have separate axial friction factors (0.4/0.3).
The bristle trial-force direction selects the factor, including static loading
at rest. Virgin advancement also adds 60 N/shaft cutting resistance; withdrawal
does not. Confinement plus current transverse bearing load provides a simple
compressed-material contribution in both directions. Persistent compaction,
fiber anisotropy and measured direction-dependent forces remain uncalibrated.
Older configs without `withdrawal_friction` retain the configured insertion
factor in both directions.

The spear-generated hydraulic branches use 75% of original flow and speed limits:
lift 45 L/min and 0.15 rad/s, tilt 33.75 L/min and 0.2625 rad/s. Spool time constant
is 0.22 s, previously 0.12 s; pressure limits remain unchanged. These are adjustable
under `hydraulics` in config. The shared hydraulic plugin defaults remain 0.12 s,
so the original grip scene's hydraulic settings are preserved.

Manual keyboard commands now use smaller targets and rate limits: speed increments
0.05 m/s, steering-angle increments 0.04 rad, valve increments 0.10; slew limits
0.3 m/s², 0.2 rad/s steering and 0.5 valve units/s. Steering is converted to yaw
rate using Ackermann curvature, avoiding a fixed yaw rate divided by near-zero
speed. Steering is applied while rolling. N immediately neutralizes loader
commands; Space immediately clears all commands/targets; hydraulic spool dynamics
still govern physical stopping. Buffered keys are drained to prevent stale repeats
from delaying Space/Q.

Manual worlds and GUI validation retain RGB/depth cameras and the Sensors system;
headless physics trials omit rendering sensors. Adjacent yellow visual-only
housings identify the co-located ideal RGB/depth viewpoints without changing
optical poses, mass or contact. The manual GUI includes an RGB ImageDisplay at
`/tractor/camera/rgb`. Depth is at `/tractor/camera/depth`; viewers must use the
same `GZ_PARTITION`. Topic selection follows the
[Gazebo ImageDisplay configuration](https://gazebosim.org/api/gui/8/classplugins_1_1ImageDisplay.html).

The automatic runner now also ramps drive-speed requests at 0.3 m/s² through
forward/brake/reverse/hold transitions instead of sending speed steps. This
mirrors the smoother manual input and avoids testing low-friction stacks with
unnecessarily abrupt command changes. Immediate stop-on-error remains.

Current validation also exposed sensitivity of the scripted trajectory. The old
600 N insertion preload caused pushing with ground mu 0.2, shaft mu 0.4 and the
stronger cutting term; extra bearing load increases shaft friction too. A level
entry without extra preload passed pickup. Fixed-height placement then applied
about 6.5 kN downward and failed withdrawal. Placement now stops on measured load
transfer/preload, rather than fixed height alone. A repeat pickup/stack/release
passed with about 383 N downward at withdrawal start and zero measured bale
following. This comparison changes controller motion, not material parameters or
acceptance limits. See [current results](handling_revision_results.json).

The final full comparison passed with level entry and no added insertion preload:
pickup, stacking, force-guided release, lower-bale entry, two-bale lift and ramped
forward/brake/reverse/hold. Maximum logged travel tilt was 3.49°; upper bale had
zero direct material force. This single success and all preceding failures are
recorded in the current results. It is not a reliability or calibration claim.

## Recorded behavior

The earlier parameter set (ground/bale-to-bale 0.4, spear 0.3) was exercised
in the following controlled cases. These outcomes have not been revalidated
with the 2026-10-22 friction settings. These
are selected experiments, not a statistical reliability study. Raw run IDs and
all preserved development failures are in `material_results.json`.

| Case | Observed outcome |
| --- | --- |
| Full sequence | Passed twice with identical source/binary hashes: pickup, stack, full withdrawal, lower-bale entry, two-bale lift and slow forward/reverse travel. Maximum logged travel tilt was 4.97°; upper bale received zero direct material force during travel. |
| No insertion correction | Bale moved 0.152 m; push guard blocked lifting. |
| No release preload | Upper bale followed the spears 0.153 m; withdrawal stopped. |
| Lateral +0.12 m, entry -0.06 rad | Pickup and retention passed without channel alignment. |
| Shallow 0.24384 m target | Target reached, but pickup failed: rise 0.226 m, about 26.9° final tilt and 0.067 m overlap. |

The omission comparisons use the same final material and friction parameters as
the nominal sequence. They demonstrate the modeled load-transfer mechanism;
they do not establish that all real bales require the same preload or trajectory.

## Commands

```bash
cmake --build spear_handling/build -j 2
ctest --test-dir spear_handling/build --output-on-failure
python3 tests/test_spear_geometry.py
python3 spear_handling/validate.py --case sequence
python3 spear_handling/validate.py --case sequence --gui --start-delay 15 --keep-open
python3 spear_handling/validate.py --case C
python3 spear_handling/validate.py --case A --no-insertion-preload
python3 spear_handling/validate.py --case release --no-release-preload
python3 spear_handling/validate.py --case A --config spear_handling/config_channels.json
```

Further work includes force/withdrawal calibration, sampled-length/timestep
convergence, repeatability across masses and angles, persistent material damage,
contact-force measurement, stronger energy diagnostics and a storage guard.
