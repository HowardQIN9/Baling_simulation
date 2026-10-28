# Withdrawal binding investigation — 2026-10-26

## Reproduced defect

The earlier material model represented transverse support as a bilateral spring
about a passage center. Plastic yielding translated that center toward the shaft.
After sideways crushing, moving back to the original, previously clear entry
line could therefore leave a spring force pointing the other way. The model
was pulling toward a shifted reference instead of describing compressive contact
against the walls of an opened passage.

A regression using the existing parameters reproduced **3,048 N per shaft** of
false lateral force after returning to the original passage. This failed before
the fix. Axial friction used `mu * (confinement + |bearing|)`, so that false force
also increased the possible axial sticking force. This is a demonstrated code
defect, not proof that every reported manual incident had the same cause; the
manual launcher did not retain a force history of the user's incident.

## Physics changes

`EmbeddedSpear.hh` now retains the original local passage anchor and represents
16 unilateral compressive wall directions around it. Each wall has elastic
compression, contact damping and a permanent outward crushing clearance.

- Crushing widens the local passage; it does not translate its center.
- An open wall gap carries neither spring tension nor adhesive damping.
- Compressive damping is clamped so a separating contact cannot pull the shaft.
- Angular quadrature preserves the configured small-deflection transverse
  stiffness. Individual wall limits bound the resultant by the existing bearing
  capacity times actual embedded length.
- Axial bristle friction remains, with its existing insertion/withdrawal factors.
  Its Coulomb bound uses confinement plus the **sum of compressive wall loads**,
  rather than a signed resultant or a phantom spring across crushed space.
  This may increase real friction when several wall loads partially cancel;
  friction has not been reduced to make extraction pass.
- Finite shaft/material slab intersections determine support and application
  points. Slabs cover the full box projection. Reversed and perpendicular
  alignment retain material history; the old `axis dot entry_axis < 0.1` reset
  is removed. Only geometric separation or simulation reset clears the passage.

Parameter values are unchanged: insertion/withdrawal friction **0.4/0.3**, ground
and bale-to-bale friction **0.2**, transverse stiffness **200,000 N/m²**, bearing
limit **5,000 N/m**, and cutting resistance **60 N/shaft**. Config SHA-256 before
and after is `db82046f4f361ef10c591d73922ea4c24b54608c7b7a66e41bfdb9ef2c4646af`.
No controller release trigger, attachment switch, changed acceptance limit, or
friction tuning was used for this fix.

The material model is still a slender sampled foundation, with transported wall
cross-sections and local crushing memory. It is not a complete spatial straw
compaction field. Damage is not retained after full geometric exit. Large
rotation, angular quadrature convergence, actual spear taper and measured
force/deflection behavior still require further study.

## Alignment and remaining physical resistance

For a straight shaft sliding along its own axis, translating it backward must
not create lateral strain simply because it is tilted relative to the ground.
The regression verifies this at 0.08 rad tilt, through complete geometric exit.
Cutting remains zero during withdrawal and available resistance decreases with
actual overlap.

Reversing horizontally while keeping a pitched shaft fixed is different: it
moves the shaft sideways relative to its passage. The remaining intact walls
should then carry compression and friction. The test preserves this response;
it does not suppress bearing forces whenever motion reverses. Excessive preload
or misalignment can still move a supported bale or require real extraction work.
The values below come from prescribed shaft-motion tests, not a free tractor or
field measurement:

| Horizontal withdrawal misalignment | Peak resultant per shaft | Extraction work |
| --- | ---: | ---: |
| 0.04 rad | 803 N | 132 J |
| 0.08 rad | 1,535 N | 243 J |
| 0.12 rad | 1,917 N | 319 J |

All reached geometric exit, with finite bearing and no cutting force. These
results also show why stiffness/capacity/friction require field calibration;
they are not a claim of accurate real-bale extraction loads.

## Verification

`tests/test_spear_withdrawal.cc` covers:

- Crushing followed by return to the original passage: force drops from the
  reproduced old 3,048 N to **0 N**, at 16/32/64 longitudinal samples.
- No normal spring or damping adhesion inside an opened gap.
- Axial friction after unloading is bounded by the unchanged confinement term.
- Tilted axial withdrawal: no spurious bearing, shrinking overlap, no cutting,
  and release through geometric exit.
- Withdrawal work at 0.5/1/2 ms timesteps: 5.54887/5.54749/5.54455 J (under 0.1%
  spread for this case).
- Genuine misalignment still produces bounded bearing and withdrawal work.
- Perpendicular/reversed axes retain finite material integration without an
  angle-triggered history clear.
- A closed lateral crushing/unloading cycle has positive net absorbed work
  (220.287 J for the tested history). This is a limited passivity check, not a
  complete rotating-contact energy/convergence proof.

The existing support, four-face symmetry, force-cap, reaction-moment and release
checks continue to pass. Geometry/controller, teleop and older autonomy checks
also pass. Live trial results are recorded separately in
[withdrawal_results.json](withdrawal_results.json); previous revision outcomes
remain historical evidence in `handling_revision_results.json`.

## Live results with unchanged parameters

| Raw run under `runs/` | Outcome |
| --- | --- |
| `spear_20261026_210827_release_fc12a2` | Pickup, stack, full withdrawal and settle passed; zero measured bale following. Withdrawal cutting force stayed zero. |
| `spear_20261026_211043_sequence_f9aec4` | Stopped during insertion after bale movement exceeded 0.15 m, before any withdrawal. Retained as a separate low-friction approach failure. |
| `spear_20261026_211223_sequence_ee9c53` | Unchanged repeat passed the full mission through final hold (137.5 sim s), including withdrawal and two-bale lift/transport. |

The completed withdrawals started with about 327 N downward spear load and had
peak summed negative axial force about 343 N. Cutting remained zero throughout
withdrawal. Overlap and contact loads reached zero through geometric exit; no
release switch was used. The full mission's max logged travel tilt was 3.23°,
neighbor gap 0.121 m, and lower-bale bottom height stayed above 0.376 m. The upper
bale received zero direct material force during travel, so its support remained
native bale/bale contact. Both successful task reports separately record shutdown
`-9`; the allocator fault is not fixed. These few trials do not establish
reliability or calibration, and the preserved entry failure matters.

## Diagnostics and reproduction

The first 13 fields on `/spear/material/bale_1` and `bale_2` keep their existing
indices. Four fields are appended:

| Index | Field |
| ---: | --- |
| 13 | Signed summed axial force, N (positive along shaft-forward direction) |
| 14 | Sum of compressive wall normal loads, N |
| 15 | Number of active compressive wall contacts |
| 16 | Virgin cutting force, N; should be zero while backing out |

World force components still include both bearing and axial forces. A large
world-X reaction is not necessarily axial shaft friction when the shaft is
pitched. Use shaft orientation, normal load and signed axial force together.
Gazebo point-velocity offsets were checked against the installed Link API and
[official implementation](https://raw.githubusercontent.com/gazebosim/gz-sim/gz-sim8/src/Link.cc);
the existing link-origin/body-frame offsets were correct and were retained.

```bash
cmake --build spear_handling/build -j 2
ctest --test-dir spear_handling/build --output-on-failure
python3 spear_handling/validate.py --case release --entry-angle 0 --no-insertion-preload
```

For manual testing, close the old Gazebo/teleop session and restart:

```bash
bash scripts/run_spear.sh
# In another terminal from the project root:
python3 scripts/teleop_loader.py --spear
```

The old allocator/teardown fault remains separate from the material fix; saved
trial outcomes do not establish clean Gazebo shutdown.
