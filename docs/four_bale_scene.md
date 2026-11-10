# Four staggered bales: reference-image scene

The reference is `bale_distribution_top_view.png` from the Windows Downloads
folder. This scene implements its two staggered columns, bottom-left tractor
start and right-hand target area. The image has no metric dimensions: the
coordinates below preserve its arrangement while leaving space for future
Ackermann turns. They are not a surveyed or pixel-scale reconstruction.

```bash
cd /home/howard/bale_pickup_sim/Baling_simulation
.venv/bin/python -B spear_handling/four_bale_scene.py
```

This opens a live **scene preview**, with no autonomous motion. Close Gazebo or
press Ctrl+C to exit. The launcher prints the exact command for manual control
in another terminal, including its unique `GZ_PARTITION` and `--spear` option.
Do not launch the two-bale controller against this scene: that controller still
assumes straight world-X operations and the original two-bale identities.

Use `--headless --duration 5` for a startup/layout check or `--generate-only` to
write the SDF, resolved configuration, layout and annotated top view without
starting Gazebo. Every invocation writes a new `runs/four_bale_scene_*` folder.

## Layout and preserved models

Top-view world +X is right and +Y is up. All bales and the tractor initially
face +Y (yaw pi/2). The existing bale's local X dimension is 1.2192 m and local
Y is 2.4384 m: rotating it this way makes the broad face horizontal in the
reference. A +Y approach enters through that long face, across its short depth.

| Object | X (m) | Y (m) |
| --- | ---: | ---: |
| Tractor | -13 | -15 |
| B1 | -6 | -5 |
| B3 | -6 | 7 |
| B2 | 6 | -2 |
| B4 | 6 | 10 |
| Target slot 1 | 17.7308 | 4 |
| Target slot 2 | 20.2692 | 4 |

The field is 60 x 60 m, including collision support under the entire target area.
The target-area and slot markings are visual only. The two target stacks are
side by side with 0.10 m between their bale edges: centre spacing 2.5384 m.
Each slot marker uses the exact 2.4384 x 1.2192 m footprint; the enclosing
target area is 6 x 3 m. This specifies desired placement, not achieved accuracy
for an autonomous two-pair mission, which is not yet connected. The tractor, hydraulics,
spears, bale geometry, collisions, mass and material parameters are copied from
the existing spear generator. Each bale remains 300 kg. Ground friction is
0.25, internal insertion friction 0.10, withdrawal friction 0.30, bale/bale
friction 0.20 and cutting force 165 N per shaft.

`four_bale_layout.json` records the provisional same-column pairs B1 -> B3 and
B2 -> B4. For each pair, the first member goes on top of the second; the lower
member is then speared to carry both to one target slot. This metadata describes
the intended mission, not an implemented autonomous controller.

## Verification

`four_bale_scene_20261109_121852_173830` loaded successfully with the GUI,
verified all four settled bale positions and +Y long-face normals, checked the
tractor start, and exited with server code 0. All 82 Python tests passed,
including comparisons of the original and generated tractor/bale model contents
and spear mesh content, field support beneath the target, reference staggering,
and rejection of wrong-face orientations.

The earlier startup run `four_bale_scene_20261109_121759_571461` checked the bale
poses but preceded correction of the enlarged ground-box dimensions. Use the
later verified run or regenerate with the current script.

## Next development steps

1. Finish a truth-guided four-bale mission: collision-aware Ackermann navigation,
   long-side approach alignment, stack and withdraw, pair transport, unload,
   then return for the second pair. Extend the controller to selected bale IDs
   and arbitrary world headings; its current X-only logic cannot be reused
   unchanged. Validate turning with payloads as well as straight-line handling.
2. Audit sensor visibility while empty, carrying one bale, carrying two, lowering
   onto a support, withdrawing and reversing. Preserve timestamped RGB, depth,
   joint states and estimated vehicle poses for each case.
3. Build a persistent object/task map: bale ID, estimated pose and uncertainty,
   last observation, and state (on ground, carried, stacked, delivered). Update
   moved bales explicitly. A remembered object map is useful before full SLAM.
4. Replace truth feedback with RGB-D observations and wheel/IMU odometry, while
   retaining simulator truth solely for evaluation. Reobserve before final
   alignment instead of expecting old map coordinates to give centimetre accuracy.
5. Evaluate SLAM if accumulated localization drift prevents revisiting targets.
   The feature-poor field and moving bales need consideration; moved bales should
   not be treated as permanent static localization landmarks.

The current model already includes paired front RGB and depth streams at
640 x 480, 15 Hz, 60-degree horizontal FOV, sharing an ideal viewpoint at model
(2.05, 0, 2.25) m and 0.20 rad downward pitch. The configured 30 m clipping plane
is a simulation setting, not evidence of real sensor depth performance.

Candidate additions to discuss after visibility measurements:

- A fixed, higher cab/roof view for scene observation when the load obscures the
  existing front camera.
- A close-range fork/loader view for entry height, relative bale pose and
  placement. A moving camera requires its joint-dependent transform, not a
  constant extrinsic transform to the tractor.
- A rear view if autonomous reversing needs visual obstacle detection; metric
  clearance requires a depth source or another range estimate, not RGB alone.

RGB-D is useful for metric relative geometry; RGB is useful for appearance and
recognition. Sensor placement, occlusion, registration and synchronization should
be verified before selecting a SLAM package. RTAB-Map is one later candidate
because its official implementation supports RGB-D, stereo and lidar SLAM; this
project has not integrated it here:
https://introlab.github.io/rtabmap/
https://github.com/introlab/rtabmap_ros

The adjacent-target revision was checked in
`four_bale_scene_20261109_122618_64e448` (headless scene verification, server
exit 0). All 83 Python tests passed, including edge spacing and containment of
both target footprints. No automatic travel speed is exercised by this scene
preview.

## Camera placement audit

The optional candidate RGB-D rig is available with `--sensor-rig candidates`.
See [sensor placement and recorded views](sensor_placement.md) for tested poses,
live image panels, startup and handling captures, and limitations. The intended
workflow is observe-and-remember while moving, not seeing all four bales at once.
