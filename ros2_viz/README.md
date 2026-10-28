# ROS 2 / RViz ground-truth visualization

Operate the **existing Gazebo simulation** and see the same tractor, moving
loader, spear carrier and bales in RViz2. This is **Gazebo ground truth, not bale
perception**. All object poses come from measured simulation state. Nothing in
this layer commands vehicles, attaches bales, changes friction, or runs planning.

![Live RViz scene with RGB, depth, measured bale boxes and point cloud](../docs/assets/ros2_ground_truth.png)

## Verified environment

Inspected on 2026-10-26: Ubuntu 22.04.5, Gazebo Harmonic **8.15.0**,
gz-physics **7.8.0**, DART backend selected by `scripts/run_spear.sh`.
There was no ROS installation initially. A working project-local runtime now
contains **ROS 2 Humble**, **ros_gz_bridge 0.244.12** from the OSRF
`ros-humble-ros-gzharmonic-bridge` package, and **RViz2 11.2.29**.

Humble/Harmonic is an explicitly documented alternative pairing using OSRF
packages, rather than Humble's default Fortress bridge. See the official
[compatibility matrix](https://github.com/gazebosim/ros_gz/tree/humble) and
[Gazebo ROS installation guide](https://gazebosim.org/docs/harmonic/ros_installation/).
Do not replace the existing Gazebo installation or install the default
`ros-humble-ros-gz-bridge` alongside the Harmonic-specific bridge.

## Run it

All commands below run from `~/bale_sim`, in separate terminals.

1. Start the existing camera-enabled manual spear scene:

   ```bash
   bash scripts/run_spear.sh
   ```

2. Start the visualization bridge, TF/marker node and RViz:

   ```bash
   bash ros2_viz/run.sh
   ```

3. Use the existing keyboard controller, with focus in its terminal:

   ```bash
   GZ_PARTITION=spear_manual python3 scripts/teleop_loader.py --spear
   ```

   W/S change speed, A/D change steering, C centers steering, U/J control lift,
   I/K control tilt, N neutralizes loader valves, Space stops everything.
   These are the existing latched controls; use small inputs.

If Gazebo is already running, **reuse it**; do not launch a second scene on the
same partition. The launcher defaults to `GZ_PARTITION=spear_manual` and
`ROS_DOMAIN_ID=42`. Set both explicitly when attaching to another session:

```bash
GZ_PARTITION=your_partition ROS_DOMAIN_ID=45 bash ros2_viz/run.sh
```

For the original grip world, launch it with a named partition and attach with
that same partition. Its three bale dimensions are read from its live scene,
not replaced with the spear dimensions:

```bash
GZ_PARTITION=grip_ros bash scripts/run_sim.sh
GZ_PARTITION=grip_ros bash ros2_viz/run.sh
GZ_PARTITION=grip_ros python3 scripts/teleop_loader.py
```

The complete live acceptance test was performed on the **spear** scene; the grip
adapter uses the same model/link names but has not had a separate lift trial.

Ctrl-C in `run.sh` stops only its visualization processes. It leaves Gazebo and
teleop running. Closing its RViz window normally also ends that visualization
session. To run the bridge without opening a window, or open a view separately:

```bash
bash ros2_viz/run.sh --no-rviz
bash ros2_viz/view.sh
```

Each launch saves logs, the resolved bridge YAML and live geometry manifest in
`runs/ros2_viz_<unique>/`. A per-domain lock prevents duplicate launches by this
tool. Use a private ROS domain and do not additionally bridge Gazebo odometry TF
onto `/tf`; this visualization already owns the tractor frames.

## Dependencies and installation

The local runtime was downloaded and verified on the development machine; it
is not included in a fresh checkout. Build the simulation plugins following the
[root README](../README.md#build-and-run-the-manual-spear-scene), then use the
installer below if a compatible ROS environment is not already available.
`run.sh`, `view.sh` and `verify.sh` automatically source the local runtime when
present. For ROS CLI commands:

```bash
source ros2_viz/environment.bash
ros2 topic list
```

The local runtime lives in ignored `runs/ros2_runtime/` (about 708 MB including
downloads and apt metadata). It is not committed. If removed, recreate it with:

```bash
bash ros2_viz/install_local_runtime.sh
```

This downloads packages through signed ROS/Ubuntu/OSRF apt repositories and
extracts them locally using `dpkg-deb`; it does not install system packages,
change `/opt/ros`, or execute maintainer scripts. The launcher supplies the
relocated library/Python paths. This alternative was tested here; for a normal
system installation, run in your own terminal (requires your sudo password):

```bash
bash ros2_viz/install_dependencies.sh
```

The system installer refuses package removals. The local installer expects the
existing Ubuntu 22.04 and OSRF apt sources and Gazebo Python bindings. Do not run
either installer inside the project's autonomy virtualenv. ROS uses system
Python 3.10; no colcon build is necessary for these standalone `rclpy` nodes.

## Architecture and data provenance

```mermaid
flowchart LR
  G[Existing Gazebo + DART] -->|SceneBroadcaster poses and geometry| O[Read-only Gazebo observer]
  G -->|RGB / depth / CameraInfo / cloud| O
  O -->|Normalized Gazebo messages| B[Official ros_gz_bridge]
  G -->|World simulation clock| B
  B --> N[rclpy ground-truth TF and semantic node]
  B --> R[RViz2 images and cloud]
  N -->|TF / markers / poses / trajectory| R
```

- `gazebo_observer.py` queries `/world/tractor_world/scene/info`, obtains model
  and link **entity IDs**, geometry and fixed sensor poses, then subscribes to
  `/world/tractor_world/pose/info`. Link poses in this stream are relative to
  their model; model poses are relative to the world. Entity IDs distinguish
  the identically named `bale_link` instances. Each published transform packet
  uses one complete measured packet and its original simulation timestamp.
  Missing measurements are never filled with default positions.
- No world, SDF, physics plugin, actuator parameter or teleop implementation was
  changed for this integration. The existing `/spear/world_poses` remains intact;
  SceneBroadcaster is used because it also exposes the boom and other links.
- `config/bridge.yaml` bridges only Gazebo → ROS. Supported message conversions
  were checked against the installed bridge and then exercised live. It does
  **not** publish `/tf` directly: normalized transforms arrive on a private input
  topic, and the semantic node is the single TF authority.
- `semantic_node.py` publishes measured world poses, a bounded 5,000-pose actual
  trajectory, semantic markers and TF. Tractor primitives come from actual live
  visual geometry. Bale boxes use each model's largest box visual and its local
  transform. The current spear scene measures **1.2192 × 2.4384 × 0.9144 m** in
  local X/Y/Z: 4 × 8 × 3 ft. Colors and label offsets are presentation choices.
- Sensor image/cloud bytes and timestamps are preserved. Only frame headers are
  normalized. RGB/depth mounts are extracted from the scene. CameraInfo is
  bridged from the real Gazebo calibration stream. Both sensors share a native
  CameraInfo topic here; packets are routed to separate RGB/depth ROS topics
  using their original sensor frame IDs. No calibration is copied or invented.
- The depth cloud is Gazebo's actual `/tractor/camera/depth/points` output.
  It uses camera **body axes** (+X forward); images use ROS optical axes
  (+Z forward, +X right, +Y down). These frames are deliberately distinct.
  Live depth/cloud samples verified this convention.

Gazebo's scene reply omits `Sensor.topic` here. The observer therefore checks
actual Transport discovery for the existing `/tractor/camera/{rgb,depth}` or
`/tractor/camera/front/{rgb,depth}` layout. Absent or ambiguous topics cause an
explicit error. Nonstandard names can be selected with `--rgb-topic` and
`--depth-topic` on `run.sh`; sensor names must still be `front_rgb/front_depth`.

## ROS topics

| Topic | Message | Source / purpose |
|---|---|---|
| `/clock` | `rosgraph_msgs/Clock` | Gazebo world simulation clock |
| `/ground_truth/transforms` | `tf2_msgs/TFMessage` | Normalized measured transform packets; node input |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | Dynamic measured links and fixed camera mounts |
| `/ground_truth/manifest` | `std_msgs/String` | JSON live geometry and provenance |
| `/ground_truth/markers` | `visualization_msgs/MarkerArray` | Tractor primitives, headings, bale boxes and IDs |
| `/ground_truth/tractor/base_link/pose` | `geometry_msgs/PoseStamped` | Measured chassis origin in world |
| `/ground_truth/tractor/loader_boom/pose` | `geometry_msgs/PoseStamped` | Measured boom in world |
| `/ground_truth/tractor/attachment_carrier/pose` | `geometry_msgs/PoseStamped` | Measured spear/grip carrier in world |
| `/ground_truth/bale_1/pose`, `/ground_truth/bale_2/pose` | `geometry_msgs/PoseStamped` | Measured bales (additional discovered IDs supported) |
| `/ground_truth/tractor/trajectory` | `nav_msgs/Path` | Actual measured tractor trail, green |
| `/ground_truth/planned_path` | `nav_msgs/Path` | Existing plan when available, blue |
| `/ground_truth/target` | `geometry_msgs/PoseStamped` | Existing target when available, red |
| `/tractor/camera/rgb/image_raw` | `sensor_msgs/Image` | `rgb8`, current sensor 640 × 480 |
| `/tractor/camera/depth/image_raw` | `sensor_msgs/Image` | `32FC1`, axial depth in meters |
| `/tractor/camera/rgb/camera_info` | `sensor_msgs/CameraInfo` | Actual Gazebo intrinsics |
| `/tractor/camera/depth/camera_info` | `sensor_msgs/CameraInfo` | Actual depth sensor calibration with depth optical frame |
| `/tractor/camera/depth/points` | `sensor_msgs/PointCloud2` | Actual Gazebo depth cloud |

All visualization nodes and RViz use simulation time. Sensors use sensor-data
QoS at ROS subscriptions; the saved RViz sensor displays use Best Effort,
compatible with both reliable and best-effort publishers. Markers update at up
to 10 Hz and measured TF packets at up to 30 Hz wall time, retaining sim stamps.

## TF hierarchy

```text
world
├── tractor/base_link                 actual chassis origin, 1.05 m above model origin
│   ├── tractor/loader_boom           dynamic measured relative pose
│   │   └── tractor/attachment_carrier  dynamic measured relative pose; spears rigidly part of it
│   ├── tractor/rgb_camera_link       fixed physical sensor pose
│   │   └── tractor/rgb_camera_optical_frame
│   ├── tractor/depth_camera_link
│   │   └── tractor/depth_camera_optical_frame
│   └── tractor/<other link names>    measured links, including wheels / steering hubs
├── bale_1
└── bale_2
```

The existing SDF has no separate articulated spear link; the four shaft visuals
belong to `attachment_carrier`. Creating an extra independently moving spear
frame would misrepresent this model. Fixed camera mounts alone use static TF.
The boom, carrier, wheels and bales always use measured dynamic transforms.
Other tractor links are expressed relative to the chassis; the loader carrier
is expressed relative to the boom. World is the Gazebo world, with Z up and
tractor +X forward. No map/odom/localization frame is invented in this phase.

## Existing target and planned path

`bale_autonomy/visualization.py` already draws the planner's path, driven trail
and stopping goal using visual-only Gazebo models. It does not publish ROS paths.
The observer recognizes its actual `autonomy_plan_*` and `autonomy_goal_*`
objects in scene updates and reconstructs their line geometry; it never creates
new path objects. This optional adapter has a geometry regression test but has
not yet had a full autonomous approach + RViz live trial. Its inputs do not exist
in manual spear operation, so the target and planned path displays are empty.

A future ROS planner can instead publish:

- `/visualization_input/planned_path`: `nav_msgs/msg/Path`, world frame.
- `/visualization_input/target`: `geometry_msgs/msg/PoseStamped`, world frame.

These are visualization inputs only. They do not command the tractor or create
an implemented motion planner. Do not simultaneously use two target providers.

## Verification

Run the read-only check while the bridge and simulation are active:

```bash
bash ros2_viz/verify.sh --duration 20
```

To verify your manual movement, run this and drive/lift a bale during the interval:

```bash
bash ros2_viz/verify.sh --duration 90 --require-motion --require-bale-lift
```

It independently subscribes to native Gazebo poses, compares ROS world poses
at **identical timestamps**, verifies the full TF connection to world and single
publishers, checks actual bale dimensions against markers, and checks images,
CameraInfo, clock and cloud. It compares sampled cloud XYZ with real depth pixels
to catch body/optical frame mistakes. Results go to `runs/ros2_viz_verification.json`.

For an isolated reproducible physical pickup test using the existing validator:

```bash
bash ros2_viz/test_handling.sh
```

This opens a separate Gazebo GUI with sensors enabled, selects the existing
level-entry comparison (`--case A --entry-angle 0 --no-insertion-preload`), and
uses a unique Gazebo partition and ROS domain 43. It does not control your manual
scene. Choose `--domain 44` if 43 is in use; `--duration 240` allows slower
machines. This requires a working desktop X11 rendering context here. The
validator's original controller and physical checks are unchanged.

Recorded results: [reviewed verification record](../docs/ros2_visualization_results.json).
The successful trial measured 0.925 m tractor travel, 0.202 rad boom rotation,
and approximately 0.503 m maximum bale rise. All ten ROS checks passed. The
existing physical validator also passed pickup/retention, with a final lift of
0.496 m. Gazebo teardown still needed SIGKILL; physical success and cleanup status
are distinct. Earlier server-only rendering attempts and domain conflicts are
retained in the record, not counted as passing motion tests.

Other checks:

```bash
python3 -m unittest discover -s ros2_viz/tests -v
source ros2_viz/environment.bash
ros2 topic hz /ground_truth/tractor/base_link/pose
ros2 topic hz /tractor/camera/rgb/image_raw
ros2 run tf2_ros tf2_echo world tractor/attachment_carrier
ros2 run tf2_ros tf2_echo world bale_1
ros2 topic info /tf --verbose
```

## Troubleshooting and limits

- **No scene / no frames:** first start Gazebo, match `GZ_PARTITION`, and ensure
  simulation is playing. Use `GZ_PARTITION=spear_manual gz topic -l` and inspect
  the newest observer/bridge/semantic logs. Visualization never advances poses
  on its own while Gazebo is paused.
- **ROS CLI sees nothing:** `source ros2_viz/environment.bash`; confirm matching
  `ROS_DOMAIN_ID` (default 42). Prefer system Python, not `.venv/bin/python`.
- **No images:** use the manual `run_spear.sh`, which enables Sensors/Ogre2. A
  normal headless physics validator disables cameras. Both camera names and live
  topics must be discoverable. Read-only `probe_gazebo.py` can inspect the scene.
- **Black depth panel:** keep Normalize Range **off**, Min Value 0.1 and Max
  Value 30 in the saved display. Gazebo emits `inf` for the sky/out-of-range
  pixels; Humble RViz's automatic min/max includes these, making finite pixels
  black. Fixed display scaling was visually verified; raw depth is untouched.
- **Cloud offset:** use the saved `tractor/depth_camera_link` body frame. Do not
  relabel its XYZ as optical without rotating the points. Optical TF belongs to
  images/CameraInfo. The live verifier checks this explicitly.
- **Rendering / EGL warnings:** this desktop uses Mesa llvmpipe. Existing manual
  launch auto-selects software rendering. RViz worked with OpenGL 4.5. Server-only
  EGL trials failed initialization here; use the working GUI/X11 route. No GPU
  permissions, drivers or system rendering libraries were changed.
- **Already running:** reuse the existing session; Ctrl-C its owning terminal
  before relaunching. Do not run multiple observer instances on one Gazebo
  partition, even if their ROS domain IDs differ: their normalized Gazebo topics
  would still overlap. Do not run competing command controllers.
- **Restart / reset:** decreasing sim timestamps clear the actual trajectory.
  After restarting Gazebo or changing object topology, restart visualization so
  it rediscovers entity IDs and geometry. Runtime bale spawn/deletion and arbitrary
  nested model structures are not generalized in this adapter. Missing complete
  state stops publication rather than inventing object poses.
- **Scope:** calibrated straw behavior, SLAM, perception, semantic-map persistence,
  motion planning and recovery are not implemented here. Future perception
  should use separate estimated-object topics and compare against `/ground_truth`
  for evaluation, preserving this read-only truth pipeline.
