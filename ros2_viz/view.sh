#!/usr/bin/env bash
# Open another RViz view of an already-running bridge; publishes no simulation TF.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
set +u
source "$root/ros2_viz/environment.bash"
set -u
exec ros2 run rviz2 rviz2 -d "$root/ros2_viz/config/bale_ground_truth.rviz" --ros-args -p use_sim_time:=true
