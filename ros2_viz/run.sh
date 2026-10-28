#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
set +u
source "$root/ros2_viz/environment.bash"
set -u
export GZ_PARTITION="${GZ_PARTITION:-spear_manual}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
cd "$root"
exec /usr/bin/python3 ros2_viz/launch.py "$@"
