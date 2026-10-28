#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
set +u
source "$root/ros2_viz/environment.bash"
set -u
cd "$root"
exec /usr/bin/python3 ros2_viz/test_handling.py "$@"
