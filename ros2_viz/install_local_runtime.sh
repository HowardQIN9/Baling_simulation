#!/usr/bin/env bash
# Optional non-root, project-local extraction of official signed apt packages.
# Does not install system packages or run package maintainer scripts.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
runtime="$root/runs/ros2_runtime"
mkdir -p "$runtime/apt/lists/partial" "$runtime/apt/archives/partial" "$runtime/rootfs"
curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o "$runtime/apt/ros.key"
cp /etc/apt/sources.list "$runtime/apt/sources.list"
cat /etc/apt/sources.list.d/gazebo-stable.list >> "$runtime/apt/sources.list"
echo "deb [arch=$(dpkg --print-architecture) signed-by=$runtime/apt/ros.key] http://packages.ros.org/ros2/ubuntu jammy main" >> "$runtime/apt/sources.list"
opts=(-o "Dir::State::lists=$runtime/apt/lists" -o "Dir::Cache::archives=$runtime/apt/archives"
      -o "Dir::Etc::sourcelist=$runtime/apt/sources.list" -o 'Dir::Etc::sourceparts=-'
      -o Debug::NoLocking=true -o "APT::Sandbox::User=$(id -un)")
apt-get "${opts[@]}" update
packages=(ros-humble-ros-base ros-humble-rviz2 ros-humble-tf2-ros ros-humble-ros-gzharmonic-bridge)
plan="$(apt-get "${opts[@]}" --simulate install "${packages[@]}")"
if [[ "$plan" == *$'\nRemv '* ]]; then
  echo "$plan"
  echo 'Refusing conflicting dependency resolution.' >&2
  exit 1
fi
apt-get "${opts[@]}" --download-only --no-remove -y install "${packages[@]}"
for archive in "$runtime"/apt/archives/*.deb; do
  dpkg-deb -x "$archive" "$runtime/rootfs"
done
echo "Official ROS packages extracted to $runtime/rootfs. No system packages changed."
