#!/usr/bin/env bash
# Run from your own terminal: bash ros2_viz/install_dependencies.sh
set -euo pipefail
. /etc/os-release
[[ "$ID:$VERSION_ID" == ubuntu:22.04 ]] || { echo 'This installer supports Ubuntu 22.04 / ROS Humble only.'; exit 1; }
sudo apt-get update
sudo apt-get install -y ca-certificates curl gnupg
key_file="$(mktemp)"
trap 'rm -f "$key_file"' EXIT
curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o "$key_file"
sudo install -m 644 "$key_file" /usr/share/keyrings/bale-ros-archive-keyring.gpg
# ROS's documented apt endpoint uses HTTP; apt verifies signed repository
# metadata and package hashes. HTTPS currently has a hostname mismatch here.
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/bale-ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main" | sudo tee /etc/apt/sources.list.d/bale-ros2.list
sudo apt-get update
# Harmonic bridge comes from the existing OSRF Gazebo repository. Do not install
# Humble's default ros-gz bridge (Fortress) or replace the physics installation.
packages=(ros-humble-ros-base ros-humble-rviz2 ros-humble-tf2-ros
          ros-humble-ros-gzharmonic-bridge python3-yaml)
plan="$(sudo apt-get --simulate install "${packages[@]}")"
if [[ "$plan" == *$'\nRemv '* ]]; then
  echo "$plan"
  echo 'Refusing an installation that removes existing packages. Review dependencies manually.' >&2
  exit 1
fi
sudo apt-get install --no-remove "${packages[@]}"
echo 'Ready. Start a new terminal or source /opt/ros/humble/setup.bash.'
