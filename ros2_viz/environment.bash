# Source this for ROS CLI use. run.sh also sources it automatically.
bale_viz_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
bale_viz_local="$bale_viz_root/runs/ros2_runtime/rootfs"
if [[ -f /opt/ros/humble/setup.bash ]]; then
  source /opt/ros/humble/setup.bash
elif [[ -f "$bale_viz_local/opt/ros/humble/local_setup.bash" ]]; then
  export COLCON_CURRENT_PREFIX="$bale_viz_local/opt/ros/humble"
  source "$COLCON_CURRENT_PREFIX/local_setup.bash"
  export LD_LIBRARY_PATH="$bale_viz_local/usr/lib/x86_64-linux-gnu:$bale_viz_local/usr/lib:$LD_LIBRARY_PATH"
  export PYTHONPATH="$bale_viz_local/usr/lib/python3/dist-packages:${PYTHONPATH:-}"
  export QT_PLUGIN_PATH="$bale_viz_local/usr/lib/x86_64-linux-gnu/qt5/plugins:${QT_PLUGIN_PATH:-}"
else
  echo 'ROS 2 missing. Run bash ros2_viz/install_dependencies.sh (system) or bash ros2_viz/install_local_runtime.sh (local).' >&2
  return 1
fi
export GZ_PARTITION="${GZ_PARTITION:-spear_manual}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
unset bale_viz_root bale_viz_local
