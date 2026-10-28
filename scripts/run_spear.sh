#!/usr/bin/env bash
# Manual spear scene: no autonomy runner or automatic valve commands.
set -euo pipefail
project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
for library in libBaleLoaderHydraulics.so libSpearContact.so libLoaderCylinderVisuals.so; do
  if [[ ! -f "$project_root/spear_handling/build/$library" ]]; then
    echo "Build the spear plugins first:"
    echo "  cmake -S spear_handling -B spear_handling/build -DCMAKE_BUILD_TYPE=RelWithDebInfo"
    echo "  cmake --build spear_handling/build -j 2"
    exit 1
  fi
done
export GZ_PARTITION="${GZ_PARTITION:-spear_manual}"
mkdir -p "$project_root/runs"
# Hold a partition lock for the lifetime of this launch and its children.
# A second server on the same partition makes scene/control discovery ambiguous.
spear_lock_name="${GZ_PARTITION//[^a-zA-Z0-9_-]/_}"
exec 9>"$project_root/runs/spear_manual_${spear_lock_name}.lock"
if ! flock -n 9; then
  echo "A manual spear scene is already running on GZ_PARTITION=$GZ_PARTITION." >&2
  echo "Use its window, or close that scene before starting another." >&2
  exit 1
fi

# Remote desktops can expose llvmpipe while EGL still probes inaccessible GPUs.
# Auto selects Mesa software rendering for this case, without changing drivers.
spear_render_mode="${SPEAR_RENDER_MODE:-auto}"
case "$spear_render_mode" in
  auto)
    if command -v glxinfo >/dev/null 2>&1; then
      spear_gl_info="$(timeout 5 glxinfo -B 2>/dev/null || true)"
      if [[ "$spear_gl_info" == *llvmpipe* || "$spear_gl_info" == *softpipe* ]]; then
        spear_render_mode=software
      else
        spear_render_mode=native
      fi
    else
      spear_render_mode=native
    fi
    ;;
  software|native) ;;
  *) echo "SPEAR_RENDER_MODE must be auto, software, or native." >&2; exit 1 ;;
esac
if [[ "$spear_render_mode" == software ]]; then
  export LIBGL_ALWAYS_SOFTWARE=1
  if [[ -z "${__EGL_VENDOR_LIBRARY_FILENAMES:-}" && -f /usr/share/glvnd/egl_vendor.d/50_mesa.json ]]; then
    export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/50_mesa.json
  fi
fi
echo "Rendering mode: $spear_render_mode (override with SPEAR_RENDER_MODE=software or native)"
spear_run_dir="$(mktemp -d "$project_root/runs/spear_manual_XXXXXX")"
python3 "$project_root/spear_handling/generate.py" --sensors --output "$spear_run_dir/world.sdf"
python3 - "$project_root" "$spear_run_dir" <<'PYGUI'
from pathlib import Path
import sys
root, run = map(Path, sys.argv[1:])
(run/'gui.config').write_text((root/'worlds/autonomy_gui.config').read_text().replace(
    '6 -14 15 0 0.78 1.57', '6 -12 8 0 0.48 1.57').replace(
    'Autonomous bale approach', 'Manual spear handling').replace(
    'target="3D View"', 'target="Manual spear handling"'))
with (run/'gui.config').open('a') as gui:
    gui.write('''
<plugin filename="ImageDisplay" name="Spear RGB camera">
  <gz-gui>
    <title>Tractor RGB camera</title>
    <property type="string" key="state">floating</property>
    <property type="double" key="width">360</property>
    <property type="double" key="height">300</property>
    <property type="double" key="x">900</property>
    <property type="double" key="y">60</property>
  </gz-gui>
  <topic>/tractor/camera/rgb</topic>
  <topic_picker>false</topic_picker>
</plugin>
''')
PYGUI
echo "Manual spear scene. GZ_PARTITION=$GZ_PARTITION"
echo "In another terminal: GZ_PARTITION=$GZ_PARTITION python3 scripts/teleop_loader.py --spear"
exec gz sim -r --physics-engine gz-physics-dartsim-plugin --gui-config "$spear_run_dir/gui.config" "$@" "$spear_run_dir/world.sdf"
