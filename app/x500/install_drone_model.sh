#!/bin/bash
# Copy the generated x500_sniff files into the host PX4 clone (S1). Copies only; no PX4 file is edited.
#   models/x500_sniff/          -> Tools/simulation/gz/models/x500_sniff/   (PX4_GZ_MODELS)
#   worlds/x500_sniff_test.sdf  -> Tools/simulation/gz/worlds/              (PX4_GZ_WORLDS)
#   airframes/4099_gz_x500_sniff -> build/px4_sitl_default/etc/init.d-posix/airframes/   (build output:
#                                  rcS finds the airframe by name there; ROMFS and its CMakeLists stay untouched)
# Writes ~/nmpc_sim/px4/installed_files.sha256 (the list for STOP S1). Re-run after every regeneration.
#   app/x500/install_drone_model.sh [gen_dir]
set -euo pipefail
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
GEN=${1:-$HERE/gen}
# shellcheck source=docker/pins.env
source "$HERE/docker/pins.env"
P=$PX4_HOST_DIR/PX4-Autopilot
[ "$(git -C "$P" rev-parse HEAD)" = "$PX4_COMMIT" ] || { echo "PX4 clone is not at $PX4_TAG"; exit 1; }
AF_DIR=$P/build/px4_sitl_default/etc/init.d-posix/airframes
[ -d "$AF_DIR" ] || { echo "no SITL build ($AF_DIR); run run_px4.sh build first"; exit 1; }
for m in "$GEN"/models/*/; do
  name=$(basename "$m")
  rm -rf "$P/Tools/simulation/gz/models/$name"
  cp -r "$m" "$P/Tools/simulation/gz/models/$name"
done
cp "$GEN"/worlds/*.sdf "$P/Tools/simulation/gz/worlds/"
cp "$GEN"/airframes/* "$AF_DIR/"
LIST=$PX4_HOST_DIR/installed_files.sha256
{
  for m in "$GEN"/models/*/; do find "$P/Tools/simulation/gz/models/$(basename "$m")" -type f; done
  for w in "$GEN"/worlds/*.sdf; do echo "$P/Tools/simulation/gz/worlds/$(basename "$w")"; done
  for a in "$GEN"/airframes/*; do echo "$AF_DIR/$(basename "$a")"; done
} | sort | xargs sha256sum | sed "s#$P/##" > "$LIST"
cat "$LIST"
echo "PX4 source tree: $(git -C "$P" status --porcelain | wc -l) changed/untracked entries (top level);" \
     "gz models submodule: $(git -C "$P/Tools/simulation/gz" status --porcelain | tr '\n' ' ')"
