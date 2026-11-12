#!/usr/bin/env bash
# Gazebo window for the running truck server (truck_run.sh). Starts no physics of its own.
# Intel GPU only for the GUI, as for the boat: the NVIDIA GUI crashes on this laptop, while the
# server keeps NVIDIA for the GPU LiDAR. Extra arguments go to gz, e.g. --render-engine ogre.
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/truck_env.sh"
exec env -u LIBGL_ALWAYS_SOFTWARE GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=Intel \
  gz sim -g --gui-config "$TRUCK_NAV_WS/src/truck_sim/config/gui.config" "$@"
