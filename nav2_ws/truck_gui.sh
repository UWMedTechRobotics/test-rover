#!/usr/bin/env bash
# Gazebo window for the running truck server (truck_run.sh). Starts no physics of its own.
# Intel GPU only for the GUI, as for the boat: the NVIDIA GUI crashes on this laptop, while the
# server keeps NVIDIA for the GPU LiDAR. Extra arguments go to gz, e.g. --render-engine ogre.
# TRUCK_GUI_GPU=NVIDIA runs the window on the NVIDIA GPU instead (smoother; it ran without
# crashing on 2026-11-18, but the boat's GUI used to crash on NVIDIA, so Intel stays the default).
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/truck_env.sh"
exec env -u LIBGL_ALWAYS_SOFTWARE GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME="${TRUCK_GUI_GPU:-Intel}" \
  gz sim -g --gui-config "$TRUCK_NAV_WS/src/truck_sim/config/gui.config" "$@"
