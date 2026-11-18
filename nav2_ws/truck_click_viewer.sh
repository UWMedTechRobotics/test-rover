#!/usr/bin/env bash
# Gazebo window with the "Truck navigation" click-to-navigate panel, for a running
# truck_nav_run.sh. Builds the GUI plugin (nav2_ws/truck_click_goal) first, then opens the window
# on the Intel GPU (the NVIDIA GUI crashes on this laptop; the server keeps NVIDIA for the LiDAR).
# Needs gz-gui8 / gz-rendering8 / gz-transport13 dev files (ros-jazzy-gz-*-vendor), Qt5
# (qtdeclarative5-dev), cmake and g++.
# TRUCK_GUI_GPU=NVIDIA runs the window on the NVIDIA GPU instead (smoother; it ran without
# crashing on 2026-11-18, but the boat's GUI used to crash on NVIDIA, so Intel stays the default).
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/truck_env.sh"
plugin="$TRUCK_NAV_WS/truck_click_goal"
mkdir -p "$plugin/build"
cmake -S "$plugin" -B "$plugin/build" -DCMAKE_BUILD_TYPE=Release > "$plugin/build/build.log" 2>&1 \
  && cmake --build "$plugin/build" -j2 >> "$plugin/build/build.log" 2>&1 \
  || { tail -20 "$plugin/build/build.log"; echo "Plugin build failed; full log: $plugin/build/build.log"; exit 1; }
export GZ_GUI_PLUGIN_PATH="$plugin/build:${GZ_GUI_PLUGIN_PATH:-}"
exec env -u LIBGL_ALWAYS_SOFTWARE GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME="${TRUCK_GUI_GPU:-Intel}" \
  gz sim -g --gui-config "$plugin/gui.config" "$@"
