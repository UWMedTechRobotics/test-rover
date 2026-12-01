#!/usr/bin/env bash
# One-time setup of an Orange Pi 5 Plus (Ubuntu 24.04 arm64) for the real truck. Run it ON the Pi:
#   bash nav2_ws/setup_orangepi.sh
# Installs ROS 2 Jazzy, Nav2, the sensor drivers and Python wheels, then builds truck_sim + truck_hw.
# Safe to run again. Does not move the truck, write to a DAC, or change overlays / network settings.
set -eo pipefail
ws=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source /etc/os-release
[ "$(uname -m)" = aarch64 ] || { echo "Run this on the Orange Pi (aarch64), not $(uname -m)."; exit 1; }
[ "$VERSION_CODENAME" = noble ] || { echo "Needs Ubuntu 24.04 (noble) for ROS 2 Jazzy; this is $PRETTY_NAME."; exit 1; }

echo "== ROS 2 Jazzy apt source"
sudo apt-get update
sudo apt-get install -y software-properties-common curl git python3-pip
sudo add-apt-repository -y universe
if ! apt-cache show ros-jazzy-ros-base >/dev/null 2>&1; then
  version=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F '"tag_name"' | cut -d'"' -f4)
  curl -fL -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${version}/ros2-apt-source_${version}.noble_all.deb"
  sudo apt-get install -y /tmp/ros2-apt-source.deb
  sudo apt-get update
fi

echo "== Packages"
sudo apt-get install -y ros-jazzy-ros-base ros-jazzy-rmw-fastrtps-cpp ros-jazzy-navigation2 \
  ros-jazzy-robot-localization ros-jazzy-robot-state-publisher ros-jazzy-xacro ros-jazzy-bno055 \
  ros-jazzy-sensor-msgs-py ros-jazzy-tf2-ros-py ros-jazzy-pcl-conversions libpcl-dev libyaml-cpp-dev \
  libboost-dev build-essential cmake python3-colcon-common-extensions python3-pytest python3-numpy python3-yaml \
  python3-smbus python3-smbus2 python3-serial i2c-tools linuxptp

echo "== Python wheels (arm64; never copy .deps from the laptop)"
python3 -m pip install --upgrade --target "$ws/.deps/truck_python" --no-deps small_gicp==1.0.1 "gpiod>=2.1,<3"

echo "== Permissions for I2C, UART and GPIO (log out and in afterwards)"
for group in i2c dialout gpio; do
  if getent group "$group" >/dev/null; then sudo usermod -aG "$group" "$USER"; fi
done

echo "== Seyond driver"
seyond="${SEYOND_WS:-$HOME/seyond_ros_driver}"
if [ ! -d "$seyond" ]; then
  git clone https://github.com/Seyond-Inc/seyond_ros_driver "$seyond"
  git -C "$seyond" submodule update --init --recursive
fi
source /opt/ros/jazzy/setup.bash
[ -f "$seyond/install/setup.bash" ] || (cd "$seyond" && ./build.bash)

echo "== truck_sim + truck_hw"
source "$ws/truck_env.sh"
(cd "$ws" && colcon build --base-paths src --symlink-install --packages-select truck_sim truck_hw)
source "$ws/truck_env.sh"
for package in truck_hw truck_sim; do (cd "$ws/src/$package" && python3 -m pytest -q test | tail -1); done
echo
echo "Done. Next: nav2_ws/README_real_truck.md, section 3 (interfaces) and 5 (mock run):"
echo "  source $seyond/install/setup.bash && source $ws/truck_env.sh"
echo "  ros2 launch truck_hw real.launch.py backend:=mock"
