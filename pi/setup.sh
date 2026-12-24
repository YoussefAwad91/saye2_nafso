#!/usr/bin/env bash
# Once per Pi: installs what our programs need and builds them. Gazebo stays on the laptop.
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  . /etc/os-release
  echo "ROS 2 Jazzy is not on this Pi ($PRETTY_NAME)." >&2
  echo 'On Ubuntu 24.04 install ros-jazzy-ros-base: https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html' >&2
  echo 'On any other system stop here and tell Ahmed: Jazzy has no ready packages for it.' >&2
  exit 1
fi
sudo apt-get update
sudo apt-get install -y python3-colcon-common-extensions build-essential python3-serial python3-opencv \
  python3-numpy python3-yaml ros-jazzy-cv-bridge ros-jazzy-tf2-ros ros-jazzy-xacro ros-jazzy-robot-state-publisher
[[ -d ~/camera_ws/install ]] || sudo apt-get install -y ros-jazzy-camera-ros      # unless built from source: pi/CAMERA.md
sudo usermod -aG dialout "$USER"      # the right to use the ESP32's cable
"$ROOT/start_car.sh" build:=only
echo 'Built. Log out and in once, then: python3 pi/take_picture.py'
