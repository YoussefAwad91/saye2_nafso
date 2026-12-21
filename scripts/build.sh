#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash
cd "$ROOT"
colcon build --symlink-install
