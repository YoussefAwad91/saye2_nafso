#!/usr/bin/env bash
# ROS 2 Jazzy + Gazebo Harmonic; run in Linux/WSL, from any directory.
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WINDOW=false
if [[ $# == 0 && -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]] && python3 -c 'import PyQt5.QtWidgets, matplotlib' 2>/dev/null; then
  WINDOW=true
elif [[ $# == 0 ]]; then
  printf 'Task 1: single lane\nTask 2: obstacle avoidance\n'
  read -rp 'Choose task [1/2]: ' task
  set -- "task:=$task"
fi
headless=false
camera=true
rviz=true
for arg in "$@"; do
  case "$arg" in
    task:=1|task:=2) ;;
    task:=*) echo 'Task must be 1 or 2' >&2; exit 2;;
    headless:=*) headless=${arg#headless:=} ;;
    camera:=*) camera=${arg#camera:=} ;;
    rviz:=*) rviz=${arg#rviz:=} ;;
  esac
done
ROS_DISTRO=${ROS_DISTRO:-jazzy}
[[ -f /opt/ros/$ROS_DISTRO/setup.bash ]] || { echo "Install ROS 2 $ROS_DISTRO first (see README)." >&2; exit 1; }
source "/opt/ros/$ROS_DISTRO/setup.bash"
command -v colcon >/dev/null || { echo 'Install python3-colcon-common-extensions.' >&2; exit 1; }
for package in ros_gz_sim ros_gz_bridge xacro cv_bridge; do
  ros2 pkg prefix "$package" >/dev/null || { echo "Missing ROS package: $package; see README dependency command." >&2; exit 1; }
done
if [[ "$headless" != true ]]; then
  for viewer in "camera:$camera:rqt_image_view" "rviz:$rviz:rviz2"; do
    IFS=: read -r option enabled package <<< "$viewer"
    if [[ "$enabled" == true ]]; then
      ros2 pkg prefix "$package" >/dev/null || { echo "Missing $package; install it or use $option:=false." >&2; exit 1; }
    fi
  done
fi
# Build on the Linux filesystem when the repository lives on a Windows mount.
DEFAULT_WS="$HOME/.cache/autonomous_project_ws"
if [[ "$(readlink -f "$HOME/ros2_ws/src")" == "$ROOT/src" ]]; then DEFAULT_WS="$HOME/ros2_ws"; fi
WS=${AUTONOMOUS_WS:-$DEFAULT_WS}
mkdir -p "$WS"
if [[ -e "$WS/src" && "$(readlink -f "$WS/src")" != "$ROOT/src" ]]; then
  echo "Workspace $WS belongs to different source; set AUTONOMOUS_WS." >&2; exit 1
fi
[[ -e "$WS/src" ]] || ln -s "$ROOT/src" "$WS/src"
cd "$WS"
# Incremental colcon build also notices edits; avoid a stale-install heuristic.
colcon build --symlink-install --event-handlers console_cohesion+
source install/setup.bash
if [[ "$WINDOW" == true ]]; then exec python3 "$ROOT/scripts/simulation_window.py"; fi
exec ros2 launch gazebo sim.launch.py "$@"
