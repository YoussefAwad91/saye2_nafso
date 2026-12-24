#!/usr/bin/env bash
# Start the car on the Raspberry Pi, or the same programs on the simulated car.
#   ./start_car.sh task:=1 wheels_only:=true          the real car
#   ./start_car.sh camera:=false                      only look at the ESP32's readings; the wheels stay off
#   ./start_car.sh straight:=1.0 wheels_only:=true    one metre straight, without the camera
#   ./start_car.sh task:=1 fake_esp:=true             the laptop: simulated car behind a fake ESP32
#   other switches: port:=/dev/... build:=true
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS=${AUTONOMOUS_WS:-$HOME/ros2_carlink}
fake=false; port=; build=false; pass=()
for arg in "$@"; do
  case "$arg" in
    port:=*) port=${arg#port:=} ;;
    build:=*) build=${arg#build:=} ;;
    fake_esp:=*) fake=${arg#fake_esp:=}; pass+=("$arg") ;;
    *:=*) pass+=("$arg") ;;
    *) echo "Not a switch: $arg (they look like name:=value)" >&2; exit 2 ;;
  esac
done

if [[ -z "$port" && "$fake" == true ]]; then port=/tmp/fake_esp_$$; fi
if [[ -z "$port" ]]; then
  shopt -s nullglob
  found=(/dev/serial/by-id/*)
  if [[ ${#found[@]} != 1 ]]; then
    echo "Found ${#found[@]} USB serial devices, expected the ESP32 alone. Plug it in, or name it with port:=" >&2
    printf '  %s\n' "${found[@]}" >&2; exit 1
  fi
  port=${found[0]}
fi
if [[ "$fake" != true ]]; then
  [[ -r "$port" && -w "$port" ]] || { echo "No permission for $port. Run: sudo usermod -aG dialout $USER, then log in again." >&2; exit 1; }
  for pid in $(pgrep -f 'lib/hardware/esp_link_node'); do
    if [[ -n "$(find "/proc/$pid/fd" -lname "$(readlink -f "$port")" 2>/dev/null)" ]]; then
      echo 'The car programs are already running. Stop them first with Ctrl+C in their window.' >&2; exit 1
    fi
  done
fi

source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
python3 -c 'import serial' 2>/dev/null || { echo 'Missing python3-serial: sudo apt install python3-serial' >&2; exit 1; }
mkdir -p "$WS"
[[ -e "$WS/src" ]] || ln -s "$ROOT/src" "$WS/src"
[[ "$(readlink -f "$WS/src")" == "$ROOT/src" ]] || { echo "Workspace $WS belongs to other source; set AUTONOMOUS_WS." >&2; exit 1; }
if [[ "$build" == true || ! -f "$WS/install/setup.bash" ]]; then
  (cd "$WS" && colcon build --symlink-install)
fi
source "$WS/install/setup.bash"
echo "ESP32: $port   $([[ "$fake" == true ]] && echo '(simulated)')   Ctrl+C stops the car"
exec ros2 launch bringup car.launch.py port:="$port" "${pass[@]}"
