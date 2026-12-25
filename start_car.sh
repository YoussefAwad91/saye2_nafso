#!/usr/bin/env bash
# Start the car on the Raspberry Pi, or the same programs on the simulated car.
#   ./start_car.sh task:=1                            the real car
#   ./start_car.sh camera:=false                      only look at the ESP32's readings; the wheels stay off
#   ./start_car.sh tests:=true                        the page with small tests: http://PI-ADDRESS:8080
#   ./start_car.sh tests:=true task:=2                the same page with the settings of Task 2 (pi/task2.yaml)
#   ./start_car.sh task:=2 distance:=false            Task 2 without the distance sensor: changes lane by distance driven
#   ./start_car.sh tests:=true port:=none             the same page with the camera only
#   ./start_car.sh task:=1 fake_esp:=true             the laptop: simulated car behind a fake ESP32
# The ESP32 is found on USB, else on the Pi's pins (/dev/ttyAMA4). The real car also loads pi/car.yaml.
#   other switches: port:=/dev/... extra_params:=FILE (in place of pi/car.yaml) build:=true (build:=only builds and stops) distance:=false
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export PATH=/usr/bin:$PATH      # the system Python, not one from PlatformIO or conda
WS=${AUTONOMOUS_WS:-$HOME/ros2_carlink}
fake=false; port=; build=false; extra="$ROOT/pi/car.yaml"; pass=()
for arg in "$@"; do
  case "$arg" in
    port:=*) port=${arg#port:=} ;;
    build:=*) build=${arg#build:=} ;;
    fake_esp:=*) fake=${arg#fake_esp:=}; pass+=("$arg") ;;
    extra_params:=*) extra=; pass+=("$arg") ;;
    *:=*) pass+=("$arg") ;;
    *) echo "Not a switch: $arg (they look like name:=value)" >&2; exit 2 ;;
  esac
done

source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
python3 -c 'import serial' 2>/dev/null || { echo 'Missing python3-serial: run pi/setup.sh' >&2; exit 1; }
mkdir -p "$WS"
[[ -e "$WS/src" ]] || ln -s "$ROOT/src" "$WS/src"
[[ "$(readlink -f "$WS/src")" == "$ROOT/src" ]] || { echo "Workspace $WS belongs to other source; set AUTONOMOUS_WS." >&2; exit 1; }
if [[ "$build" != false || "$(head -n1 "$WS/install/hardware/lib/hardware/esp_link_node" 2>/dev/null)" != "#!/usr/bin/python3" || ( "$fake" == true && ! -d "$WS/install/gazebo" ) ]]; then
  skip=(--packages-skip gazebo)      # only the simulated car needs it
  [[ "$fake" != true ]] || skip=()
  (cd "$WS" && colcon build --symlink-install "${skip[@]}")
fi
[[ "$build" != only ]] || exit 0

if [[ -z "$port" && "$fake" == true ]]; then port=/tmp/fake_esp_$$; fi
if [[ -z "$port" ]]; then
  shopt -s nullglob
  found=(/dev/serial/by-id/*)
  if [[ ${#found[@]} == 0 && -e /dev/ttyAMA4 ]]; then
    found=(/dev/ttyAMA4)
    echo "No USB serial device: using the ESP32 on the Pi's UART pins"
  fi
  if [[ ${#found[@]} != 1 ]]; then
    echo "Found ${#found[@]} USB serial devices, expected the ESP32 alone. Plug it in, turn on the UART pins (pi/README.md), or name it with port:=" >&2
    printf '  %s\n' "${found[@]}" >&2; exit 1
  fi
  port=${found[0]}
fi
if [[ "$fake" != true ]]; then
  [[ "$port" == none || ( -r "$port" && -w "$port" ) ]] || { echo "No permission for $port. Run: sudo usermod -aG dialout $USER, then log in again." >&2; exit 1; }
  for pid in $(pgrep -f 'lib/hardware/esp_link_node'); do
    if [[ -n "$(find "/proc/$pid/fd" -lname "$(readlink -f "$port")" 2>/dev/null)" ]]; then
      echo 'The car programs are already running. Stop them first with Ctrl+C in their window.' >&2; exit 1
    fi
  done
  if [[ -n "$extra" ]]; then
    echo "Settings of the real floor: $extra"
    pass+=("extra_params:=$extra")
  fi
  mkdir -p "$ROOT/pi/measured"
  measured=$(find "$ROOT/pi/measured" -name '*.yaml' | sort | paste -sd,)
  if [[ " ${pass[*]} " == *" task:=2 "* ]]; then
    measured="${measured:+$measured,}$ROOT/pi/task2.yaml"
  fi
  pass+=("camera_file:=$ROOT/pi/measured/camera.yaml")
  if [[ -n "$measured" ]]; then
    echo "On top of it: $measured"
    pass+=("measured:=$measured")
  fi
fi

source "$WS/install/setup.bash"
echo "ESP32: $port   $([[ "$fake" == true ]] && echo '(simulated)')   Ctrl+C stops the car"
exec ros2 launch bringup car.launch.py port:="$port" "${pass[@]}"
