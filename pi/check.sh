#!/usr/bin/env bash
# What is on this Pi? Changes nothing and never moves the car. Run it first and send the output.
say() { printf '%-16s %s\n' "$1" "$2"; }
have() { command -v "$1" >/dev/null 2>&1; }
module() { python3 -c "import $1" 2>/dev/null && echo yes || echo MISSING; }

say Board "$(tr -d '\0' 2>/dev/null < /proc/device-tree/model || echo 'not a Raspberry Pi')"
say System "$(. /etc/os-release; echo "$PRETTY_NAME"), $(uname -m)"
say Memory "$(free -h | awk '/^Mem/{print $7 " free of " $2}'), disk $(df -h ~ | awk 'NR==2{print $4 " free"}')"
say ROS "$(ls /opt/ros 2>/dev/null | tr '\n' ' ' | grep . || echo MISSING)"
say colcon "$(have colcon && echo yes || echo MISSING)"
say 'ROS camera' "$([[ -d /opt/ros/jazzy/share/camera_ros ]] && echo yes || echo 'MISSING: pi/setup.sh installs it')"
for m in serial cv2 numpy yaml; do say "python $m" "$(module $m)"; done
say 'USB serial' "$(ls /dev/serial/by-id/ 2>/dev/null | tr '\n' ' ' | grep . || echo 'none (fine if the ESP32 is on the pins)')"
say 'Pin UART' "$(ls /dev/ttyAMA0 2>/dev/null || echo 'off: add dtoverlay=uart0-pi5 to /boot/firmware/config.txt')"
say 'Console on' "$(tr ' ' '\n' < /proc/cmdline | grep ^console= | tr '\n' ' ')"
say 'Serial access' "$(id -nG | grep -qw dialout && echo yes || echo "NO: sudo usermod -aG dialout $USER, then log in again")"
have vcgencmd && say Power "$(vcgencmd get_throttled) (0x0 is good), $(vcgencmd measure_temp)"
say Camera "$(journalctl -k -b --no-pager 2>/dev/null | grep -oi 'imx[0-9]*' | sort -u | tr '\n' ' ' | grep . || echo 'not seen. Try: sudo dmesg | grep -i imx')"
