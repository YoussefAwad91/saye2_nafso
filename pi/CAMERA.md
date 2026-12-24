# If the camera gives no picture

Camera Module 2, Raspberry Pi 5, Ubuntu 24.04, ROS 2 Jazzy. `setup.sh` already did the installing in step 1.

Nothing here was run on a Pi. The commands come from the sources linked at each step.
Do the steps in order and stop at the first one that gives pictures.

## Step 0. Does Ubuntu see the camera? (1 minute)

```
sudo dmesg | grep -i imx
```
Good: a line like `Using sensor imx219 ... for capture`.
If the line says `imx355`, it is the newer Camera Module 2 (made from November 2026). Tell Ahmed: nobody here has checked that one on Ubuntu.

Nothing printed: switch the Pi off, reseat the cable, and check `/boot/firmware/config.txt` has `camera_auto_detect=1`. If it still prints nothing, set `camera_auto_detect=0`, add `dtoverlay=imx219` under `[all]` (`dtoverlay=imx219,cam0` for the other port), and reboot. Until this step works, no later step can work.

Source: https://github.com/slgrobotics/robots_bringup/blob/main/Docs/Sensors/Camera.md

## Step 1. The ready-made ROS package (about 5 minutes)

```
sudo apt update
sudo apt install ros-jazzy-camera-ros
source /opt/ros/jazzy/setup.bash
```

Start it with the settings our lane detector needs:

```
ros2 run camera_ros camera_node --ros-args -p width:=640 -p height:=480 -p sensor_mode:="1640:1232" -p format:=RGB888 -p frame_id:=camera_link -p FrameDurationLimits:="[33333,33333]"
```

- `sensor_mode:="1640:1232"` is the setting that matters most. Without it a 640x480 picture uses only the middle of the sensor: about 26 degrees wide instead of 62.2.
- It publishes `/camera/image_raw`, the topic the lane detector already reads. Do not start our own `camera_node` at the same time.
- `RGB888` arrives in ROS as `bgr8`.

Permission error (`Could not open any dmaHeap device`), or it works only with `sudo`:

```
echo 'SUBSYSTEM=="dma_heap", GROUP="video", MODE="0660"' | sudo tee /etc/udev/rules.d/99-dma-heap.rules
sudo usermod -aG video $USER
sudo reboot
```

Why it should work: the arm64 package exists (camera_ros 0.8.1, libcamera 0.8.0), and that libcamera has the Pi 5 part and the Camera Module 2 tuning file.
Why it might not: the page in Step 0 says the ready-made package did not work for its author (Ubuntu 26.04), who used other camera packages on 24.04.

Sources: https://github.com/christianrauch/camera_ros (settings, topic, sensor mode) · https://github.com/christianrauch/camera_ros/issues/72 (list of sensor modes) · https://github.com/libcamera-org/libcamera/blob/v0.8.0/src/ipa/rpi/pisp/data/meson.build (tuning files) · https://community.hailo.ai/t/could-not-open-any-dmaheap-device/13179 (permission)

## Step 2. Build Raspberry Pi's libcamera (only if Step 1 lists no camera but Step 0 was good)

Allow up to an hour (a guess, not measured). Remove the ready-made ones first: two libcameras on one Pi cause time-outs.

```
sudo apt remove ros-jazzy-camera-ros ros-jazzy-libcamera
sudo apt install -y git python3-colcon-meson python3-ply python3-jinja2 python3-yaml meson ninja-build pkg-config libyaml-dev libssl-dev openssl libudev-dev libevent-dev
mkdir -p ~/camera_ws/src && cd ~/camera_ws/src
git clone --branch v0.8.0+rpt20261104 https://github.com/raspberrypi/libcamera.git
git clone --branch 0.8.1 https://github.com/christianrauch/camera_ros.git
source /opt/ros/jazzy/setup.bash && cd ~/camera_ws
rosdep install -y --from-paths src --ignore-src --rosdistro jazzy --skip-keys=libcamera
colcon build --event-handlers=console_direct+
source ~/camera_ws/install/setup.bash
cam -l
```
Good: `cam -l` lists `imx219`. Then run the same `ros2 run camera_ros ...` command as in Step 1. Every new terminal needs the `source ~/camera_ws/install/setup.bash` line.

If the Pi runs out of memory while building, use `colcon build --executor sequential --parallel-workers 1`.

Sources: https://github.com/christianrauch/camera_ros (build steps) · https://github.com/christianrauch/camera_ros/issues/149 (same recipe worked on a Pi 5, Ubuntu 24.04, Jazzy, with a Camera Module 3) · https://github.com/raspberrypi/libcamera (needed packages)

## Step 3. If time runs out: a USB webcam

```
ros2 run hardware camera_node --ros-args -p source:=v4l2 -p device:=0
```
Same topic. Its view is not 62.2 degrees, so measure it (check 3 below) and set the detector's `camera_hfov_rad`.

## Check that it worked (any step)

1. The start-up log lists the camera: `>> cameras: 0: imx219 (...)`.
2. In a second terminal:
```
ros2 topic hz /camera/image_raw
ros2 topic echo --once --no-arr /camera/image_raw
ros2 topic delay /camera/image_raw
```
Good: about 30 per second; 640 x 480, `bgr8`, `camera_link`; a small steady delay.
3. **Full view:** hold the camera square to a wall, lens exactly 1.00 m away. The picture must show about **1.2 m** of wall from left to right. If it shows about 0.5 m, the cropped mode is on: check `sensor_mode`.
4. `ros2 topic hz` on the lane topic while the camera looks at the lane: it should keep up with the camera.

## Not tested, needs the Pi

All of it on real hardware: whether Step 1 finds the camera, the real picture rate, the real view width, the delay, the permissions, the newer IMX355 sensor on Ubuntu, and how fast the lane detector runs on the Pi 5.
