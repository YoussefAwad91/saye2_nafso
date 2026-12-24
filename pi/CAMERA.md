# The camera

Camera Module 2 (imx219) on our Raspberry Pi 5 with Ubuntu 24.04. Our `camera_node` reads it through `rpicam-vid`, Raspberry Pi's own program. ROS's `camera_ros` package can't see this camera on Ubuntu, so we don't use it.

Measured on our Pi, 24 Dec: 30 pictures a second, each 28 ms old when our program gets it.

## No picture?

```bash
rpicam-hello --list-cameras
```

- **It lists `imx219`:** the camera is fine. Close any other program that uses it, such as `camera_stream.py`.
- **`No cameras available`:** switch the Pi off, reseat both ends of the cable, and check that `/boot/firmware/config.txt` has `camera_auto_detect=1`.
- **Command not found:** it is the package `rpicam-apps-rpi`, from the `manajev/pi5-camera` PPA. Our Pi already has it.

## The whole view

`--mode 1640:1232` matters. Without it the picture shows only the middle of the view, 26 degrees wide instead of 62. Check: with the lens 1.00 m from a wall, the picture shows about 1.2 m of it from side to side.
