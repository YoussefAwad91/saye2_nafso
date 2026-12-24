# Start here on the Raspberry Pi

For Youssef. First goal: **Task 1 with the camera and the wheel encoders only.** The IMU and the boxes come later. Gazebo stays on the laptop; the driving code is the same in both places.

## 1. Get the code

```bash
git clone -b pi git@github.com:YoussefAwad91/autonomous_project.git
cd autonomous_project
./pi/check.sh
```

`check.sh` only looks; it changes nothing. **Send Ahmed its output** before going on: it shows which system and camera tools the Pi has.

## 2. Install and build, once

```bash
./pi/setup.sh
```

It builds the driving programs without Gazebo. Log out and in once afterwards, so the Pi may use the ESP32's cable.

## 3. Take a picture

Put the car in the middle of the lane, then:

```bash
rpicam-still -n --mode 1640:1232 --width 640 --height 480 -o lane.jpg
```

Copy it to your computer (`scp`) and send it to us. Both tapes should be visible and sharp.

**Camera position to start with: lens 8.9 cm above the floor, tilted 20 degrees down from level.** The CAD has 27.5 degrees, and with that the real camera can't see the other lane. It works in simulation; it hasn't been tried on the real holder, so don't glue it.

To see live what the lane detector sees, with the wheels off, run this and open `http://PI-ADDRESS:8080`:

```bash
source ~/ros2_carlink/install/setup.bash
python3 pi/lane_view.py
```

**No picture?** Follow [CAMERA.md](CAMERA.md). Steps 4 and 5 don't need the camera.

## 4. Check the wheels

Wheels off the ground. The ESP32 talks UART at 115200, over either connection. Use one, never both:

- **Pins:** Pi pin 32 (TX) to ESP32 RX2 (GPIO 16), Pi pin 33 (RX) to ESP32 D4 (GPIO 4), Pi pin 34 (GND) to ESP32 GND. Our Pi's pin 10 is stuck at 0 V, so don't use pins 8 and 10. `/boot/firmware/config.txt` needs `dtoverlay=uart4-pi5`, then a reboot. The port is `/dev/ttyAMA4`: use it in the command below. `start_car.sh` finds it by itself.
- **USB cable:** nothing to set. The commands below find it.

```bash
python3 firmware/tools/pi_link.py /dev/serial/by-id/*
```

Turn each wheel forward by hand: its own count must go up. Ctrl+C ends it. Press STOP on the phone first, because only one of the phone and the Pi can drive at a time.

There is no speed to tune. The Pi works out the power from the motor's 1067 RPM and the 85 mm wheels, then corrects it from the encoders while driving.

## 5. Drive one metre straight, without the camera

Someone holds the phone, ready to press STOP.

```bash
./start_car.sh straight:=1.0
```

It counts the wheel encoders, not time: one turn is 454 counts and 26.7 cm, so one metre is about 1700 counts. Measure the real distance and compare it with what the program says. Within 5 cm is good.

The car steers back to its line on the way.

**The motors hum but the car doesn't move?** They need a stronger first push. Add this to `pi/car.yaml` and try 15:

```yaml
esp_link_node:
  ros__parameters:
    start_power: 15.0
```

## 6. Task 1

```bash
./start_car.sh task:=1 distance:=false
```

`distance:=false` ignores the distance sensor, so **the car will not stop for anything in front of it.** Ctrl+C stops the car.

Go to the next step only when the one before it works.

## How we share the code

- Ahmed prepares and tests on the laptop, then pushes to `pi`. Before each session: `git pull`.
- Youssef edits **only `pi/car.yaml`**. Then a pull never clashes. Commit and push it when a number changes.
- Something else needs changing? Send it to Ahmed, so it is tried in the simulation first.
- After a pull that changes code: `./start_car.sh build:=true ...`
