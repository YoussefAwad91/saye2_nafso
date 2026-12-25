# Start here on the Raspberry Pi

How to install, test and drive the real car. It drives on the camera, the wheel encoders and, in Task 2, the distance sensor. The IMU is not used. Gazebo stays on the laptop; the driving code is the same in both places.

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

## 3. Open the car in VS Code

On your computer, connect VS Code to the Pi with Remote-SSH and open this folder. Everything below starts from **Terminal > Run Task**. Ctrl+C in the task's terminal stops the car.

The ESP32 connects over the pins or over USB. Use one, never both:

- **Pins:** Pi pin 32 (TX) to ESP32 RX2 (GPIO 16), Pi pin 33 (RX) to ESP32 D4 (GPIO 4), Pi pin 34 (GND) to ESP32 GND. Our Pi's pin 10 is stuck at 0 V, so don't use pins 8 and 10. `/boot/firmware/config.txt` needs `dtoverlay=uart4-pi5`, then a reboot. The port is `/dev/ttyAMA4`.
- **USB cable:** nothing to set, `start_car.sh` finds it. The two "Tune wheels" tasks use the pins; over USB type `python3 pi/tune_wheels.py air /dev/serial/by-id/*` instead.

Press STOP on the phone first: only one of the phone and the Pi can drive at a time.

## 4. Test the car step by step

Go to the next step only when the one before it works.

1. **Wheels in the air.** Hold the car up and run *Tune wheels in the air*. It turns both wheels and tells you how each one does. Then put the car on the floor with 1.2 m free in front and half a metre behind, and run *Tune wheels on the floor*. The results are kept in `pi/measured/wheels.yaml` and used from the next start.
2. **Drive by hand.** Run *Start test page*. VS Code passes the page on to your computer: open `http://localhost:8080`. Hold a button to drive, let go to stop. The space bar is STOP. Forward must be forward, and left must be left.
3. **Distance.** Drive 50 cm and measure it with a tape. Within 3 cm is good. The car counts its wheels: 80 mm across, 454 counts for one turn, which is 25.1 cm.
4. **Turns.** Try 90 degrees on the spot, both ways, then the others.
5. **Calibrate the camera.** The lens is 15 cm above the floor and looks 20 to 30 degrees down. The tapes are 40 cm apart. Put the car straight, in the middle of the lane, with both tapes in the picture, and press *Calibrate the camera*. **Do this again each time the body has been off:** the camera never comes back at exactly the same tilt.
6. **Correct yourself.** Put the car a little crooked, a few cm off the middle, with both tapes still in the picture. It should drive back to the middle.
7. **Follow the lane.** Two metres, then more.
8. **Task 1.** Stop the test page and run *Follow the lane*. This ignores the distance sensor, so **the car will not stop for anything in front of it.**

## 5. Task 2, as it drove on 24 December

The car starts in the **right** lane, the free lane is on its **left**, and it drives at 45 cm/s. When the distance sensor sees a box 1.5 m ahead, it changes to the other lane. The camera only follows the tape.

1. Put the car straight in the middle of the right lane, with its wheels 15 cm past the start line and nothing in front of the sensor.
2. Start the programs with the settings of Task 2:

   ```bash
   ./start_car.sh tests:=true task:=2
   ```

3. In a second terminal, let it drive 10 m. Ctrl+C stops the car:

   ```bash
   python3 pi/test.py two_lanes_test 1000
   ```

It passed both boxes in 4 of 5 drives with these settings, on the granite floor. In the other one it misread the tape after the first box and left the lane.

The settings are in `car.yaml` and, for Task 2 only, `task2.yaml`. The camera's own numbers are not in Git, because they change whenever the body comes off. For those drives `pi/measured/camera.yaml` was:

```yaml
lane_detector_node:
  ros__parameters:
    camera_pitch_rad: 0.43
    roi_top_fraction: 0.160
lane_controller_node:
  ros__parameters:
    camera_lookahead_m: 0.54
```

`./start_car.sh task:=2` without the test page is the full mission program. It has **not** been driven on the real car, and its rules for the boxes are older.

To look at the camera without the wheels, run *Start test page, camera only*. No picture? Follow [CAMERA.md](CAMERA.md).

The page's buttons also work from a second terminal, for example `python3 pi/test.py follow 200`. Every test is saved in `~/car_tests`: send us that file when something looks wrong.

## How we share the code

- Ahmed prepares and tests on the laptop, then pushes to `pi`. Before each session: `git pull`.
- On the Pi, change **only `pi/car.yaml` and `pi/task2.yaml`**. Then a pull never clashes. Commit and push it when a number changes.
- Something else needs changing? Send it to Ahmed, so it is tried in the simulation first.
- After a pull that changes code: `./start_car.sh build:=true ...`
