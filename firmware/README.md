# Saye2Nafso low level: guide for high-level work

The ESP32 runs the motors and reads the wheel encoders and distance sensor. Your code on the Raspberry Pi 5 sends it wheel commands and gets readings back over one USB cable. A phone can do the same over Wi-Fi for testing.

```
your ROS 2 nodes -> (hardware node, not written yet) -> tools/pi_link.py -> USB -> ESP32 -> motors
camera ---------> Raspberry Pi directly                 phone -> Wi-Fi -> ESP32 <- encoders, distance, IMU
```

## Read this first: what is missing

| Gap | What it means for you |
|---|---|
| **The IMU does not work yet** | `imu` is always `null`. The localization node on the `ahmed` branch publishes nothing until it gets gyro data, even with `position_from: wheels`, so the car will not move. |
| **Commands are power, not speed** | The ESP32 takes -100 to 100 % power per wheel. `diff_drive_controller_node` sends rad/s. A closed speed loop is needed in between; do not just scale one into the other. |
| **Our driving speed is very slow for these motors** | `cruise_speed_mps: 0.25` is 5.9 rad/s, or 56 RPM. The motors are rated 1067 RPM with no load, so that is about 5 %. They may not turn steadily, or at all, at so little power. Measure this early. |
| **The ROS `hardware` nodes are empty stubs** | Nothing connects ROS to the ESP32 yet. The table under "Connecting ROS" shows what to fill in. |
| **No obstacle braking and no battery reading** | The ESP32 drives into a wall if told to. Watch the LiPo alarm. |

## What works

| Part | State |
|---|---|
| Motors, encoders, distance sensor | Bench-tested by Hamza on 23 Dec 2026. Logs were not saved |
| Rover firmware and phone dashboard | Compiled for the ESP32 and tested with simulated motors. No recorded test on the car yet |
| Raspberry Pi link | Tested against the same simulation. Not yet run on the Pi |
| Camera (Module 2, IMX219) | Test script ready in `tools/camera.py`, not run yet |

## Drive it from your phone

1. Wheels off the ground for the first try. Switch the car on.
2. Join the Wi-Fi network **Saye2Nafso** (ask Hamza for the password). Stay connected when the phone says there is no internet.
3. Open **http://192.168.4.1** and tap **Enable drive**.
4. Hold a direction to move, let go to stop. Start at 20 %.

If the page does not load, turn mobile data off. One phone can connect at a time.

## Use it from the Raspberry Pi

```bash
sudo apt install python3-serial
ls /dev/serial/by-id/                                             # find the ESP32
python3 firmware/tools/pi_link.py /dev/serial/by-id/NAME          # watch the readings
python3 firmware/tools/pi_link.py /dev/serial/by-id/NAME --drive 20 20 2   # 20 % for 2 s, wheels up
```

In Python:

```python
from pi_link import RoverLink, RoverError

with RoverLink("/dev/serial/by-id/NAME") as rover:
    rover.enable()                    # clears an old fault and takes control
    while running:
        rover.drive(left, right)      # whole percent, -100 to 100, + is forward
        data = rover.latest()         # newest readings
        time.sleep(0.05)
```

`latest()` and `drive()` raise `RoverError` when data is older than 0.3 s, and `drive()` also when the car has stopped itself. Catch it, stop your behaviour, and call `enable()` again only on purpose.

### Rules the car enforces

- **Keep sending.** If no command arrives for 0.4 s the wheels stop and you must call `enable()` again. Send at 10 Hz or faster, even when the command has not changed.
- **One driver at a time.** The phone and the Pi can both read, but only one can drive. Either can stop the car.
- **Stopping is coasting.** There is no electric brake, so leave distance.
- **Reversing waits** until the wheel has stopped, at least 0.3 s.
- **A blocked wheel stops the car:** 0.4 s without turning at 40 % power or more, 1 s below that.
- Power ramps from 0 to 100 % in 0.125 s.

### Readings, every 0.1 s

| Field | Meaning |
|---|---|
| `counts` | [left, right] encoder counts, + is forward. **454 per wheel turn** |
| `rpm` | [left, right] wheel speed, averaged over 0.1 s |
| `pwm`, `target` | Power applied now, and power requested, in percent |
| `mm` | Front distance in millimetres, or `null` when there is no valid reading. Never treat `null` as clear |
| `imu` | `null` for now. Later [ax, ay, az in m/s², temperature in °C, gx, gy, gz in rad/s], in sensor axes |
| `fault` | Why the car stopped itself, or empty |
| `owner` | 0 nobody, 1 phone, 2 Pi |
| `bad` | Skipped encoder edges. Climbing fast means electrical noise |
| `ms`, `wheel_ms`, `range_ms`, `imu_ms` | ESP32 clock now and at each reading. Not the Pi's clock |

## Connecting ROS

One node should own the serial port and do all of this. Two programs cannot share it.

| ROS topic | Type | From or to the car |
|---|---|---|
| `wheel_commands` | `sensor_msgs/JointState` | Velocity in rad/s in. Needs the speed loop, then `drive()` |
| `joint_states` | `sensor_msgs/JointState` | Position = counts × 2π / 454. Velocity = rpm × 2π / 60 |
| `ultrasonic/range` | `sensor_msgs/Range` | `mm` / 1000. Send NaN for `null` |
| `imu/data` | `sensor_msgs/Imu` | Waiting for the IMU |
| `camera/image_raw` | `sensor_msgs/Image` | From the Pi camera, not the ESP32 |

- Data comes at **10 Hz**, while the simulation has 50 to 100 Hz. Check your filters and timeouts against that.
- Stamp messages with the Pi's time, less the reading's age (`ms` minus `wheel_ms` or `range_ms`).
- The distance sensor is a **VL53L1X laser**, not an ultrasonic sensor and not the VL53L0X in the CAD. It sees a narrow cone straight ahead.

## Numbers to use

| Item | Value | Source |
|---|---|---|
| Counts per wheel turn | 454 | 4540 over ten hand turns, each side |
| Wheel radius | 0.0425 m | Measured, `ahmed` branch |
| Distance between wheels | 0.183 m | Measured, `ahmed` branch |
| Distance per count | 0.588 mm | From the two above |
| Motor speed, no load | 1067 RPM at 12 V | Seller's figure, not measured |

`main` still has 0.035 m and 0.16 m in `params.yaml` and `robot_params.yaml`. Those are wrong for this car.

Not measured yet: the lowest power that turns the wheels, speed against power on the floor, stopping distance, distance-sensor accuracy.

## Suggested next steps

1. Fix the IMU.
2. On the floor, record RPM at 5, 10, 15, 20, 30 and 40 % for each wheel.
3. Add wheel speed control in rad/s on the ESP32, tuned from step 2.
4. Write the ROS node that uses `pi_link.py`.
5. First lane test: slow, with someone holding the phone, ready to press STOP.

## Changing the firmware

| Folder | Contents |
|---|---|
| `rover/` | The driving firmware. `control.h` command rules, `motion.h` motors and encoders, `sensors.h`, `dashboard.h` phone page |
| `bench/` | Tests one part at a time over USB. See [its README](bench/README.md) |
| `imu_check/` | IMU wiring check |
| `tools/` | Pi link, camera test, log recording |
| `tests/` | Tests that run on a PC |

To build: Arduino IDE, board **ESP32 Dev Module**, core **esp32 by Espressif 3.3.8**, library **VL53L1X by Pololu 1.3.1**. Copy `rover/wifi_local.example.h` to `rover/wifi_local.h` and set a password. Turn the motor battery off before uploading.

**The pins are frozen. Ask Hamza before changing any.** `rover/pins.h` and `bench/pins.h` must stay identical.

| Signal | GPIO | | Signal | GPIO |
|---|---|---|---|---|
| Left encoder A / B | 35 / 34 | | Distance SDA / SCL | 21 / 17 |
| Right encoder A / B | 33 / 32 | | IMU SDA / SCL | 25 / 26 |
| Left motor forward / back | 22 / 23 | | Right motor forward / back | 18 / 19 |

Run the PC tests after changing `control.h` or `logic.h`:

```bash
g++ -std=c++17 firmware/tests/rover.cpp -o /tmp/rover-test && /tmp/rover-test
g++ -std=c++17 firmware/tests/logic.cpp -o /tmp/logic-test && /tmp/logic-test
```

### Serial format, if you are not using `pi_link.py`

115200 baud, one line per message. The ESP32 sends JSON. Commands are plain text: `GET`, `STOP`, `RESET epoch ms`, `ARM epoch ms client`, `DRIVE epoch ms client seq left right`. Take `epoch` and `ms` from the newest line received. `client` is any non-zero number you pick, and `seq` must go up every time. Commands older than 0.35 s are ignored.
