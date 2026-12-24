# Bench tests · B1

Tests one part at a time over USB, with no Wi-Fi. For driving, use [`rover/`](../README.md).

**Status:** on 23 Dec 2026 Hamza ran the bench tests and reports the motors, encoders and distance sensor working. The IMU does not respond. Logs were not saved, so [`results.csv`](../results.csv) records these as reported, not measured. Use one log per trial and keep logs outside Git.

## Arduino Serial Monitor

After the power checks below, open Serial Monitor at 115200 baud with New Line. Send ? to display the menu at any time in interactive mode. The menu stays quiet until you select a test. Keep motor power disconnected for sensor tests.

| Send | What to do |
|---|---|
| 1 | Turn one wheel by hand and watch left and right counts. Send 1 again to zero the display. |
| 2 | Place a flat target in front of the distance sensor. Read centimeters. |
| 3 | Hold still, then tilt. Read acceleration and rotation in degrees per second. |
| 4 or 5 | Mark the left (4) or right (5) wheel first. Turn just that wheel forward exactly ten turns. Send DONE for counts per revolution and encoder sign. Repeat three times per side. |
| 6 | Scan both I2C buses and check sensor setup. Expect VL53L1X on 21/17 and MPU6050 on 25/26 (SDA/SCL). |
| 7 | Keep the replacement IMU still. Report 20 attempts, mean values, peak-to-peak spread and gravity magnitude. Repeat on each face. |
| lf20 / lb60 | Left forward at 20% / left backward at 60%. |
| rf20 / rb60 | Right forward at 20% / right backward at 60%. |
| 0 or STOP | Stop and leave the current test. |
| ? | Show the menu. |

Counts are relative to the start of each test. A negative count during forward rotation is valid. Calibration results are displayed only. Save them before resetting. Motor polarity requires a separate test.

The Python recorder automatically selects RAW for the B1 protocol below. Reset the ESP32 with motor power isolated to return from RAW to the menu. The two interfaces use different units for rotation and distance.

## Before power

Both sketches use GPIO25 SDA and GPIO26 SCL at 50 kHz for the MPU6050. With motor power isolated, use imu_check at 115200 baud and send 2 for idle levels, then 1 for identity reads.

1. Keep the reported 5 V 3S pack disconnected from load and charger. Resolve with vendor. Record module markings, wiring photos, connector orientation, shield revision, supply paths, fuse and independent DC motor cutoff. Verify continuity, grounding, absence of shorts and USB backfeed risk with power isolated. Confirm board has GPIO17 free. No wiring changes without approval.
2. Verify regulated rails under load with current limiting. Measure both I2C idle highs. Check all four Hall outputs through the actual 3.3 V 74LVC125A with correct OE and common ground on a scope before exposing the MCU. No 5 V on GPIOs. GPIO34/35 have no internal pulls. Stop if unverified. Verify Pi 5 supply and camera cable for the actual board.
3. Keep motor supply physically isolated through firmware upload, reset, serial reconnect and hand tests. The sketch sets D0 through D3 LOW at startup. Pins can float before setup runs. Never rely on firmware to isolate the bridge. Check all four inputs on a scope at boot. Get approval before flash or powered motion.

## Build and connect

In Arduino IDE open firmware/bench/bench.ino, select ESP32 Dev Module and click Verify. Install Pololu VL53L1X 1.3.1 in the IDE sketchbook via Library Manager if missing. For CLI commands run from repository root. Tested compile target is provisional ESP32 Dev Module. Arduino CLI 1.4.0, esp32:esp32 3.3.8, Pololu VL53L1X 1.3.1 (core library only), Python 3 with pyserial 3.5. Pin definitions live in bench/pins.h. Inspect the exact ESP board before choosing upload settings.

    arduino-cli compile --fqbn esp32:esp32:esp32 firmware/bench
    python -m serial.tools.list_ports -v

After approval only, replace PORT with the verified device. Opening serial may reset the ESP32. Use one console at a time. On Pi prefer /dev/serial/by-id/... when available.

    arduino-cli upload -p PORT --fqbn esp32:esp32:esp32 firmware/bench
    python firmware/tools/record.py PORT ../left-forward-01.jsonl

Wait for B1 with DISARMED. Enter uppercase commands one per line. Use #notes for conditions, #start and #end around **one** trial, then QUIT. The analyzer reads the first marked interval. Return to heartbeat-only by resetting with motor power isolated. Record sensor failure runs too, even when analysis refuses them.

## Ordered trials

- **Board** — STATUS, then repeat boot and USB reconnect. Check heartbeat sequence and actual driver levels. Verify power cutoff latches, removes drive independently and requires manual rearm before any motor tests.
- **Encoder** — ENC enables both x4 counters. Check stillness, A and B activity and both wheel waveforms. Mark tire and chassis. Enter #start, wait one second, turn only the left output wheel exactly ten revolutions in robot-forward direction, wait stationary one second and enter #end then QUIT. Repeat at least three times per direction per wheel in fresh logs. Use negative turns for backward. Confirm opposite count signs, consistent absolute CPR, zero illegal transitions and no motion on idle wheel. Check both together and compare against scope/tachometer at speed. An illegal count of zero alone cannot detect fully missed cycles.

    python firmware/tools/analyze.py ../left-forward-01.jsonl --side L --turns 10

- **ToF** — TOF probes 0x29 on bus 0. Mark 20 s per known distance, e.g. 100, 200, 400, 800 mm. Repeat on different surfaces, ambient light, obstruction and no target. Analyze with --target-mm 200 for the 200 mm run. Inspect sample count and rate as well as valid fraction, population variance and mean absolute error. NA is invalid. For read failures reset after isolating power and resolving the fault.
- **IMU** — IMU checks bus 1 at 0x68/69 for WHO_AM_I 0x68. Mark 30 s stationary. Analyze without options for mean and standard deviation. Record gyro means as candidate biases only while still. Check gravity and each sign in six static poses, then rotate about each axis to map sensor axes to body x forward, y left, z up. Repeat under motor noise later. No absolute yaw.
- **Pi 5** — On the Pi inspect /etc/os-release, /proc/device-tree/model, free -h, df -h, /dev/serial/by-id and rpicam-hello --list-cameras. With the OS Picamera2 package run python3 firmware/tools/camera.py ~/camera-01 using a new directory. Verify Camera Module 2 (IMX219) detection, first.png focus/FOV, frames.csv timestamps, measured FPS, gaps and thermal/throttle flags in run.json. 640x480 at 30 fps is a request. Sensor and host clocks are separate. Check ribbon only with Pi powered off.
- **Driver** — With motors disconnected first verify actual ZK-5AD stop, polarity, allowed PWM, transients, reset behavior and cutoff. This code supports only verified all-low stop with one PWM input and its partner low. If your board behaves differently, do not energize it. Check the proposed limits on your board before confirming any run. The software limits do not establish safe electrical ratings.
- **Single wheel** — Only with explicit approval, operator at independent cutoff, rigid wheels-up stand and current-limited supply. Use a fresh boot, ENC only. Confirm stopped. Mark #start then ARM. Within 10 s send the returned eight-character key, space, channel D0..D3, space, three-digit nonzero duty in 255ths, space, four-digit duration in ms. Each key authorizes one pulse. The first and last quarters ramp. Serial input interrupts the waveform. Wait for complete mechanical stop and verified rest before another trial. Mark #end. STOP disarms, RESET clears software faults after inspection. Never restore cut power during an active command. USB loss cannot cancel an already accepted pulse immediately. Each run uses one finite hardware waveform ending LOW. If the control task stops responding, the waveform can continue to its scheduled end. Always use the physical cutoff.
- **Calibration** — Analyze a pulse with --side L --signed-cpr SIGNED_VALUE where signed CPR is measured CPR times forward_sign. Add --circumference-m MEASURED_VALUE from loaded rollout. Compare pulses[].L or R to observed wheel and physical direction. Record which input drives each wheel forward independently of encoder polarity. A pulse average includes ramp and is unsuitable for steady-state gains. Whole-trial rates include stationary time. No response requires inspection, never assume a direction. Record duty onset in both directions with current, voltage and temperature. Measure effective track separately. Simultaneous drive, steady-state sweeps, PI, sustained watchdog validation and rolling tests await approval and measurements.

## Manual motors in Serial Monitor

Upload with motor power isolated. After the driver and supply checks above, use a rigid stand with wheels clear, a current-limited supply and a tested independent motor power cutoff. Only use with the verified LOW/LOW stop and single-input PWM behavior.

Send rf20 or lb60 directly at 115200 baud with New Line. Uppercase and lowercase both work. The first letter selects left or right, the second selects forward or backward. Enter a whole PWM percentage from 1 to 100 without a percent sign. Zero stops. Signed commands such as R 20 and L -60 still work. Each move ramps up for 100 ms, holds the selected PWM for 3 seconds, then ramps down for 100 ms. The controller stops early if the encoder shows less than two counts of net movement for 250 ms. This sets duty, not measured RPM. The separate RAW protocol retains its 200 ms and 63/255 ceilings. Wait at least two seconds and for a complete stop before the next command. Incoming serial data interrupts the pulse. A lost USB connection may not interrupt it.

Forward selects D1 (left) or D3 (right). Backward selects D0 or D2. The printed direction uses the corrected encoder signs (left negative, right positive when rolling forward). Confirm visually that the top of the tire moves toward the nose for forward. The displayed time includes both ramps. RPM is estimated from the encoder during the hold using 454 counts per turn. At 500 Hz each cycle is 2000 microseconds, with 20 microseconds HIGH per requested percentage point. At 100% the entire hold is HIGH. Verify with a scope at the selected driver input and check motor supply voltage under load separately. Zero edges or inconclusive direction alone do not require RESET. Before retrying, isolate power and check free rotation, drive power and encoder response. Unexpected wheel activity, invalid transitions and timing faults still stop the test and latch a fault. The RAW logger protocol below is separate.

## B1 serial contract

115200 8N1, ASCII LF only, 47 printable command bytes maximum, 150 ms partial line deadline. Malformed frames latch FAULT. OK acknowledges processing only. No automatic rearm. Commands STATUS, ENC, TOF, IMU, ARM, keyed pulse, STOP, RESET. Sensor enables persist to reboot. Keep motor sessions separate. B1 diagnostics are unsuitable for continuous driving.

    B1,ms,sequence,state,errors,encoder_enabled,L_count,L_illegal,L_A_edges,L_B_edges,L_AB,R_count,R_illegal,R_A_edges,R_B_edges,R_AB
    I,ms,ax,ay,az,temp_C,gx,gy,gz
    T,ms,range_status,mm_or_NA
    P,start_ms,end_ms,channel,peak_duty,DONE_or_ABORT,L_delta,L_illegal_delta,R_delta,R_illegal_delta

AB = 2*A+B. Counts signed 64-bit, edge totals unsigned 32-bit. I uses sensor-frame m/s² and rad/s. T status 0 plus numeric range required. ID reports hex address and identity. ERR indicates failure. T and I timestamps are MCU read times, unsigned ms wrapping at 2^32. B1 nominal 10 Hz, I up to 25 Hz, T requested every 100 ms. Treat missing samples as unavailable. Reject stale data on the host. JSONL rows are [host_monotonic_ns, kind, payload]. Check raw timing, sequence and resets before accepting results.

## Software checks

    python -B -m unittest discover -s firmware/tools
    g++ -std=c++17 firmware/tests/logic.cpp -o ../logic-test
    g++ -std=c++17 firmware/tests/rover.cpp -o ../rover-test

Run the resulting executables. Host checks use synthetic values only. Record physical evidence separately using results.csv as a template.
