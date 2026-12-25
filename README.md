# Autonomous lane robot — ROS 2 simulation

A small car with two driven rear wheels and a front caster follows black tape using a camera.

**On the Raspberry Pi, start with [pi/README.md](pi/README.md).** The ESP32 firmware, its phone page and the USB link are in [firmware/README.md](firmware/README.md).

- **Task 1:** follow a single 10 m lane.
- **Task 2:** start in the right lane of a 10 m two-lane track and change lanes around two boxes.

**On the real car (24 Dec 2026):** Task 2 on the granite floor at 45 cm/s, changing lanes on the distance sensor, passed both boxes in 4 of 5 drives with the same settings. Those settings are in `pi/car.yaml` and `pi/task2.yaml`. Task 1 has not been driven with them yet.

The simulation results below were recorded before the wheel size, the camera position and the steering gains were changed to those of the real car.

**New here? Read the [guide](docs/Guide.md)** ([PDF](docs/Guide.pdf)). It explains the simulation, the noise, the comparisons and the results in about ten minutes. There is also a [one-page sheet of questions and answers](docs/Questions%20and%20answers.pdf).

## Start

Needs Ubuntu 24.04 (or WSL Ubuntu-24.04), ROS 2 Jazzy and Gazebo Harmonic. There are two ways to start, and they open the same thing:

- **In Windows:** double-click `Start simulation.bat` in this folder. It is a Windows file, so it gives errors in the Ubuntu terminal.
- **In the Ubuntu terminal:** go to this folder with `cd`, then run:

```bash
bash start.sh
```

Either one builds the workspace and opens the settings window, RViz with the car's camera picture, and Gazebo. **The car stands still until you press Start car.**

1. Pick the task and how hard the run should be: **Clean**, **Normal**, **New noise** or **Harsh**. Pick the floor too: **Plain** or **Corridor**.
2. Change any setting you like. Each one says what a higher or lower value does, and refuses values that make no sense.
3. Press **Start car**. If you changed something, the simulator opens again with your settings first, which takes about 10 seconds.
4. **Stop car** freezes the car where it is and **Continue** lets it go on. **End run** closes the simulator and shows what was recorded.
5. Read the result and the plots when the run ends. **Compare** shows our recorded sensor comparison. Closing the window closes everything.

**Show RViz and Gazebo** swaps to the half-and-half view: RViz with the camera on the left, Gazebo on the right, and a strip below with **Back to the settings**, Start car and Stop car. Alt+Tab works too. The button is grey until both have opened. This placing needs X11, which WSL has.

**Hide settings** gives the run the whole window. The car's buttons stay below it.

If the car stops itself, the top line says why. Red is a safety stop: the car won't restart, so end the run. Amber is a wait: the car goes on by itself once it has the missing reading, lane or way round the box.

A run you stopped on the way is kept, but it never counts as a pass. RViz can hang while closing, so the window runs it beside the simulation and ends it directly. It never counts in the result.

The window never edits a source file. Each run gets its own folder in `results/` with the settings it used, and after the run the window checks that the car's programs really received them.

The simulator can also be started without the window:

```bash
bash start.sh task:=1                              # Gazebo + camera view + RViz
bash start.sh task:=2 camera:=false rviz:=false
bash start.sh task:=2 headless:=true noisy:=true seed:=21
```

`noisy` is `false` (Clean), `true` (Normal), `sensors` (New noise: errors on every sensor) or `harsh`. `extra_params:=/full/path/file.yaml` adds a ROS parameter file on top of `src/gazebo/config/sim_params.yaml`. `headless:=true` opens no viewers. Ctrl+C stops everything.

First-time setup, after installing ROS and Gazebo:

```bash
sudo apt install python3-colcon-common-extensions python3-rosdep python3-pyqt5 python3-matplotlib ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-cv-bridge ros-jazzy-rqt-image-view ros-jazzy-rviz2
# Run "sudo rosdep init" once if it was never done, then:
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

`start.sh` never installs anything by itself. `AUTONOMOUS_WS` selects another build folder; its `src` must point to this repository's `src`.

## How it works

1. **Sensing.** Gazebo gives wheel angles, gyro, camera images and a distance reading. A noise step adds the errors chosen for the run.
2. **Position.** The localization filter combines wheels and gyro into an estimated position and heading.
3. **Lane.** The camera finds the tape and measures how far the car is from the lane centre, in metres, and its angle to the lane.
4. **Decision.** The mission manager picks the lane. A box seen by the distance sensor asks for the other lane.
5. **Driving.** The lane controller follows the lane centre, or a smooth path around the box, and sends wheel speeds.

The true position (`evaluation/ground_truth`) is only used to judge a run. No program that drives the car reads it.

**Position filter.** The state is x, y, yaw and yaw rate, plus a held speed. Prediction uses v = r(wR + wL)/2 and yaw rate = r(wR - wL)/track; the wheel difference and the gyro both correct the yaw rate. The car stands still for 50 gyro samples at the start to measure the gyro's offset. A 30 ms window puts late measurements back in order. If wheel or gyro data goes missing the position is withheld, and a gap above 0.5 s marks it invalid until a restart.

**Lane change.** It runs along the road, not along the car's own direction at the start, and good camera pictures keep correcting it. The car also learns how much unequal motors pull it to one side, and cancels that. The change ends after the planned distance, once the car is within 0.025 m and 0.06 rad of the new lane for five control steps; if it needs longer it slows down and keeps straightening. No camera or position for 0.5 s, no good distance reading for 0.3 s, or no free lane, stops the car.

**Camera pictures.** One picture is 0.9 MB. `src/gazebo/config/fastdds.xml` gives ROS enough shared memory for whole pictures; without it about 4 in 10 were lost.

**Finish.** The line is at x = 10 m. The car stops when its estimated axle reaches x = 10.55 m, so a small error in the estimated distance cannot leave its tail before the line. Task 2 also needs both lane changes finished.

**Tape.** The tapes are 12 m long, from x = 0 to x = 12 m, so the camera still sees the lane while the car passes the line and stops. The real track needs tape past the finish line for the same reason.

## Car model

`src/description/config/robot_params.yaml` holds the dimensions, from the CAD assembly and, for the wheels, from the real car. The controller and the filter use the same wheel values in `src/gazebo/config/sim_params.yaml`.

| Item | Value |
|---|---|
| Length × width × height | 0.2626 × 0.2131 × 0.1118 m |
| Front / rear of the car from the axle | 0.2201 m / 0.0400 m |
| Wheel radius | 0.0400 m (80 mm across) |
| Distance between wheels | 0.183 m (measured on the car) |
| Total mass | 0.968 kg |
| Camera | 0.150 m above the floor, 0.504 rad (28.9°) down |

The lane detector uses the camera's tilt and field of view to turn pixels into metres, so update it if the camera mount changes. The base is MDF and the other plates are PLA. Masses come from datasheets and shop listings, the encoder brackets are an estimate, and the power bank position is a guess. The real car's settings are in `src/bringup/config/params.yaml` and use the same measured wheel values. The Pi loads `pi/car.yaml` on top of them.

## Corridor floor

`floor:=corridor` swaps the plain floor for one that looks like the real corridor: polished brown tiles, ceiling lamps and their reflections. The plain floor is the default.

```bash
bash start.sh task:=2 floor:=corridor
```

The colours follow a photo. The width, lamp spacing and lamp strength are estimates, listed at the top of `src/gazebo/worlds/corridor/make_corridor.py`.

The lane detector counts grey 70 and below as tape (`black_threshold` in `sim_params.yaml`). This floor is about that dark, so the car would mistake floor for tape. With this floor the limit is therefore 35 (`corridor_params.yaml`), and nothing else changes.

The car passed Task 2 here with every seed driven: 5 at Normal, 7 with New noise and 7 at Harsh. Task 1 was driven once at each level and passed. The right limit for the real car depends on its own camera, so set it from a picture taken by that camera in the corridor.

## Difficulty levels

| Level | What it adds |
|---|---|
| Clean | Nothing: perfect sensors and motors |
| Normal | Wheel sensors with 453.2 counts per turn, 0.5% wheel size error, gyro noise 0.001 rad/s and offset 0.003 rad/s, distance error of 4% (at least 1 cm), 3% missing distance readings |
| Harsh | Normal, plus slipping wheels, motors up to 6% unequal, commands 0.1–0.3 s late, camera at 10–15 frames per second, shorter distance range (0.7–0.8 m, 2 m otherwise) and 15% missing readings |

**New noise (`noisy:=sensors`).** Normal is kind to the car: its camera is perfect, the gyro offset never moves, and the two wheel errors cancel in the distance. This option adds grain, blur, uneven light, lamp glare and a slightly turned camera to the picture itself, a slow drift to the gyro offset, a wheel size error shared by both wheels, and errors to the accelerometer. The wheel errors come from the seed. The values and their sources are at the top of `src/gazebo/scripts/sensor_errors.py`. Several are assumed, and none was measured on this car. The car passed both tasks in 5 of 5 runs with it. An extra parameter file can change the blur: `camera_noise: {ros__parameters: {blur_px: 0.5}}`.

**Harsh passes, with little room.** Seeds 21 to 25 passed 5 of 5 in both tasks. The closest one kept 0.5 cm to the outer tape. The earlier steering passed 3 of 11 in Task 1 and none of 11 in Task 2, partly because the simulator lost about 4 in 10 camera pictures.

The same seed repeats the same errors. These levels are chosen scenarios, not measurements of the real car. The filter only knows the wheels and the gyro, so its position slowly drifts, and wheel slip makes it think the car went further than it did.

## Check a run

```bash
source ~/ros2_ws/install/setup.bash      # the workspace start.sh built
python3 scripts/evaluate_simulation.py --task 2 --noisy harsh --seed 21 --output results/check
python3 scripts/summarize_run.py results/check/task2-harsh-21-samples.jsonl
python3 scripts/run_many.py results/many --tasks 2 --noise true harsh --seeds 21 22 23
python3 scripts/turn_distance.py          # a calculation: how close a box may be, by speed
```

`scripts/score_tuning.py` holds the pass rules. A run passes only if the whole car is past the line and stays stopped, never touches a box or crosses an outer tape, finishes both lane changes, was never stopped by hand, uses exactly the settings it was given, and every program runs and closes without an error. Clearances are checked between the recorded positions too. `scripts/tune_simulation.py` searches the lane-change settings, one simulation at a time.

## Compare the sensors

```bash
python3 scripts/benchmark_sensors.py results/benchmark results/many
```

The [guide](docs/Guide.md#8-how-to-repeat-the-tests) lists the exact commands for our comparison. The results are in `docs/benchmark`.

This replays recorded runs through each method and compares it with the true path: the encoder and IMU alone and together, the gyro and camera alone and together, and driving with and without the filter. It writes one table and a few plots, and it never changes how the car drives.

To drive on the wheels alone, for comparison, set `localization_node: {ros__parameters: {position_from: wheels}}` in an extra parameter file. The default is `filter`.

## Tests

```bash
(cd scripts && python3 -m pytest -q)
for p in control hardware kinematics localization perception; do (cd src/$p && python3 -m pytest -q test); done
```

The style checks in five packages' tests still report formatting; the other tests pass.
