# Guide to the car and its simulation

This is for a teammate who has never opened the project. It takes about ten minutes to read. There is also a [one-page sheet of questions and answers](Questions%20and%20answers.pdf) for the discussion, and the [README](../README.md) has the technical details.

1. [What the simulation does](#1-what-the-simulation-does)
2. [How to run it](#2-how-to-run-it)
3. [How the car works](#3-how-the-car-works)
4. [The noise](#4-the-noise)
5. [What we compare, and why](#5-what-we-compare-and-why)
6. [What we found](#6-what-we-found)
7. [What we have not proven](#7-what-we-have-not-proven)
8. [How to repeat the tests](#8-how-to-repeat-the-tests)

## 1. What the simulation does

We have a small car with two driven wheels, a camera, a gyro and a distance sensor. The simulation is a copy of that car in a program called Gazebo. We use it to test the driving before we trust it on the real car.

There are two tasks:

- **Task 1:** follow one 10 m lane marked with black tape, and stop after the line.
- **Task 2:** the same with two lanes and two boxes in the way. The car changes lane around each box.

![RViz with the camera picture on the left, Gazebo on the right](pictures/two-views.png)

*Left: the car's camera, and below it where the car thinks it is. The orange cone is the distance sensor seeing a box. Right: what really happens.*

The simulation knows exactly where the car is, so after each run we can check how wrong the car was. The car itself never gets that answer.

## 2. How to run it

**On Windows:** double-click `Start simulation.bat`. It uses Ubuntu inside Windows (WSL).

**On Ubuntu:** open a terminal in the project folder and run:

```bash
bash start.sh
```

You need Ubuntu 24.04, ROS 2 Jazzy and Gazebo Harmonic. The [README](../README.md#start) lists the install commands. The first start takes a minute or two, because it builds the programs.

Three windows open: the settings window, RViz (the car's view) and Gazebo (the real scene). **The car stands still until you press Start car.**

![The settings window](pictures/settings-window.png)

| Button or choice | What it does |
|---|---|
| Task 1 / Task 2 | Picks the track |
| Clean, Normal, New noise, Harsh | How many errors the sensors get. [Section 4](#4-the-noise) explains them. Normal is the usual one |
| Plain / Corridor | The floor: light grey, or a copy of our corridor's look |
| Start car | The car drives off. If you changed a setting, the simulator opens again first, about 10 seconds |
| Stop car / Continue | Freezes the car where it is, then lets it go on |
| End run | Closes the simulator and shows what was recorded |
| Show RViz and Gazebo | Swaps to the two views, side by side |
| Back to the settings | Swaps back. It is on the strip below the two views |
| Live | Graphs of the run while it happens |
| Result | Pass or fail, the reasons, and the plots |
| Compare | Our recorded sensor comparison. It is not live |

![The corridor floor through the car's camera](pictures/corridor.png)

*The corridor floor, seen by the car's camera.*

When a run ends, the window says **Passed**, or says what went wrong. To pass, the whole car must be over the line and stay there, without touching a box or crossing the outer tape. Closing the window closes everything.

If the car stops by itself, read the top line. Amber means it is waiting and will go on. Red means a safety stop, so end the run.

## 3. How the car works

Six small programs do the driving. Each does one job and passes its answer on.

![Which program gets what](pictures/how-it-works.png)

| Program | Its job |
|---|---|
| Lane detector | Finds the tape in the camera picture. Says how far the car is from the lane's middle |
| Obstacle detector | Reads the distance sensor. Says if a box is within 1.2 m. The sensor itself sees 2 m |
| Position filter (localization) | Works out where the car is and where it points |
| Mission manager | Decides: which lane, when to wait, when we are done |
| Lane controller | Chooses the forward speed and the turning speed |
| Wheel kinematics | Turns those into a speed for each wheel |

**Which sensor is used for what?**

- **Following a lane:** the camera. The filter carries each picture forward from the moment it was taken to now.
- **Changing lane:** the filter's position and heading, corrected by the camera. The camera says which way the road runs and where the lane middles are, but only pictures that agree with the filter are used. It can't do this part alone, because it can't tell which of the two lanes it is measuring.
- **Seeing the lane beside:** the camera. In a poor picture it looks for the next tape exactly one lane width away, because it knows where its own lane is.
- **Seeing a box:** the distance sensor (time of flight, ToF).
- **Knowing when to stop:** the filter's position.

**How the filter mixes the wheels and the gyro.** The wheels say how far the car has gone. For turning, there are two answers: the gyro, and the difference between the two wheels. The filter listens more to the steadier one, and that is the gyro. One gyro reading moves the answer about 99.9% of the way. One wheel reading moves it about 4%. The proper name is an extended Kalman filter.

A gyro is always slightly off, even when it is still. So the car stands still at the start, averages 50 readings, and takes that offset away from every reading after that.

## 4. The noise

Real sensors are never exact. A perfect simulation would make any car look good, so we add errors on purpose. We call them noise.

A small program sits between Gazebo and the car. It takes each perfect reading, spoils it, and passes it on. The driving programs only see the spoiled one, and nobody tells them how wrong it is. Every run has a number called the seed. The same seed gives the same errors, so a run can be repeated.

| Level | What it means |
|---|---|
| **Clean** | No errors. Only good for finding mistakes in the code |
| **Normal** | Small errors on the wheels, gyro and distance sensor. The camera is perfect. This is the default |
| **New noise** | Normal, plus errors on the camera picture, a gyro that drifts, and wheel sizes that change with the seed |
| **Harsh** | Normal, plus slipping wheels, unequal motors, late commands and a slow camera |

These are the values:

| Error | How we add it | Normal | New noise |
|---|---|---|---|
| Wheel steps | The wheel angle jumps in steps, like the real sensor | 453.2 counts per turn | Same |
| Wheel size | One wheel counts too much, the other too little | Left +0.5%, right −0.5% (assumed) | Both wheels 0.6% together, 0.5% apart (assumed) |
| Gyro shake | A random bit on each reading | 0.001 rad/s (assumed) | 0.0017 rad/s (measured on this chip type [1]) |
| Gyro offset | The same amount on every reading | 0.003 rad/s (assumed) | Same, plus a drift of 0.0027 rad/s per minute (datasheet [1], warming speed assumed) |
| Accelerometer | Random shake and an offset | None | 0.028 m/s² shake, 0.49 m/s² offset (datasheet [1]). The car doesn't drive with it |
| Distance to a box | A random bit on each reading | 4%, at least 1 cm (assumed) | Same |
| Missing distance readings | Some readings are thrown away | 3% (assumed) | Same |
| Camera grain | Random dots on the picture | None | 6 of 255 grey levels (phone cameras: 0.24 to 11.5 [2]) |
| Camera blur | The picture is smeared | None | 1 pixel (assumed) |
| Light | One side brighter, and a lamp's reflection passing by | None | 20% uneven, a bright patch every 8 s (assumed) |
| Camera fitted crooked | The whole picture is turned a little | None | About 1° each way (assumed) |

**How they act together.** The errors don't simply add up:

- The two wheel errors in Normal cancel out in the distance, but not in the heading. So on Normal the wheels look very good at one and very bad at the other.
- A small heading error grows. If the car points 1° wrong for 10 m, it ends up 17 cm to the side.
- The gyro's shake hardly matters, because it averages out. Its offset matters, because it always pulls the same way.
- One missing distance reading changes nothing. The car waits only after 0.3 s without a good one.

Harsh adds wheel slip of 3 to 15% in short bursts, motors up to 6% off, commands 0.1 to 0.3 s late, a camera at 10 to 15 pictures per second, a distance sensor that only sees 0.7 to 0.8 m, and 15% missing readings. These are guesses at a bad day.

Sources:

- [1] Rudyk et al., *Sensors* 2020, 20(17), 4841. [Link](https://pmc.ncbi.nlm.nih.gov/articles/PMC7506677/)
- [2] Abdelhamed et al., NTIRE 2019 Challenge on Real Image Denoising, section 2.2. [Link](https://openaccess.thecvf.com/content_CVPRW_2019/papers/NTIRE/Abdelhamed_NTIRE_2019_Challenge_on_Real_Image_Denoising_Methods_and_Results_CVPRW_2019_paper.pdf)

## 5. What we compare, and why

We wanted to know if each sensor earns its place, and if mixing them helps.

| Question | What we compare |
|---|---|
| How far has the car gone? | Wheels alone, IMU alone, both |
| Which way does it point? | Wheels alone, gyro alone, both |
| Does the camera help the gyro? | Gyro alone, camera alone, both |
| Do we need the filter? | Wheels alone, wheels with the gyro simply added up, the filter |

The IMU is the chip that holds both the gyro and the accelerometer.

For the mixes we try it both ways: trust the first sensor more, then trust the second more.

We do this in two ways:

1. **Driving.** The car drives the task with the gyro, and again on the wheels alone. Five seeds each.
2. **Replaying.** We take 20 recorded runs and work out the position again with each method. Every method gets exactly the same readings, so the comparison is fair.

The replay never drives the car. Mixing the camera with the gyro exists only there, not in the car's own programs.

## 6. What we found

![The comparison on Normal noise](pictures/compare-normal.png)

*Normal noise. Shorter bars are better, except for runs passed.*

The error is the typical error over a run (RMS), and we show the middle one of 10 runs.

| | Normal | New noise | In one sentence |
|---|---|---|---|
| Distance, wheels alone | 0.6 cm | 6.1 cm | Use the wheels for distance |
| Distance, IMU alone | 1.5 m | 2.2 m | Useless alone, partly because Gazebo's car shakes |
| Heading, wheels alone | 19° | 10° | The wheels drift away |
| Heading, gyro alone | 0.2° | 0.5° | Use the gyro for heading |
| Heading, gyro and camera, ignoring sudden jumps | 0.05° | 0.5° | Better on Normal, no real help with New noise |
| Position, wheels alone | 1.4 m | 0.7 m | The car doesn't know where it is |
| Position, wheels and gyro added up | 1.6 cm | 7.8 cm | The gyro makes the difference |
| Position, the filter | 1.3 cm | 7.7 cm | About the same as adding up |

And the driving:

| Runs passed | With the filter | Wheels alone |
|---|---|---|
| Task 1, Normal | 5 of 5 | 5 of 5 |
| Task 1, New noise | 5 of 5 | 5 of 5 |
| Task 1, Harsh | 5 of 5 | Not driven |
| Task 2, Normal | 5 of 5 | 5 of 5 |
| Task 2, New noise | 5 of 5 | 5 of 5 |
| Task 2, Harsh | 5 of 5 | Not driven |

**Why does the car pass without the gyro?** Because the camera keeps correcting it, also while it changes lane. The gyro still decides how well the car knows its position. Without it, the car stopped about 0.7 m further on than with it at Normal. With New noise it also left less room in two of the five Task 2 runs: 0.6 cm to a box instead of 9.2 cm, and 2.4 cm instead of 4.4 cm.

**An earlier version did much worse, and it taught us the most.** It lost about 4 in 10 camera pictures, because one picture was larger than the memory ROS had for it. It also steered lane changes without the camera. It passed Task 2 in 5 of 5 at Normal, but in none of 5 with New noise and none of 11 at Harsh. On the wheels alone it crossed the outer tape in all 5 Normal runs of Task 2.

**What didn't work, or didn't help:**

- **Trusting the IMU more for distance** was worse than the wheels alone in 17 of 20 runs.
- **The camera with New noise** made the heading worse in 8 of 10 runs. A camera fitted slightly crooked is wrong the whole way.
- **The filter is not much more accurate** than simply adding up the gyro. It still earns its place: it puts late readings in order and says how unsure it is.
- **Harsh passes with little room.** The closest run kept 0.5 cm to the outer tape.

**The corridor floor.** With its own limit for what counts as tape, the car passed every run there: 19 in Task 2, from Normal to Harsh, and one at each level in Task 1.

So the lesson is to trust each sensor for what it does well: the wheels for distance, the gyro for turning, the camera for the lane.

## 7. What we have not proven

- **The real car has not driven with this software.** Everything here is from the simulation.
- **None of the noise values was measured on our car.** They come from papers, datasheets and our own judgement.
- **The simulated floor is perfectly flat.** The real one isn't.
- **The filter is too sure of itself.** The true position should be inside its uncertainty oval about 86% of the time. In the middle run it was inside 7% of the time with New noise and 2% at Harsh. The car does not steer by that number.
- **The corridor floor is made from one photo.** Its colours are close, but the lamps and widths are estimates.

Measure these on the real car first, in this order:

1. **Camera blur.** Take a picture of the track from the car. Can you clearly see the tape of the lane beside it? Task 2 depends on this.
2. **Tape and floor brightness**, from the same picture. The limit between them (`black_threshold`) must sit in the middle.
3. **Distance.** Push the car along 10 m of tape and compare with what the wheels say.
4. **Gyro.** Leave the car still for a few minutes and record it. This gives the shake, the offset and the drift.
5. **A slow first drive** on Task 1, with someone ready to pick up the car.

## 8. How to repeat the tests

First start the simulation once, so everything is built. Then, in the project folder:

```bash
source ~/ros2_ws/install/setup.bash     # or ~/.cache/autonomous_project_ws/install/setup.bash

# Drive both tasks, Normal and New noise, five seeds. One run takes one to two minutes.
python3 scripts/run_many.py results/many --tasks 1 2 --noise true sensors --seeds 21 22 23 24 25

# The same on the wheels alone, or with half the camera blur
python3 scripts/run_many.py results/wheels --tasks 1 2 --noise true --extra-params docs/settings/wheels-only.yaml
python3 scripts/run_many.py results/half-blur --tasks 2 --noise sensors --extra-params docs/settings/half-blur.yaml

# The corridor floor
python3 scripts/run_many.py results/corridor --tasks 1 2 --noise true --floor corridor

# Replay finished runs through every method
python3 scripts/benchmark_sensors.py results/benchmark results/many
```

The replay leaves out runs that did not finish, and tells you which.

`start.sh` builds in `~/ros2_ws` if that folder already points to this project, otherwise in `~/.cache/autonomous_project_ws`.

Our own results are in [`docs/benchmark`](benchmark): `driving.csv` has one line per run, and `replay.csv` has every method with its middle, best and worst run. The noise values are at the top of `src/gazebo/scripts/sensor_errors.py`. The rules for a pass are in `scripts/score_tuning.py`.

Run one simulation at a time. If the computer is busy with something else, the recording can get a gap, and the run then counts as failed.
