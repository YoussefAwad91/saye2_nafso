# 

A differential-drive robot that performs camera-based lane following and obstacle avoidance with lane switching, first in Gazebo simulation, then on real hardware.

---

## Table of contents

1. [Project summary](#1-project-summary)
2. [Environment](#2-environment)
3. [Repository structure](#3-repository-structure)
4. [Workspace setup (one-time)](#4-workspace-setup-one-time)
5. [Package setup: getting each package ready for source code](#5-package-setup-getting-each-package-ready-for-source-code)
6. [Build, verify, run](#6-build-verify-run)
7. [System architecture](#7-system-architecture)
8. [Simulation vs hardware](#8-simulation-vs-hardware)
9. [Team subsystem mapping](#9-team-subsystem-mapping)
10. [Git workflow and conventions](#10-git-workflow-and-conventions)
11. [Deliverables checklist](#11-deliverables-checklist)
12. [Open decisions](#12-open-decisions)

---

## 1. Project summary

| Item | Specification |
|---|---|
| Robot | Differential drive, max width 30 cm (must fit a 40 cm lane) |
| Sensors | Camera, IMU, ultrasonic, wheel encoders |
| Lane marking | Black electrical tape; camera-based detection only |
| Obstacles  | Bags or boxes |
| Lane changes | Must be triggered by sensor detection  |
| Runs | 3 runs per task, best time counts, max 5 min between runs |
| Penalty | A wheel touching tape counts as a point|
| Software | ROS 2 nodes communicating over topics|


---

## 2. Environment

| Component | Choice |
|---|---|
| Host OS | Windows 11 (Intel) |
| Container | Docker Desktop + VS Code Dev Containers |
| Base image | `ros:jazzy-ros-base` (Ubuntu 24.04) |
| ROS distribution | ROS 2 Jazzy |
| Simulator | Gazebo Harmonic via `ros_gz` |
| Language | Python 3 (rclpy), OpenCV, NumPy |
| Build tool | `colcon` |

### Packages the container image must contain

Add these to the Dockerfile (not by hand) so every teammate gets the same image:

```bash
sudo apt update && sudo apt install -y \
  ros-jazzy-ros-gz \
  ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher \
  ros-jazzy-cv-bridge \
  ros-jazzy-image-transport \
  ros-jazzy-rviz2 \
  ros-jazzy-tf2-ros \
  python3-opencv python3-numpy python3-colcon-common-extensions \
  python3-rosdep
```

---

## 3. Repository structure

```
ws/                               
├── .devcontainer/                    
├── .gitignore
├── README.md
├── docs/
│   ├── report/                       <- technical report sources
│   ├── images/
├── scripts/                          <- build.sh, run_task1.sh, run_task2.sh
└── src/
    ├── interfaces/               <- custom msgs/srvs              (ament_cmake)
    ├── kinematics/               <- robot kinematics (maths only) (ament_python)
    ├── description/              <- URDF/Xacro, RViz configs      (ament_cmake)
    ├── gazebo/                   <- worlds, models, bridge        (ament_cmake)
    ├── perception/               <- lane + obstacle detection     (ament_python)
    ├── localization/             <- odometry + IMU fusion         (ament_python)
    ├── control/                  <- lane control + mission logic  (ament_python)
    ├── hardware/                 <- real-robot drivers            (ament_python)
    └── bringup/                  <- launch files + parameters     (ament_cmake)
```
---

## 5. Package setup: getting each package ready for source code

After this section every package builds, is registered with ROS, and has a stub where your code goes. Do the packages **in this order**, because `interfaces` is a dependency of others.

The goal: after setup, a teammate only writes code inside the stub files. No `setup.py`, `package.xml`, or `CMakeLists.txt` changes should be needed unless a new node, dependency, or data folder is added.

### 5.0 Node stub generator (used by the Python packages)

Define this shell function once per terminal session. It writes a minimal, working node file:

```bash
make_stub () {   # usage: make_stub <package> <module_name> <ClassName>
  local pkg=$1 mod=$2 cls=$3
  cat > "src/$pkg/$pkg/$mod.py" <<EOF
"""$cls: TODO describe what this node does."""

import rclpy
from rclpy.node import Node


class $cls(Node):
    def __init__(self):
        super().__init__('$mod')
        # TODO: declare parameters, create subscribers/publishers/timers here


def main(args=None):
    rclpy.init(args=args)
    node = $cls()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
EOF
}
```

### 5.1 `interfaces` (custom messages)

```bash
cd src
ros2 pkg create interfaces --build-type ament_cmake --dependencies std_msgs
mkdir -p interfaces/msg
cd ..
```

Create the message files.

`src/interfaces/msg/LaneInfo.msg`
```
# Convention follows REP-103: left is positive, counter-clockwise is positive.
std_msgs/Header header
bool lane_detected
float32 lateral_offset      # m. Positive: lane centre is to the LEFT of the robot
float32 heading_error       # rad. Positive: lane direction is rotated LEFT of robot heading
float32 confidence          # 0.0 to 1.0
```

`src/interfaces/msg/ObstacleInfo.msg`
```
std_msgs/Header header
bool detected
float32 distance            # m, distance to the nearest obstacle ahead
```

Replace the contents of `src/interfaces/CMakeLists.txt`:

```cmake
cmake_minimum_required(VERSION 3.8)
project(interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LaneInfo.msg"
  "msg/ObstacleInfo.msg"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
```

Add these three lines to `src/interfaces/package.xml`, inside `<package>` and before the `<export>` block:

```xml
  <buildtool_depend>rosidl_default_generators</buildtool_depend>
  <exec_depend>rosidl_default_runtime</exec_depend>
  <member_of_group>rosidl_interface_packages</member_of_group>
```

**To add a new message later:** create the `.msg` file and add its path to the `rosidl_generate_interfaces` list.

### 5.1b `kinematics` (shared robot model)

A maths-only library with no ROS nodes. It holds the differential-drive kinematics so that `localization`, `control`, and `hardware` all use one tested implementation, and simulation and hardware share identical equations.

```bash
cd src
ros2 pkg create kinematics --build-type ament_python
cd ..
```

There are no nodes, so `setup.py` needs no `entry_points` changes.

**Source code goes in:** `src/kinematics/kinematics/`

| File | Content |
|---|---|
| `diff_drive.py` | Forward kinematics, inverse kinematics, odometry update (x, y, θ) |
| `params.py` (optional) | Wheel radius and track width constants or loader |

Tests go in `src/kinematics/test/test_diff_drive.py`.

**Packages that depend on it:** add this line to `package.xml` in `localization`, `control`, and `hardware`:

```xml
  <depend>kinematics</depend>
```

Usage from any of those packages:

```python
from kinematics.diff_drive import ...
```

**Single source of truth for robot geometry:** `description/config/robot_params.yaml` supplies the Xacro model and Gazebo `DiffDrive` plugin, including wheel radius and track width. Keep any hardware kinematics configuration aligned with these values so odometry and control calculations use the same geometry.

### 5.2 `description` (robot model)

```bash
cd src
ros2 pkg create description --build-type ament_cmake
mkdir -p description/{urdf,rviz,launch}
cd ..
```

Add to `src/description/CMakeLists.txt`, before `ament_package()`:

```cmake
install(DIRECTORY urdf rviz launch
  DESTINATION share/${PROJECT_NAME})
```

Add to `src/description/package.xml` (before `<export>`):

```xml
  <exec_depend>xacro</exec_depend>
  <exec_depend>robot_state_publisher</exec_depend>
  <exec_depend>joint_state_publisher</exec_depend>
  <exec_depend>rviz2</exec_depend>
```

**Source code goes in:** `urdf/amr.urdf.xacro`, `rviz/amr.rviz`, `launch/display.launch.py`.

### 5.3 `gazebo` (simulation)

```bash
cd src
ros2 pkg create gazebo --build-type ament_cmake
mkdir -p gazebo/{worlds,models,config,launch}
cd ..
```

Add to `src/gazebo/CMakeLists.txt`, before `ament_package()`:

```cmake
install(DIRECTORY worlds models config launch
  DESTINATION share/${PROJECT_NAME})
```

Add to `src/gazebo/package.xml` (before `<export>`):

```xml
  <exec_depend>ros_gz_sim</exec_depend>
  <exec_depend>ros_gz_bridge</exec_depend>
  <exec_depend>description</exec_depend>
```

**Source code goes in:**

| Path | Content |
|---|---|
| `worlds/task1_lane.sdf` | 10 m, 40 cm single lane with black tape |
| `worlds/task2_two_lane.sdf` | 10 m, two 40 cm lanes, obstacles at 4 m (right) and 8 m (left) |
| `models/` | Tape texture, box/bag obstacle models |
| `config/bridge.yaml` | `ros_gz_bridge` topic mappings |
| `launch/sim.launch.py` | Starts Gazebo, the bridge, lane/obstacle detection, mission manager, and lane controller |

**Note:** Gazebo only finds custom models if `GZ_SIM_RESOURCE_PATH` includes `models/`. Set it in the launch file with `SetEnvironmentVariable` when the world is built.

### 5.4 `perception` (lane and obstacle detection)

```bash
cd src
ros2 pkg create perception --build-type ament_python \
  --dependencies rclpy std_msgs sensor_msgs cv_bridge interfaces
cd ..
```

Add to `src/perception/package.xml` (before `<export>`):

```xml
  <exec_depend>python3-opencv</exec_depend>
  <exec_depend>python3-numpy</exec_depend>
```

Generate the stubs:

```bash
make_stub perception lane_detector_node     LaneDetectorNode
make_stub perception obstacle_detector_node ObstacleDetectorNode
```

In `src/perception/setup.py`, set `entry_points`:

```python
    entry_points={
        'console_scripts': [
            'lane_detector_node = perception.lane_detector_node:main',
            'obstacle_detector_node = perception.obstacle_detector_node:main',
        ],
    },
```

Also fill in `maintainer`, `maintainer_email`, `description`, and `license` in both `setup.py` and `package.xml`.

**Source code goes in:** `src/perception/perception/*.py`. Put shared helpers (for example, image preprocessing) in separate modules, such as `utils.py`.

### 5.5 `localization` (state estimation)

```bash
cd src
ros2 pkg create localization --build-type ament_python \
  --dependencies rclpy nav_msgs sensor_msgs geometry_msgs tf2_ros kinematics
cd ..

make_stub localization localization_node LocalizationNode
```

`entry_points` in `src/localization/setup.py`:

```python
    entry_points={
        'console_scripts': [
            'localization_node = localization.localization_node:main',
        ],
    },
```

**Source code goes in:** `src/localization/localization/`. Put the odometry + IMU fusion in `localization_node.py`. A reusable filter (complementary or Kalman) belongs in its own module, such as `filters.py`.

### 5.6 `control` (controllers and mission logic)

```bash
cd src
ros2 pkg create control --build-type ament_python \
  --dependencies rclpy std_msgs geometry_msgs nav_msgs sensor_msgs interfaces
cd ..

make_stub control lane_controller_node  LaneControllerNode
make_stub control mission_manager_node  MissionManagerNode
```

`entry_points` in `src/control/setup.py`:

```python
    entry_points={
        'console_scripts': [
            'lane_controller_node = control.lane_controller_node:main',
            'mission_manager_node = control.mission_manager_node:main',
        ],
    },
```

**Source code goes in:** `src/control/control/`.

| Module | Role |
|---|---|
| `lane_controller_node.py` | Lateral control, heading stabilisation, speed control. Publishes `/cmd_vel` |
| `mission_manager_node.py` | Task 2 state machine: which lane to be in, when to switch (triggered by obstacle detection) |
| `pid.py` (optional) | Reusable PID class |

### 5.7 `hardware` (real-robot drivers)

```bash
cd src
ros2 pkg create hardware --build-type ament_python \
  --dependencies rclpy geometry_msgs nav_msgs sensor_msgs
cd ..

make_stub hardware motor_driver_node MotorDriverNode
make_stub hardware encoder_node      EncoderNode
make_stub hardware imu_node          ImuNode
make_stub hardware ultrasonic_node   UltrasonicNode
make_stub hardware camera_node       CameraNode
```

`entry_points` in `src/hardware/setup.py`:

```python
    entry_points={
        'console_scripts': [
            'motor_driver_node = hardware.motor_driver_node:main',
            'encoder_node = hardware.encoder_node:main',
            'imu_node = hardware.imu_node:main',
            'ultrasonic_node = hardware.ultrasonic_node:main',
            'camera_node = hardware.camera_node:main',
        ],
    },
```

Hardware-specific libraries (GPIO, serial, camera drivers) are added to `package.xml` once the processing unit is chosen. See [Open decisions](#12-open-decisions).

### 5.8 `bringup` (launch files and parameters)

Create this one last.

```bash
cd src
ros2 pkg create bringup --build-type ament_cmake
mkdir -p bringup/{launch,config}
cd ..
```

Add to `src/bringup/CMakeLists.txt`, before `ament_package()`:

```cmake
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})
```

Add to `src/bringup/package.xml` (before `<export>`):

```xml
  <exec_depend>interfaces</exec_depend>
  <exec_depend>description</exec_depend>
  <exec_depend>gazebo</exec_depend>
  <exec_depend>perception</exec_depend>
  <exec_depend>localization</exec_depend>
  <exec_depend>control</exec_depend>
  <exec_depend>hardware</exec_depend>
  <exec_depend>amr_kinematics</exec_depend>
```

**Source code goes in:**

| Path | Content |
|---|---|
| `launch/sim_task1.launch.py` | Simulation, Task 1 |
| `launch/sim_task2.launch.py` | Simulation, Task 2 |
| `launch/hw_task1.launch.py` | Real robot, Task 1 |
| `launch/hw_task2.launch.py` | Real robot, Task 2 |
| `config/params.yaml` | Hardware/default ROS node parameters (gains, thresholds, lane geometry) |

### Parameter files

All configurable parameters for the implemented ROS nodes are declared without
source-code defaults. Supply a parameter file when launching a node; missing
required parameters fail at startup rather than silently using a fallback.
Each YAML parameter has an inline comment describing its purpose.

| File | Contents and use |
|---|---|
| [`src/bringup/config/params.yaml`](src/bringup/config/params.yaml) | Hardware/default values for lane detection, obstacle detection, lane control, and mission management. Uses wall time. |
| [`src/gazebo/config/sim_params.yaml`](src/gazebo/config/sim_params.yaml) | Simulation values for the same nodes, plus simulated time. Loaded by `gazebo sim.launch.py`. |
| [`src/description/config/robot_params.yaml`](src/description/config/robot_params.yaml) | Robot dimensions, masses, wheel/caster geometry, and sensor transforms/characteristics consumed by the Xacro model. |
| [`src/gazebo/config/bridge.yaml`](src/gazebo/config/bridge.yaml) | Gazebo/ROS topic, message-type, and direction mappings for `ros_gz_bridge`. |

`src/bringup/config/params.yaml` and `src/gazebo/config/sim_params.yaml` use
ROS node names as their top-level keys. For a manually launched node, pass its
configuration explicitly, for example:

```bash
ros2 run perception lane_detector_node --ros-args \
  --params-file src/bringup/config/params.yaml
```

---

## 6. Build, verify, run

### 6.1 Install dependencies and build

```bash
cd /workspaces/ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

`--symlink-install` lets Python edits take effect without rebuilding. A rebuild is still required after adding messages, new nodes (entry points), or new data files.

Optional: source automatically in every new terminal.

```bash
echo "source /workspaces/ws/install/setup.bash" >> ~/.bashrc
```

### 6.2 Verify each package is ready

```bash
ros2 pkg list | grep                   # all 8 packages appear
ros2 interface show interfaces/msg/LaneInfo
ros2 pkg executables perception        # lists both detector nodes
ros2 pkg executables control
ros2 pkg executables hardware
ros2 run perception lane_detector_node # starts and idles; stop with Ctrl+C
```

### 6.3 Verify the GUI works (needed before the Gazebo step)

```bash
gz sim -v 4        # Gazebo window should open
rviz2              # RViz window should open
```

### 6.4 Readiness checklist

| Package | Builds | Appears in `ros2 pkg list` | Executables listed | Notes |
|---|---|---|---|---|
| `interfaces` | [ ] | [ ] | n/a | `ros2 interface show` works |
| `description` | [ ] | [ ] | n/a | |
| `gazebo` | [ ] | [ ] | n/a | |
| `perception` | [ ] | [ ] | [ ] | 2 nodes |
| `localization` | [ ] | [ ] | [ ] | 1 node |
| `control` | [ ] | [ ] | [ ] | 2 nodes |
| `hardware` | [ ] | [ ] | [ ] | 5 nodes |
| `bringup` | [ ] | [ ] | n/a | |
| `amr_kinematics` | [ ] | [ ] | n/a | Imports from Python; unit tests pass |

### 6.5 Running the simulation

```bash
ros2 launch gazebo sim.launch.py task:=1
ros2 launch gazebo sim.launch.py task:=2
```

Task 2 starts in the right lane, changes to the left when the first obstacle is
detected, and changes back when the next obstacle blocks the left lane. Lane
changes use a continuous quintic S-curve; the simulator loads the node settings
from `gazebo/config/sim_params.yaml`. The longer trajectory, angular speed and
acceleration limits, and speed reduction near lane edges keep the manoeuvre
gentle and leave clearance for the robot body. It holds a 0.30 m lateral clearance while alongside an obstacle, then settles
into the destination lane.
The lane-speed floor avoids crawling during that settle, while a separate
lane-change heading gain returns the robot to straight-ahead orientation.
After the quintic lane-change path completes, the controller resumes lane
tracking with heading correction. `lane_center_offset_factor` in either node
parameter file sets the desired robot offset as a signed fraction of lane
width (positive is left, negative is right); `0.0` targets the lane center.

---

## 7. System architecture

Topic names are the contract between packages. Keep them identical in simulation and on hardware so algorithm packages never change.

| Node | Subscribes | Publishes |
|---|---|---|
| `lane_detector_node` | `/camera/image_raw` (`sensor_msgs/Image`) | `/lane_info` (`interfaces/LaneInfo`) |
| `obstacle_detector_node` | `/ultrasonic/range` (`sensor_msgs/Range`) | `/obstacle_info` (`interfaces/ObstacleInfo`) |
| `localization_node` | `/odom` (`nav_msgs/Odometry`), `/imu/data` (`sensor_msgs/Imu`) | `/state/pose` (`geometry_msgs/PoseStamped`) |
| `mission_manager_node` | `/lane_info`, `/obstacle_info`, `/lane_change_active` | `/target_lane` (`std_msgs/Int8`: 0 = right, 1 = left) |
| `lane_controller_node` | `/lane_info`, `/odom`, `/target_lane` | `/cmd_vel` (`geometry_msgs/Twist`), `/lane_change_active` (`std_msgs/Bool`) |

Hardware-only nodes (`hardware`) publish `/camera/image_raw`, `/ultrasonic/range`, `/imu/data`, `/odom` and subscribe to `/cmd_vel`. In simulation, `ros_gz_bridge` provides these same topics.

Lane-change requests are accepted only when the current lane and the requested
adjacent lane have confident detections. The mission manager latches each
obstacle until several clear readings arrive and the robot has moved 2.2 m from
the switch, avoiding repeated lane toggles while the obstacle remains nearby.
During ordinary lane following, speed tapers near the lane boundary based on
the configured lane width, robot width, and clearance margin.

### Simulation sensor notes

- Gazebo has no ultrasonic sensor. Model it as a narrow-field `gpu_lidar`/`lidar` clipped to the real sensor's range and beam angle, and convert to `sensor_msgs/Range`.
- Odometry and encoder-like joint states come from the `DiffDrive` system plugin.
- IMU and camera use the standard Gazebo sensor plugins, bridged with `ros_gz_bridge`.

---

## 8. Simulation vs hardware

| | Simulation | Hardware |
|---|---|---|
| Sensor/actuator source | Gazebo + `ros_gz_bridge` | `hardware` nodes |
| Launch | `sim_task*.launch.py` | `hw_task*.launch.py` |
| Algorithms (`perception`, `localization`, `control`) | Same code | Same code |
| Parameters | `gazebo/config/sim_params.yaml` | `bringup/config/params.yaml` |

---

## 9. Team subsystem mapping

| Subsystem | Package(s) |
|---|---|
| Robot modelling and simulation | `description`, `gazebo` |
| ROS 2 software architecture | `bringup`, `interfaces` |
| Perception and sensing | `perception` |
| State estimation | `localization` |
| Control system design | `control` |
| Hardware integration | `hardware` |
| Testing and validation | `scripts/`, tests in each package |
| Documentation and reporting | `docs/`, `README.md` |

The Team Responsibility Sheet goes in `docs/team_responsibility_sheet.md`.

---

## 10. Git workflow and conventions

- **The repository stays private until the submission deadline** and is made public at submission. The public link goes in the technical report.
- One branch per feature or subsystem (`feature/lane-detector`, `feature/pid-control`), merged through pull requests.
- Do not commit `build/`, `install/`, `log/`, rosbags, or large videos.
- Only one person edits shared interface files (`interfaces`, `params.yaml` structure) at a time. Announce changes to the team.
- Python code follows PEP 8. Run `colcon test` for lint checks.
- Node names, file names, and executable names use `snake_case`; class names use `CamelCase`.

---

## 11. Deliverables checklist

- [ ] Technical report (`docs/report/`)
- [ ] ROS 2 packages, including simulation worlds and launch files
- [ ] MATLAB/Simulink files (`matlab/`, optional, earns bonus marks)
- [ ] This README, with accurate run instructions
- [ ] Public GitHub link inside the report (repository public at submission)
- [ ] Project video, 5 to 10 minutes: robot, simulation, ROS 2 architecture, hardware, both tasks, observations
- [ ] Team Responsibility Sheet (`docs/team_responsibility_sheet.md`)
- [ ] Submitted in Week 15

---

## 12. Open decisions

These have not been decided yet and affect later steps.

| Decision | Affects |
|---|---|
| Processing unit (Raspberry Pi, Jetson Nano, Arduino + laptop, other) | `hardware` libraries, whether an ARM image is needed |
| Camera type (USB, Pi camera, other) | Camera driver node, simulated camera resolution/frame rate |
| MATLAB/Simulink bonus: attempt or not | Whether to keep the `matlab/` folder |
| Container GUI forwarding confirmed working | Gazebo/RViz usage |
| Final topic names and message fields | All node interfaces |

---

## Next step

Build the Gazebo world and robot model: the 10 m track with 40 cm lanes of black tape, the two obstacles at 4 m (right lane) and 8 m (left lane), a differential-drive robot with camera, IMU, and a simulated ultrasonic sensor, and the `ros_gz_bridge` configuration.