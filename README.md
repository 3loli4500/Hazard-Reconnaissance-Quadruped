# HRQ: Hazard Reconnaissance Quadruped

A simulated Unitree Go2 that an operator drives from a distance with a DualSense controller. Its camera finds
surface hazards such as landmines, and the robot refuses to walk onto them in any direction. Built on ROS 2
Jazzy and Gazebo Harmonic, for any robot and any terrain.

![The operator screen: the robot walks at a mine and is blocked 1.5 m before it](docs/images/operator.gif)

## Quick start with Docker
Needs Ubuntu 24.04, an NVIDIA GPU with its driver, [Docker](https://docs.docker.com/engine/install/ubuntu/),
the [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)
and Git LFS (`sudo apt install git-lfs`). The image needs about 20 GB of disk space while it is built.

```bash
git lfs install
git clone https://github.com/3loli4500/hrq.git && cd hrq
docker compose -f docker/compose.yaml up
```
The first start builds the image, which takes about 20 minutes. Then the simulator window opens, and about 35 s later the robot stands and the
operator screen is at <http://localhost:8090>. Ctrl+C stops everything.

Launch arguments go into `HRQ_ARGS`:
```bash
HRQ_ARGS="robot:=rover_sim max_speed:=0.4" docker compose -f docker/compose.yaml up
```

## Drive
Connect a DualSense (USB or Bluetooth).

| Control | Action |
|---|---|
| Hold **R1** | enable driving; let go to stop |
| Left stick | walk forward, backward and sideways |
| Right stick | turn |
| **Circle** | emergency stop |
| **Options** | reset the emergency stop |

The banner on the operator screen says what the robot allows:

| Banner | Meaning |
|---|---|
| CLEAR | walking is allowed |
| BLOCKED | a hazard is in the way, 1.5 m ahead or less; turn or walk away |
| NO HAZARD DATA | the detector or the position is missing, so walking is blocked |
| E-STOP | everything is stopped until the reset |
| LINK LOST | the screen gets no answer from the robot |

To watch on a tablet in the same network, add `operator_address:=0.0.0.0` and open
`http://<this computer's address>:8090`. There is no password, and the screen can only watch, not drive.

## Choose the robot, world and speed
| Argument | Default | Example |
|---|---|---|
| `robot` | `go2_sim` | `robot:=rover_sim`, a four-wheeled rover |
| `world` | `hrq_terrain` | `world:=<name>` of a world you made |
| `max_speed` | 0.3 m/s | `max_speed:=0.4`, up to the limit tested for the robot |
| `headless` | `false` | `headless:=true`: no simulator window |
| `enable_devview` | `false` | `enable_devview:=true`: developer view |

All arguments are in [hrq_bringup](src/hrq_bringup/README.md). To add your own:
[a robot](docs/adding_a_robot.md) needs a profile and its 3D model; [a world](docs/adding_a_world.md) needs its
elevation data and one command. Neither needs a change in the packages that detect, map and protect.

## How it works
```mermaid
flowchart LR
  pad[DualSense] --> teleop[hrq_teleop]
  teleop -- speed, e-stop --> safety[hrq_safety]
  safety -- allowed speed --> robot[robot in Gazebo<br/>hrq_sim, hrq_worlds]
  robot -- camera --> perception[hrq_perception]
  perception -- detections --> mapping[hrq_mapping]
  robot -- depth, position --> mapping
  mapping -- hazard list --> safety
  robot -- position --> safety
  perception -- video with boxes --> operator[hrq_operator]
  mapping -- alerts --> operator
  safety -- safety state --> operator
  operator --> browser[tablet or browser]
```
- Every speed command passes `hrq_safety`. It can't be switched off.
- The packages talk only through ROS 2 topics. Everything about one robot is in its profile
  (`hrq_bringup/config/robots/`) and in `hrq_sim`.
- The robot's position is the simulator's true position. **This is for the simulation only**: a real robot would
  use accurate GNSS (D-044).

| Package | What it does |
|---|---|
| `hrq_bringup` | starts the system; robot profiles; developer view |
| `hrq_sim`, `hrq_worlds` | the robots and the worlds in Gazebo |
| `hrq_teleop` | controller to speed commands; emergency stop |
| `hrq_perception` | finds hazards in the video (YOLO, on the GPU or the CPU) |
| `hrq_mapping` | list of confirmed hazards and their positions |
| `hrq_safety` | decides which speed reaches the robot |
| `hrq_operator` | the operator screen |
| `hrq_tools` | makes worlds, trains the detector, runs the checks |
| `hrq_interfaces` | message definitions |

**Two views.** The operator screen is for the person driving: video, safety state, alerts. The developer view
(`enable_devview:=true`, then connect Foxglove to `ws://localhost:8766`) shows every topic, frame and log.

## Results
Measured in simulation on one computer (RTX 4060 laptop). The full [acceptance report](docs/test_reports/acceptance.md)
has the evidence and the known limits.

| KPI | Target | Result |
|---|---|---|
| Safety stop | all 10 approaches to mines blocked | **10 of 10**, forward, backward and sideways |
| Any robot | no code change in detection, mapping and safety | **0 lines** for a wheeled rover; both robots pass in two worlds |
| Alert time | 1.5 s at most | **0.97 s** |
| Longest video gap | 2 s at most | **0.15 s** over the whole test route |
| Hazards found on the test route | 85% (over 3 runs) | 30 of 30 in each of two runs; the 3-run test is deferred |
| False alerts on the test route | 2 per run (over 3 runs) | 1 in each of two runs; the 3-run test is deferred |

**Good to know:** this is a proof of concept, not a demining tool. A mine the camera never saw can't be avoided, and
the Go2 can fall on long slopes of 7 degrees or more.

## Install without Docker
Ubuntu 24.04 with [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html) (desktop and `ros-dev-tools`).
```bash
git lfs install
git clone https://github.com/3loli4500/hrq.git && cd hrq
source /opt/ros/jazzy/setup.bash
vcs import src/external < hrq.repos
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
ros2 run hrq_perception setup_gpu.sh          # optional: detector on the GPU (needs CUDA 12)
ros2 launch hrq_bringup hrq.launch.py
```

## Documents
- [Business requirements (BRD)](docs/brd.md): the problem, scope and success criteria (KPIs)
- [System requirements (SyRS)](docs/syrs.md): architecture, interfaces and testable requirements
- [Milestones](docs/milestones/): how each milestone is executed
- [Adding a robot](docs/adding_a_robot.md) · [Adding a world](docs/adding_a_world.md)
- [Decision log](docs/decisions.md) · [Licenses](docs/licenses.md) · [Test reports](docs/test_reports/) · [Changelog](CHANGELOG.md)

## Milestones
| Milestone | Release | Gate |
|---|---|---|
| M1 Foundation: fork, sim, DualSense, camera | v0.1.0 | Robot walks on joystick, video live |
| M2 World: real-elevation terrain, hazards, test route | v0.2.0 | |
| M3 Detection: auto-labelled data, YOLO detector | v0.3.0 | Alerts fire on simulated hazards |
| M4 Hazard list and safety stop in every direction | v0.4.0 | |
| M5 Operator view, packaging, acceptance | v1.0.0 | Acceptance against KPIs |
