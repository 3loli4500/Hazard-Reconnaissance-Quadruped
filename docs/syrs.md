# System Requirements Specification: Hazard Reconnaissance Quadruped (HRQ)

Dec 9, 2026 · @ali

## Introduction

This SyRS turns the 14 business requirements of the HRQ BRD into testable system requirements, and fixes three rules for the build: the system is modular, it lives in a GitHub repository, and every major step ends in a versioned, tagged release. The next document, the milestone execution specification, will describe how each milestone is built against these requirements.

**Reference document:** [BRD](brd.md), version 0.1 (with the hazard map, BR-05, deferred to the extension, D-043).

**Requirement conventions**

- "Shall" marks a mandatory requirement; "should" marks a goal that is not tested for acceptance.
- Every requirement has a unique ID with a prefix for its area, for example SYS-DET-02 for the second detection requirement.
- Every requirement traces to at least one BRD requirement (BR-xx) and names how it is verified: **T** test, **D** demonstration, **I** inspection, **A** analysis.
- Requirement IDs are never reused. A removed requirement is marked "Deleted" and keeps its ID. A requirement marked **Deferred** waits until the project is extended and is not tested in this phase.

| Prefix | Area |
| --- | --- |
| SYS-SIM | Simulation and world |
| SYS-TEL | Teleoperation |
| SYS-VID | Video |
| SYS-DET | Hazard detection |
| SYS-MAP | Hazard mapping |
| SYS-SAF | Safety |
| SYS-OPV | Operator view |
| SYS-PRF | Performance |
| SYS-MOD | Modularity and extensibility |
| SYS-CM | Configuration management and version control |
| SYS-ENV | Environment and deployment |

## System architecture

The system is two chains that meet at the safety filter: a control chain from the joystick to the robot, and a perception chain from the camera to a list of confirmed hazards.

```mermaid
flowchart LR
  J[Joystick<br/>DualSense] --> T[hrq_teleop<br/>enable, e-stop]
  T -->|/hrq/cmd_vel_teleop| S[hrq_safety<br/>blocks motion<br/>towards hazards]
  S -->|/cmd_vel| C[CHAMP<br/>walking control]
  C --> G[hrq_sim Go2<br/>RGB-D camera]
  G -->|image| P[hrq_perception<br/>YOLO backend]
  P -->|/hrq/detections| M[hrq_mapping<br/>hazard list]
  M -->|/hrq/hazards| S
  M -->|/hrq/hazards| O[hrq_operator<br/>operator web UI]
  P -->|annotated video| O
  S -->|safety status| O
  classDef robot stroke-dasharray: 5 4;
  class C,G robot;
```
Dashed boxes are robot-specific and change per robot profile.

The hazard list also reads depth images and the robot's position to place each hazard, and the safety filter reads the same position; those inputs are left out of the drawing for clarity and listed under interface requirements. Only the dashed boxes change when the system moves to another robot.

## Modular decomposition

The system is split into ten ROS 2 packages, and only two of them may contain anything specific to the Unitree Go2. Everything else is robot-agnostic and talks to the robot only through standard ROS 2 topics and parameters. Upstream code (the Go2 simulation package and the CHAMP walking controller) is used through a project fork on GitHub, pinned by commit; it is never copied into this repository.

| Package | Responsibility | Robot-specific |
| --- | --- | --- |
| `hrq_interfaces` | Custom message definitions, only where no standard message fits (the hazard list) | No |
| `hrq_worlds` | Terrain from real elevation data, terrain zones, hazard models and the fixed test route | No |
| `hrq_sim` | Starts Gazebo, spawns the robot, adds the camera to the upstream robot model, and connects Gazebo to ROS 2 | Yes |
| `hrq_teleop` | DualSense joystick configuration and the emergency-stop button mapping | No |
| `hrq_perception` | Hazard detector node with a swappable detection backend | No |
| `hrq_mapping` | Turns detections into a list of confirmed hazards with positions (the full map is deferred, D-043) | No |
| `hrq_safety` | Safety filter that blocks motion toward a confirmed hazard, in every direction | No |
| `hrq_operator` | Operator web interface, separate from the developer view: annotated video, safety state and alerts in any browser on the network | No |
| `hrq_bringup` | Launch files, one configuration profile per robot, and the developer view layouts | Yes |
| `hrq_tools` | Data capture, automatic labeling, model training, route driving and KPI evaluation scripts | No |

**Upstream dependencies** (pinned by commit in a `hrq.repos` file): the project fork of khaledgabr77/unitree\_go2\_ros2 and the CHAMP controller it uses, plus standard Jazzy packages such as `joy`, `teleop_twist_joy`, `ros_gz_bridge`, `vision_msgs` and `foxglove_bridge`.

## Interface requirements

Packages shall exchange data only through the topics below. Topic names shown are defaults: every name shall be set by parameter or remapping, never hard-coded. Project topics live under the `/hrq` namespace; robot topics keep their standard ROS 2 names.

| Topic | Message type | Publisher | Subscribers | Minimum rate |
| --- | --- | --- | --- | --- |
| `/joy` | `sensor_msgs/Joy` | `joy` node | `teleop_twist_joy`, `hrq_teleop` | 20 Hz |
| `/hrq/cmd_vel_teleop` | `geometry_msgs/Twist` | `teleop_twist_joy` | `hrq_safety` | 20 Hz while driving |
| `/hrq/estop` | `std_msgs/Bool` | `hrq_teleop` | `hrq_safety` | On change |
| `/cmd_vel` | `geometry_msgs/Twist` | `hrq_safety` | CHAMP controller | 20 Hz while driving |
| `/camera/image_raw` | `sensor_msgs/Image` | `hrq_sim` (Gazebo bridge) | `hrq_perception` | 15 Hz |
| `/camera/depth/image_raw` | `sensor_msgs/Image` | `hrq_sim` (Gazebo bridge) | `hrq_mapping` | 15 Hz |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | `hrq_sim` | `hrq_perception`, `hrq_mapping` | 15 Hz |
| Robot position: `topics.pose` in the robot profile (`/odom/ground_truth` in the simulation) | `nav_msgs/Odometry` | `hrq_sim` (simulator's true pose); **GNSS with a heading source on a real robot** | `hrq_mapping`, `hrq_safety` | 30 Hz |
| `/tf_static`, `/tf` | TF2 | `hrq_sim`, CHAMP | `hrq_mapping` (camera mount only) | Once |
| `/hrq/detections` | `vision_msgs/Detection2DArray` | `hrq_perception` | `hrq_mapping` | 5 Hz |
| `/hrq/detections/image` | `sensor_msgs/Image` (annotated) | `hrq_perception` | Operator view | 5 Hz |
| `/hrq/hazards` | `hrq_interfaces/HazardArray` | `hrq_mapping` | `hrq_safety`, operator view | 2 Hz |
| `/hrq/hazards/markers` | `visualization_msgs/MarkerArray` | Deferred (SYS-MAP-04) | | |
| `/hrq/safety/status` | `hrq_interfaces/SafetyStatus` | `hrq_safety` | Operator view | 2 Hz and on change |

**Custom messages** (the only two, in `hrq_interfaces`):

- `Hazard`: ID, class name, position in the frame of the robot position topic, confidence, number of observations, first and last seen time
- `SafetyStatus`: state (clear, blocked, emergency stop, stale: hazard data missing, see SYS-SAF-03), ID and distance of the nearest hazard

**Coordinate frames:** `map`, `odom`, `base_link` and `camera_link`, following ROS REP 105. Hazard positions use the frame of the robot position topic.

**Robot position:** in the simulation it is the simulator's true pose, because the robot's own estimate (`/odom`) reports about 35% too little distance (#9). **This is for the simulation only: a real robot will use GNSS**, published as `nav_msgs/Odometry` and named by `topics.pose` in its profile; no code changes. The 1.5 m safety stop needs accurate GNSS (RTK, a few centimetres; plain GNSS is off by metres) and a heading source (D-044).

## Functional requirements

The system has 31 functional requirements across seven subsystems. A hazard is only acted on (alert, map entry, safety block) once it is **confirmed** by repeated observation, which is how the system meets the false-alert limit in KPI-2.

### Simulation and world

| ID | Requirement | Traces to | Verify |
| --- | --- | --- | --- |
| SYS-SIM-01 | The system shall simulate the Unitree Go2 in Gazebo Harmonic, walking under the CHAMP controller | BR-01, BR-03 | D |
| SYS-SIM-02 | The world shall be generated from real-world elevation data (gazebo\_terrain\_generator), cover about 50 m by 50 m (D-031) and contain at least 3 terrain zones (flat, rolling hills, steep slope) with rocks scattered over the whole world (D-032) | BR-03 | I |
| SYS-SIM-03 | The world shall contain at least 10 surface hazard models along the test route, with their true positions stored in a machine-readable file | BR-03, BR-05 | I |
| SYS-SIM-04 | The test route shall be an ordered list of waypoints that visits every zone and passes every hazard | BR-03, BR-08 | I |
| SYS-SIM-05 | The robot shall carry a forward-facing RGB-D camera, added through an overlay without editing upstream files | BR-02, BR-05, BR-09 | I |
| SYS-SIM-06 | **Deferred (D-043).** The system shall record a pass or fail result for each terrain zone, with the failure mode described | BR-08 | T |

### Teleoperation

| ID | Requirement | Traces to | Verify |
| --- | --- | --- | --- |
| SYS-TEL-01 | Joystick input shall command forward and backward speed, sideways speed and turning rate | BR-01 | D |
| SYS-TEL-02 | The robot shall move only while the operator holds an enable button | BR-01 | T |
| SYS-TEL-03 | A dedicated emergency-stop button shall stop all motion and stay stopped until a separate reset button is pressed | BR-06 | T |
| SYS-TEL-04 | The operator shall set the robot's top speed with a launch argument, up to the limit tested for that robot (D-048) | BR-01, BR-09 | T |

### Video

| ID | Requirement | Traces to | Verify |
| --- | --- | --- | --- |
| SYS-VID-01 | The camera stream shall reach the operator view with no gap longer than 2 seconds during the test route | BR-02 | T |
| SYS-VID-02 | The video shall also be published in compressed form, so the operator view can run on a separate computer | BR-02, BR-09 | D |

### Hazard detection

| ID | Requirement | Traces to | Verify |
| --- | --- | --- | --- |
| SYS-DET-01 | The detector shall process camera frames and publish each detection with class, confidence and bounding box | BR-04 | T |
| SYS-DET-02 | The confidence threshold shall be set by parameter | BR-04 | I |
| SYS-DET-03 | The detection backend and model file shall be chosen by parameter, behind a common backend interface | BR-09, BR-12 | I |
| SYS-DET-04 | The detector shall publish an annotated image showing boxes and labels | BR-04, BR-07 | D |
| SYS-DET-05 | `hrq_tools` shall include a script that evaluates the detection model on a public dataset of real landmine images and writes a results report | BR-13 | T |

### Hazard mapping

| ID | Requirement | Traces to | Verify |
| --- | --- | --- | --- |
| SYS-MAP-01 | The hazard list shall estimate each detection's 3D position from depth, camera parameters, the camera mount and the robot's position, and use only detections within a set distance (default 5 m) | BR-06 | T |
| SYS-MAP-02 | Detections closer than a set distance (default 0.75 m) shall be merged into one hazard, whatever their class | BR-06 | T |
| SYS-MAP-03 | A hazard shall be confirmed only after a set number of observations (default 12, D-046), and shall then stay on the list until a restart | BR-04, BR-06 | T |
| SYS-MAP-04 | **Deferred (D-043).** Confirmed hazards shall be shown as map markers with their ID | BR-05, BR-07 | D |
| SYS-MAP-05 | **Deferred (D-043).** The hazard list shall be exported to a CSV file with map coordinates at the end of a run | BR-05 | T |

### Safety

| ID | Requirement | Traces to | Verify |
| --- | --- | --- | --- |
| SYS-SAF-01 | Walking shall be blocked when a confirmed hazard is within 1.5 m of the robot and within 30 degrees either side of the direction it is being driven: forward, backward, sideways or diagonal | BR-06 | T |
| SYS-SAF-02 | While blocked, turning and walking in any direction that does not lead toward a hazard shall remain allowed | BR-06 | T |
| SYS-SAF-03 | If the hazard list or the robot's position stops arriving for 2 seconds, walking shall be blocked in every direction until it resumes. This and SYS-SAF-01 are off when the detector or the hazard list is switched off at launch | BR-06 | T |
| SYS-SAF-04 | The safety node shall publish its state and the nearest hazard's distance | BR-06, BR-07 | T |

### Operator view

| ID | Requirement | Traces to | Verify |
| --- | --- | --- | --- |
| SYS-OPV-01 | One operator screen shall show annotated video, alerts and safety status (the hazard map is deferred, D-043) | BR-07 | D |
| SYS-OPV-02 | A newly confirmed hazard shall raise a visible alert on the operator screen | BR-04, BR-07 | D |
| SYS-OPV-03 | The operator view layout shall be stored in the repository and load without manual setup | BR-07, BR-10 | I |
| SYS-OPV-04 | The operator view shall connect over the network, so it can run on a separate computer | BR-01 | D |
| SYS-OPV-05 | The operator view shall be a purpose-built interface separate from the developer view, showing only what the operator needs to drive and decide, with no raw topics or debug data | BR-07 | D |
| SYS-OPV-06 | A developer view (Foxglove or RViz layout stored in the repository) shall show all topics, frames, raw and depth images and logs for debugging | BR-07, BR-10 | D |

## Performance requirements

Performance is measured on the project workstation with all nodes and the simulation running together. Latencies are wall-clock times. Requirements SYS-PRF-08 to SYS-PRF-10 restate the BRD's KPIs as system-level acceptance tests; only SYS-PRF-10 is tested in this phase (D-043).

| ID | Requirement | Target | Traces to | Verify |
| --- | --- | --- | --- | --- |
| SYS-PRF-01 | Camera image rate delivered to ROS 2 | At least 15 Hz at 640 by 480 | BR-02 | T |
| SYS-PRF-02 | Detector processing rate | At least 5 Hz | BR-04 | T |
| SYS-PRF-03 | Time from a hazard fully entering the camera view to the operator alert | No more than 1.5 s | BR-04 | T |
| SYS-PRF-04 | Time from joystick input to velocity command on `/cmd_vel` | No more than 200 ms | BR-01 | T |
| SYS-PRF-05 | Emergency stop: time from button press to zero velocity on `/cmd_vel` | No more than 100 ms | BR-06 | T |
| SYS-PRF-06 | Simulation speed (real-time factor) with the camera and all nodes running | At least 0.5 | BR-03 | T |
| SYS-PRF-07 | Hazard data freshness at the safety node in normal operation | Updates at least every 0.5 s | BR-06 | T |
| SYS-PRF-08 | **Deferred (D-043).** Detection rate and false alerts on the test route | KPI-1 and KPI-2 | BR-04 | T |
| SYS-PRF-09 | **Deferred (D-043).** Hazard map position accuracy | KPI-3 | BR-05 | T |
| SYS-PRF-10 | Safety stop reliability | KPI-4 | BR-06 | T |

## Modularity and extensibility requirements

The test of modularity is simple: a new robot, a new detection model or a new subsystem can be added without editing code in the existing packages. SYS-MOD-04 and SYS-MOD-05 prove it for KPI-5.

| ID | Requirement | Traces to | Verify |
| --- | --- | --- | --- |
| SYS-MOD-01 | Each subsystem shall be its own ROS 2 package that builds and passes its tests on its own | BR-09 | T |
| SYS-MOD-02 | Packages shall communicate only through ROS 2 topics, services and parameters; the only shared code dependency is `hrq_interfaces` | BR-09 | I |
| SYS-MOD-03 | Robot-specific values (topic names, frame names, camera mounting, speed limits) shall exist only in `hrq_sim` and in robot profile files in `hrq_bringup` | BR-09 | I |
| SYS-MOD-04 | Adding a robot shall need only a new robot profile and launch arguments, with zero code changes in `hrq_teleop`, `hrq_perception`, `hrq_mapping` and `hrq_safety` | BR-09 | T |
| SYS-MOD-05 | The system shall run with a second robot profile that uses different topic names and camera parameters | BR-09 | D |
| SYS-MOD-06 | A new detection backend shall be added as one new class that implements the backend interface, with no change to the detector node | BR-09, BR-12 | I |
| SYS-MOD-07 | Each subsystem except the safety filter shall be switchable on or off by launch argument, and the rest shall keep working (for example teleoperation and video without detection). The safety filter always runs, so every motion command passes the emergency stop (D-017) | BR-09 | T |
| SYS-MOD-08 | Every tunable value shall be a parameter with its default in a YAML file; no tunable numbers in code | BR-09 | I |
| SYS-MOD-09 | Upstream packages shall be used through a project fork pinned by commit; changes go in this repository as overlays or wrappers where possible, otherwise on a dedicated fork branch recorded in docs/decisions.md | BR-09 | I |
| SYS-MOD-10 | Every package shall have a README listing its purpose, topics and parameters | BR-10 | I |
| SYS-MOD-11 | The repository shall include a step-by-step guide to adding a new robot | BR-09, BR-11 | I |
| SYS-MOD-12 | Adding a world shall need only its elevation data and one command, with zero code changes; existing worlds stay as they are (D-049) | BR-03, BR-09 | T |

## Configuration management and version control

All work lives in one GitHub repository, and every milestone ends in a tagged, released version, so each major step can be checked out, rerun and compared later. The `main` branch always builds and is never committed to directly.

### Requirements

| ID | Requirement | Traces to | Verify |
| --- | --- | --- | --- |
| SYS-CM-01 | All source code, configuration, worlds and documentation shall live in one GitHub repository named `hrq` | BR-10, BR-11 | I |
| SYS-CM-02 | The `main` branch shall be protected: changes reach it only through pull requests that pass CI | BR-10 | I |
| SYS-CM-03 | Each milestone shall be built on its own branch named `m<number>-<name>`, for example `m1-foundation` | BR-11 | I |
| SYS-CM-04 | Commit messages shall follow the Conventional Commits format and name the requirement IDs they implement, for example `feat(safety): block forward motion near hazards [SYS-SAF-01]` | BR-11 | I |
| SYS-CM-05 | Each milestone shall end with: the pull request merged, CI passing, an annotated version tag, a GitHub Release with notes, `CHANGELOG.md` updated and the traceability matrix updated | BR-11 | I |
| SYS-CM-06 | Versions shall follow semantic versioning, with the tags listed in the milestone table below | BR-11 | I |
| SYS-CM-07 | A GitHub Actions workflow shall build every package and run all tests and linters in a ROS 2 Jazzy container on every pull request and every push to `main` | BR-10 | T |
| SYS-CM-08 | Large binary files (meshes, model weights) shall be stored with Git LFS or as release assets; datasets shall never be committed and shall be fetched by script | BR-10 | I |
| SYS-CM-09 | Build output, fetched upstream code and secrets shall be excluded by `.gitignore` | BR-10 | I |
| SYS-CM-10 | The BRD and this SyRS shall be exported to `docs/` as Markdown and versioned with the code; a requirements change shall be its own commit | BR-11 | I |
| SYS-CM-11 | Work items shall be tracked as GitHub Issues, labeled by subsystem and assigned to a GitHub Milestone matching the project milestone | BR-11 | I |

### Milestone versions

| Milestone | Branch | Tag | Gate |
| --- | --- | --- | --- |
| M1 Foundation | `m1-foundation` | `v0.1.0` | Gate 1: robot walks on joystick, video live |
| M2 World | `m2-world` | `v0.2.0` | None |
| M3 Detection | `m3-detection` | `v0.3.0` | Gate 2: alerts fire on simulated hazards |
| M4 Map and safety | `m4-map-safety` | `v0.4.0` | None |
| M5 Operator view and delivery | `m5-deliver` | `v1.0.0` | Gate 3: acceptance review against KPIs |

Fixes between milestones are released as patch versions, for example `v0.3.1`.

### Repository layout

```
hrq/
├── .github/
│   ├── workflows/ci.yml
│   └── pull_request_template.md   # asks for requirement IDs and test evidence
├── docker/                        # Dockerfile and compose file
├── docs/                          # BRD, SyRS, traceability, architecture, adding a robot
├── src/
│   ├── hrq_interfaces/
│   ├── hrq_worlds/
│   ├── hrq_sim/
│   ├── hrq_teleop/
│   ├── hrq_perception/
│   ├── hrq_mapping/
│   ├── hrq_safety/
│   ├── hrq_bringup/
│   ├── hrq_tools/
│   └── external/                  # upstream code fetched from hrq.repos, git-ignored
├── hrq.repos                      # pinned upstream dependencies
├── CHANGELOG.md
├── LICENSE
└── README.md
```

## Environment and deployment requirements

The reference platform is Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic, packaged in Docker so the demo runs the same way on any suitable machine.

| ID | Requirement | Traces to | Verify |
| --- | --- | --- | --- |
| SYS-ENV-01 | The system shall run on Ubuntu 24.04 LTS with ROS 2 Jazzy and Gazebo Harmonic | BR-10 | I |
| SYS-ENV-02 | Every new ROS node shall be written in C++, including the safety- and timing-critical ones (for example the emergency stop and the safety filter); code that is not a ROS node (tools, scripts, launch files) in Python when that meets its performance needs (D-015, D-028) | BR-10 | I |
| SYS-ENV-03 | A Docker image with GPU access (NVIDIA Container Toolkit) and a display shall start the full demo with one command | BR-10 | T |
| SYS-ENV-04 | The system shall also run natively, without Docker, by following the README | BR-10 | D |
| SYS-ENV-05 | The detector shall use an NVIDIA GPU when one is present and fall back to the CPU, at a lower rate, when not | BR-10 | T |
| SYS-ENV-06 | A Sony DualSense controller (USB or Bluetooth) shall be the reference controller; any other controller supported by the Linux joystick driver shall work through its own mapping file | BR-01 | I |
| SYS-ENV-07 | The license of every dependency shall be recorded in `docs/licenses.md` before it is adopted | BR-09 | I |

**License note:** the Ultralytics YOLO library is licensed under AGPL-3.0. It is accepted for this proof of concept, but it stays behind the detection backend interface (SYS-DET-03), so a permissively licensed backend can replace it before any commercial use.

## Verification and traceability

Every BRD requirement except the deferred BR-05, BR-08 and BR-14 maps to at least one system requirement, a verification method and the milestone that delivers it. At the end of each milestone, the test evidence (logs, screenshots, KPI scores) is saved in `docs/test_reports/` and this matrix is updated in the same release (SYS-CM-05).

| BRD requirement | System requirements | KPI | Milestone | Status |
| --- | --- | --- | --- | --- |
| BR-01 Joystick control | SYS-SIM-01, SYS-TEL-01, SYS-TEL-02, SYS-TEL-04, SYS-OPV-04, SYS-PRF-04, SYS-ENV-06 | Test route completed | M1 | v0.1.0: SIM-01, TEL-01, TEL-02, PRF-04, ENV-06 verified. v1.0.0: TEL-04 verified (Go2 up to 0.4 m/s, rover 0.6 m/s). OPV-04, the page on a second device, not checked: accepted (D-051) |
| BR-02 Live video | SYS-SIM-05, SYS-VID-01, SYS-VID-02, SYS-PRF-01 | Test route completed | M1 | v0.1.0: SIM-05, VID-02, PRF-01 verified (20 Hz). v1.0.0: VID-01 verified (longest gap 0.15 s on the test route) |
| BR-03 Terrain world | SYS-SIM-01 to SYS-SIM-04, SYS-MOD-12, SYS-PRF-06 | None | M2 | v0.2.0: SIM-01 (on the terrain), SIM-02 (50 m world, 3 zones, rocks over the whole map; the steep zone is an artificial embankment, #21), SIM-03 (30 hazards, 16 distractors), SIM-04 (route checked), PRF-06 (RTF 0.86 to 1.00) verified. v1.0.0: MOD-12 verified |
| BR-04 Hazard alerts | SYS-DET-01, SYS-DET-02, SYS-DET-04, SYS-MAP-03, SYS-OPV-02, SYS-PRF-02, SYS-PRF-03, SYS-PRF-08 | KPI-1, KPI-2 | M3 (detector), M4 (hazard list), M5 (alerts) | v0.3.0: DET-01, DET-02, DET-04, PRF-02 (14.9 Hz GPU, 12.6 Hz CPU) verified. v0.4.0: MAP-03 verified. v1.0.0: OPV-02, PRF-03 verified (0.97 s at most). Deferred: PRF-08, KPI-1, KPI-2 (D-043) |
| BR-05 Hazard map | SYS-SIM-03, SYS-SIM-05, SYS-MAP-04, SYS-MAP-05, SYS-PRF-09 | KPI-3 | Extension | Deferred (D-043); the hazard positions it needs exist since v0.4.0 (SYS-MAP-01 to SYS-MAP-03) |
| BR-06 Safety stop | SYS-TEL-03, SYS-MAP-01 to SYS-MAP-03, SYS-SAF-01 to SYS-SAF-04, SYS-PRF-05, SYS-PRF-07, SYS-PRF-10 | KPI-4 | M1 (emergency stop), M4 | v0.1.0: TEL-03, PRF-05 verified. v0.4.0: MAP-01 to MAP-03, SAF-01 to SAF-04, PRF-07, PRF-10 verified; KPI-4 met, 10 of 10 approaches blocked. Open: #11 (missing emergency-stop signal) |
| BR-07 Operator view | SYS-DET-04, SYS-SAF-04, SYS-OPV-01 to SYS-OPV-06 | None | M5 | v0.1.0: OPV-06 developer view done. v0.4.0: SAF-04 verified. v1.0.0: DET-04, OPV-01 to OPV-03, OPV-05 verified. OPV-04, the page on a second device, not checked: accepted (D-051) |
| BR-08 Mobility report | SYS-SIM-04, SYS-SIM-06 | None | M2 (route), extension (mobility report) | v0.2.0: SIM-04 verified. Deferred: SIM-06 (D-043) |
| BR-09 Platform independence | SYS-SIM-05, SYS-VID-02, SYS-DET-03, SYS-MOD-01 to SYS-MOD-09, SYS-MOD-11, SYS-MOD-12, SYS-ENV-07 | KPI-5 | M1 (structure), M5 (second profile) | v0.1.0: SIM-05, VID-02, MOD-01 to MOD-03, MOD-07 to MOD-09, ENV-07 verified. v0.3.0: DET-03, MOD-06 verified. v1.0.0: MOD-04, MOD-05, MOD-11, MOD-12 verified; KPI-5 met |
| BR-10 Easy setup | SYS-OPV-03, SYS-MOD-10, SYS-CM-01, SYS-CM-02, SYS-CM-07 to SYS-CM-09, SYS-ENV-01 to SYS-ENV-05 | KPI-6 | M1 (CI), M5 (Docker) | v0.1.0: CM-01, CM-07 to CM-09, MOD-10, ENV-01, ENV-02, ENV-04 done; CM-02 partly (D-011). v0.3.0: ENV-05 verified. v1.0.0: ENV-03, OPV-03 verified. KPI-6, the timed setup, not measured: accepted (D-051) |
| BR-11 Delivery package | SYS-CM-03 to SYS-CM-06, SYS-CM-10, SYS-CM-11, SYS-MOD-11 | KPI-7 | Every milestone | v0.1.0 to v0.4.0: CM-03 to CM-06, CM-10, CM-11 met for M1 to M4. v1.0.0: MOD-11 met, demo clips recorded (D-051) |
| BR-12 Simulation-trained model | SYS-DET-03, SYS-MOD-06 | KPI-1 | M3 | v0.3.0: DET-03, MOD-06 verified; our model finds 94 to 99% per class within working range and beats the stock model on the test images. Deferred: the same over a whole walk (D-043, #27) |
| BR-13 Real-image evaluation | SYS-DET-05 | None | M5, if time allows (D-041) | Backlog (#28) |
| BR-14 Physical robot | None, deferred | None | Future phase | Deferred |

## Open questions

These must be closed before or during M1; none of them blocks starting the work.

- [x] Which license does the HRQ repository itself use (for example Apache-2.0 or MIT), given the AGPL-3.0 detection backend? *Deferred while HRQ is a proof of concept (D-009).*
- [x] Is the GitHub repository public (portfolio use) or private (customer confidentiality)? *Private (D-009).*
- [ ] What license does khaledgabr77/unitree\_go2\_ros2 use, and which commit is pinned in `hrq.repos`?
- [ ] Controller decided: Sony DualSense. The button mapping for enable, emergency stop and reset is fixed in M1 from live /joy readings.
- [x] Which second robot profile proves KPI-5: the Go2 with a different camera and topic names (cheaper), or a second CHAMP robot model? *Neither: a simple four-wheeled rover with its own camera and topic names (D-048).*
- [ ] Are the hazard models built in-house or taken from free model libraries, and what are their licenses?
- [ ] The stock Go2 front camera is not a depth camera. Which sensor gives hazard positions on real hardware (LiDAR projection or an added stereo camera)? This affects a future phase only.
