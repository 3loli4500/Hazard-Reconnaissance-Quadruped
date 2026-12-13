# HRQ — Hazard Reconnaissance Quadruped

A simulated Unitree Go2 that an operator drives remotely with a DualSense controller. It streams
camera video, detects surface hazards such as landmines, and refuses to walk onto them in any
direction.
Built on ROS 2 Jazzy and Gazebo Harmonic, with a modular, robot-agnostic design.

> Status: in development. See the [milestones](docs/milestones/) and the [changelog](CHANGELOG.md).

## Documents
- [Business requirements (BRD)](docs/brd.md): the problem, scope and success criteria (KPIs)
- [System requirements (SyRS)](docs/syrs.md): architecture, interfaces and testable requirements
- [Milestones](docs/milestones/): how each milestone is executed
- [Decision log](docs/decisions.md) · [Licenses](docs/licenses.md) · [Test reports](docs/test_reports/)

## Milestones
| Milestone | Release | Gate |
|---|---|---|
| M1 Foundation: fork, sim, DualSense, camera | v0.1.0 | Robot walks on joystick, video live |
| M2 World: real-elevation terrain, hazards, test route | v0.2.0 | |
| M3 Detection: auto-labelled data, YOLO detector | v0.3.0 | Alerts fire on simulated hazards |
| M4 Hazard list and safety stop in every direction | v0.4.0 | |
| M5 Operator view, packaging, acceptance | v1.0.0 | Acceptance against KPIs |

## Quick start (native, Ubuntu 24.04 + ROS 2 Jazzy)
```bash
cd ~/HRQ_ws
source /opt/ros/jazzy/setup.bash
git lfs pull                                 # meshes, textures and the detection model
vcs import src/external < hrq.repos
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
ros2 launch hrq_bringup hrq.launch.py robot:=go2_sim
```
Connect a DualSense (USB or Bluetooth). After about 30 s the robot stands: hold **R1** and use
the left stick to move, the right stick to turn. **Circle** is the emergency stop, **Options**
resets it. Add `enable_devview:=true` for the Foxglove developer view (`ws://localhost:8766`), where
`/hrq/detections/image` shows the boxes around detected hazards. The robot won't walk towards a mine it
has seen, in any direction; `/hrq/safety/status` shows when it is blocked. All launch arguments are in
[`hrq_bringup`](src/hrq_bringup/README.md).

Architecture diagram and results are added as milestones complete.
