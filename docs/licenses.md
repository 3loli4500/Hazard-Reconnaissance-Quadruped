# Dependency licenses (SYS-ENV-07)

Record every dependency **before** adopting it. Flag copyleft licenses (GPL, AGPL) to the systems engineer.

| Dependency | Used for | License | Copyleft? | Checked on | Notes |
|---|---|---|---|---|---|
| ROS 2 Jazzy core packages | Framework | Apache-2.0 / BSD | No | | |
| Gazebo Harmonic | Simulator | Apache-2.0 | No | | |
| khaledgabr77/unitree_go2_ros2 (fork 3loli4500/unitree_go2_ros2) | Go2 description, simulation launch, foot-contact bridge | No LICENSE file in the repository; `unitree_application` declares BSD, `unitree_go2_description` and `unitree_go2_sim` declare "TODO". The Go2 URDF comes from unitreerobotics/unitree_ros (BSD-3-Clause) | No | 2026-12-11 | Unclear terms for the description and sim packages; used unmodified through the fork (D-012) |
| CHAMP (`champ`, `champ_base`, `champ_msgs`, vendored in the fork) | Walking controller | BSD-3-Clause (`champ/include/champ/LICENSE`, package.xml: BSD) | No | 2026-12-11 | |
| teleop_twist_joy, joy | Teleoperation | BSD | No | | |
| gz_ros2_control, ros2_control, ros2_controllers | Joint control in Gazebo (used by the fork) | Apache-2.0 | No | 2026-12-11 | |
| foxglove_bridge (`ros-jazzy-foxglove-bridge`) | Developer view: serves ROS topics to the Foxglove app (D-018) | MIT (package.xml) | No | 2026-12-11 | The Foxglove app itself is an external developer tool, not shipped with HRQ |
| robot_localization | EKF odometry (used by the fork) | BSD-3-Clause | No | 2026-12-11 | |
| realsense2_description | D455 camera model (used by the fork) | Apache-2.0 | No | 2026-12-11 | |
| gazebo_terrain_generator | Terrain generation (tool only, not shipped) | TBD (check in M2) | | | Map tile terms checked separately |
| Ultralytics YOLO | Detection backend | AGPL-3.0 | **Yes** | | Accepted for PoC (D-008); isolated behind backend interface |
