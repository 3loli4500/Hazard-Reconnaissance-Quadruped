# Dependency licenses (SYS-ENV-07)

Record every dependency **before** adopting it. Flag copyleft licenses (GPL, AGPL) to the systems engineer.

| Dependency | Used for | License | Copyleft? | Checked on | Notes |
|---|---|---|---|---|---|
| ROS 2 Jazzy core packages | Framework | Apache-2.0 / BSD | No | | |
| Gazebo Harmonic | Simulator | Apache-2.0 | No | | |
| khaledgabr77/unitree_go2_ros2 (fork) | Go2 simulation | TBD (check in M1 T2) | | | |
| CHAMP | Walking controller | TBD (check in M1 T2) | | | |
| teleop_twist_joy, joy | Teleoperation | BSD | No | | |
| gazebo_terrain_generator | Terrain generation (tool only, not shipped) | TBD (check in M2) | | | Map tile terms checked separately |
| Ultralytics YOLO | Detection backend | AGPL-3.0 | **Yes** | | Accepted for PoC (D-008); isolated behind backend interface |
