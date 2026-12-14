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
| gazebo_terrain_generator (commit `dedcccc`, in `~/tools/`) | Terrain generation (tool only, not shipped) | BSD-3-Clause | No | 2026-12-11 | Run locally; its output goes to `~/hrq_data/terrain_raw/` (D-019) |
| Mapbox Terrain-DEM v1 (via the generator, free Mapbox token) | Elevation for the terrain heightmap | Mapbox terms of service; underlying elevation is SRTM (NASA/USGS, public domain) up to zoom 13 | No | 2026-12-11 | Only the derived 16-bit heightmap is committed (D-019). Attribution: "Elevation: SRTM (NASA/USGS) via Mapbox Terrain-DEM" |
| ambientCG Ground037 (1K JPG colour and NormalGL, re-encoded) | Ground texture of the terrain (`hrq_worlds/models/hrq_terrain/materials/textures/ground_*.jpg`) | CC0 1.0 | Yes (in the repository, Git LFS) | 2026-12-12 | No attribution required; source ambientcg.com |
| ambientCG Rock030 (1K JPG colour and NormalGL, re-encoded) | Rock texture (`hrq_worlds/models/<world>_rocks/materials/textures/rock_*.jpg`) | CC0 1.0 | Yes (in the repository, Git LFS) | 2026-12-12 | No attribution required; source ambientcg.com |
| Satellite imagery tiles (Google default, Mapbox, Esri in the generator) | Terrain texture preview (`aerial.png`) | Provider terms; redistribution not allowed | n/a | 2026-12-11 | **Never committed** (D-019); the committed world uses a plain or CC0 ground texture |
| Ultralytics YOLO (with PyTorch, BSD-3-Clause) | Trains and exports the detection model, offline only | AGPL-3.0 | **Yes** | 2026-12-12 | Accepted for the PoC (D-008). Not part of the running system since D-037: the robot runs the exported `.onnx` file. Ultralytics states that models trained with it are covered by AGPL-3.0 too |
| `hrq_hazards_v2.onnx`, our trained model (`hrq_perception/models/`) | Hazard detection | AGPL-3.0 (from Ultralytics, which trained it) | **Yes** | 2026-12-12 | In the repository (Git LFS). Accepted for the PoC (D-008, D-040); retrain with other software before any commercial use |
| ONNX Runtime 1.24.3 (`ros-jazzy-onnxruntime-vendor`; GPU build from its GitHub releases) | Runs the detection model in `hrq_perception` | MIT (vendor package: Apache-2.0) | No | 2026-12-12 | The GPU build is downloaded by `setup_gpu.sh`, never committed |
| NVIDIA cuDNN 9 and CUDA 12 runtime | GPU inference (optional) | NVIDIA proprietary licences | No | 2026-12-12 | Downloaded by `setup_gpu.sh`, the Docker build or the user; never committed |
| Photo of the DualSense controller by Chris Woodrich (Wikimedia Commons), with our marks | Picture of the controls in the README (`docs/images/dualsense.jpg`) | CC BY-SA 4.0 | Share-alike, for this picture only | 2026-12-14 | Credited in the README; the marked picture keeps the same licence |
| OpenCV 4.6, `cv_bridge`, `vision_msgs` | Image handling and detection messages | Apache-2.0 / BSD | No | 2026-12-12 | Ubuntu and ROS packages |
| Boost 1.83 (Beast, Asio), nlohmann-json 3.11 | Web server and JSON of the operator screen (`hrq_operator`) | BSL-1.0 / MIT | No | 2026-12-13 | Ubuntu packages |
