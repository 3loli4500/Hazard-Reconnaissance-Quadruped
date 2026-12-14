# Changelog

All notable changes are documented here. Format: [Keep a Changelog](https://keepachangelog.com/en/1.1.0/);
versions follow [Semantic Versioning](https://semver.org/). Each milestone is one minor release.

## [Unreleased]

## [1.0.0] - 2026-12-14
M5 Operator view and delivery: a screen made for the person driving, any robot in any world, and a start with
one command. Evidence in [docs/test_reports/M5.md](docs/test_reports/M5.md) and the
[acceptance report](docs/test_reports/acceptance.md).

### Features
- `hrq_operator`: web page with live video, the safety state and hazard alerts with sound, at
  `http://localhost:8090`. `operator_address:=0.0.0.0` lets a tablet on the network watch. It can only watch,
  not drive (D-045) [SYS-OPV-01 to SYS-OPV-05, SYS-VID-02].
- The page shows the plain camera when the detector stops [SYS-OPV-01, SYS-VID-01].
- Any robot: the robot profile names how its robot starts. New second robot, a four-wheeled rover:
  `robot:=rover_sim` (D-048) [SYS-MOD-04, SYS-MOD-05].
- Any world: `make_world.py` makes a world with rocks, mines and a test route from an elevation file, with one
  command. Every world has its own files (D-049) [SYS-MOD-12].
- `max_speed:=<m/s>` sets the top speed, up to the limit tested for the robot (D-048) [SYS-TEL-04].
- `system_check.py` checks the whole running system with any robot in any world [SYS-MOD-04, SYS-MOD-05].
- Docker: `docker compose -f docker/compose.yaml up` starts the full demo [SYS-ENV-03].
- README: a picture of the DualSense with the used buttons marked, how long the Docker build takes, and four demo
  clips (D-051) [SYS-ENV-03, SYS-ENV-06].

### Changed
- New detector `hrq_hazards_v2`, trained with more rocks, a score threshold of 0.7 and 12 sightings before a
  hazard is listed. On the test route: 1 false alert instead of 13, and still all 30 hazards (D-046, D-047)
  [SYS-DET-02, SYS-DET-03, SYS-MAP-03].
- The files of a world moved to `hrq_worlds/config/worlds/<world>/`. The map tools take `--world <name>`
  instead of file names [SYS-MOD-12].
- `hrq_sim` declares the packages that the upstream simulation uses without declaring them. Before, a clean install
  built, but the robot did not start [SYS-ENV-04].
- Code documentation follows the Google style, checked in CI (D-050).

### Docs
- New README, guides for [adding a robot](docs/adding_a_robot.md) and [adding a world](docs/adding_a_world.md)
  [SYS-ENV-04, SYS-MOD-11].
- Acceptance report with every requirement and KPI, and a shot list for the demo video [SYS-CM-05, BR-11].
- Decisions D-045 to D-050.

### Known limitations
- The Go2 can fall on long slopes of 7 degrees or more, and fell by itself in 1 of 10 starts (#23). Its tested top
  speed is 0.4 m/s.
- A mine the camera never saw is not on the list, so the robot can still back or sidestep onto it.
- The safety filter does not notice when the emergency-stop signal itself is missing (#11).
- KPI-1 to KPI-3 are not measured, and there is no hazard map or mobility report (D-043).

## [0.4.0] - 2026-12-13
M4 Hazard list and safety stop: when a mine is detected its position goes on a list, and the robot
won't walk towards any listed mine, whichever way it is driven. All 10 test approaches were blocked.
Evidence in [docs/test_reports/M4.md](docs/test_reports/M4.md).

### Features
- `hrq_mapping`: C++ node that turns detections and depth into a list of hazard positions. A spot is
  listed after 3 sightings within 5 m and stays on the list until a restart
  [SYS-MAP-01, SYS-MAP-02, SYS-MAP-03].
- `hrq_safety`: walking is blocked when a listed hazard is within 1.5 m and 30 degrees either side of
  the direction of travel: forward, backward, sideways or diagonal. Turning and walking away stay
  allowed [SYS-SAF-01, SYS-SAF-02].
- Walking is also blocked when the hazard list or the robot position is missing for 2 s, or the
  position is invalid [SYS-SAF-03, SYS-PRF-07].
- `/hrq/safety/status` reports BLOCKED and STALE, and the nearest listed hazard [SYS-SAF-04].
- The hazard list starts with the system. `enable_mapping:=false` or `enable_perception:=false` turns
  hazard blocking off, with a warning [SYS-MOD-07].
- Robot profiles have a new key, `topics.pose`: the robot position. It is the simulator's true pose
  **for the simulation only; a real robot will use GNSS** (D-044) [SYS-MOD-03].
- The robot walks more smoothly: its body, and so its camera, shakes about 40% less. It no longer
  steps over 3 cm ledges. `robot.gait_file` in the robot profile picks the walk (D-042)
  [SYS-SIM-01, SYS-MOD-03, SYS-MOD-09]. Measurements in
  [docs/test_reports/gait.md](docs/test_reports/gait.md).

### Docs
- M4 is cut to the hazard list and the safety stop. The hazard map, route driver, mobility report and
  the measurements for KPI-1 to KPI-3 are deferred until the project is extended (D-043).
- Decisions D-042 to D-044.

### Known limitations
- The detector takes some rocks for mines: 2 of the 5 hazards listed in the first test run were rocks.
  The robot won't walk at them until a restart.
- A mine the camera never saw is not on the list, so the robot can still back or sidestep onto it.
- The stop at 1.5 m relies on an accurate position. A real robot needs accurate GNSS (RTK) and a
  heading source.
- A missing e-stop signal is still treated as "not pressed" (#11).

## [0.3.0] - 2026-12-12
M3 Detection: a hazard detector that reads any camera topic, and a model trained on images captured
and labelled automatically from our own simulation. It finds 94 to 99% of each hazard type within
its working range. Evidence in [docs/test_reports/M3.md](docs/test_reports/M3.md).

### Features
- `hrq_perception`: C++ detector node with swappable backends; the first one runs YOLO models with
  ONNX Runtime, on the GPU if it works and else on the CPU. Publishes boxes and an annotated image
  [SYS-DET-01, SYS-DET-02, SYS-DET-03, SYS-DET-04, SYS-MOD-06, SYS-ENV-05].
- Our own model `hrq_hazards_v1`, shipped in the repository through Git LFS [SYS-DET-03, BR-12].
- The detector starts with the system; `enable_perception:=false` turns it off and
  `detector_device` picks the GPU or CPU [SYS-MOD-07].
- Dataset tools: `capture_dataset.py` captures and labels images in the simulation, and
  `dataset_report.py` checks them (2,500 images) [BR-12].
- Model tools: `train.py`, `export_model.py` and `score_model.py`, which reports results per hazard
  type and distance [BR-12].

### Fixes
- Robot profile values now reach the safety filter and the detector; they were silently ignored
  since M1 [SYS-MOD-03, SYS-MOD-04].
- The camera sits in front of the robot's head, so the robot is no longer in the image
  [SYS-SIM-05].
- The developer view uses its own port, 8766, and says so when the port is taken [SYS-OPV-06].

### Docs
- Dataset card (`docs/dataset.md`) and model card (`docs/model_card.md`); decisions D-037 to D-041.

### Known limitations
- Never scored on a walk: the run along the test route is in the backlog (#27, D-041), and so is the
  check on real mine photos (#28).
- Anti-personnel mines are only detected up to about 3 m, and beyond 8 m about half of the larger
  hazards are missed.
- The model only knows this simulation. It says nothing about real mines.
- The robot does not stop for detected hazards yet (M4).
- The trained model is under AGPL-3.0 (`docs/licenses.md`).

## [0.2.0] - 2026-12-12
M2 World: a 50 m x 50 m world from real elevation data with three terrain zones and rocks over
the whole map, 30 hazards and 16 distractors from one ground-truth file, and a checked test
route past every hazard. Evidence in [docs/test_reports/M2.md](docs/test_reports/M2.md).

### Features
- `hrq_worlds` is a data-only package with a Gazebo resource-path hook; world `hrq_terrain` from
  the provisional UKrine terrain (SRTM elevation), cropped to 50 m x 50 m, CC0 ground texture
  [SYS-SIM-02].
- `hrq.launch.py world:=<name>`: the world catalogue gives the spawn point and ground height, the
  robot profile the standing height (`world:=upstream` keeps the M1 world) [SYS-SIM-02, SYS-MOD-03].
- Terrain tools: `terrain_report.py`, `import_terrain.py` (crop, re-centre, spawn search) and
  `ground_check.py`; `sim_rate.py` for the real-time factor [SYS-SIM-02, SYS-PRF-06].
- Zones in `zones.yaml`: flat, rolling and a steep 22 deg artificial embankment; 80 in-house
  rocks spread evenly over the whole map; `build_zone_models.py` and `zone_report.py`
  [SYS-SIM-02].
- Hazards and distractors: in-house meshes at real size (anti-tank and anti-personnel style
  mines, UXO shells, cans, three-part bottles, tyres, rocks) with colour variants;
  `hazards.yaml` as the single ground truth, one static model per id in the world;
  `layout_objects.py`, `build_objects.py` and `hazard_check.py` (also against the running
  simulation) [SYS-SIM-03].
- Test route `test_route.yaml` (296 m, all 30 hazards passed once at 2.5 m and in view, all zones,
  beside the embankment); `plan_route.py` and `route_check.py` with a map image [SYS-SIM-04].

### Fixes
- `hrq.launch.py` sets the Gazebo model path itself, so a shell sourced before `hrq_worlds` was
  built still finds the world [SYS-SIM-02].
- `terrain_report` size limits follow the world size (now 40 to 75 m) [SYS-SIM-02].

### Docs
- Requirement changes: SYS-SIM-02 and BR-03 now ask for a ~50 m world with 3 zones and rocks
  over the whole world (D-027, D-031, D-032); new ROS nodes are C++, non-node tools Python
  (SYS-ENV-02, D-028).
- Decisions D-019 to D-036; texture and elevation licences in `docs/licenses.md` [SYS-ENV-07].
- The route driver and the mobility report move to M4 (D-034, D-036) [SYS-SIM-04, SYS-SIM-06].

### Known limitations
- Provisional terrain with no natural slope above 20 deg; the embankment stands in (#21, D-024).
- The robot sometimes falls on gentle slopes (twice in M2's check drives) (#23).
- No mobility report and no route driver yet (M4, D-034, D-036).
- After a teleport, a grey shape attached to the robot can appear in front of the camera
  (diagnostic teleports only; not seen when walking).

## [0.1.0] - 2026-12-11
M1 Foundation: the simulated Go2 walks in Gazebo under DualSense control through the HRQ safety
filter, and the RGB-D camera streams into ROS 2. Gate 1 passed; evidence in
[docs/test_reports/M1.md](docs/test_reports/M1.md).

### Features
- Ten ROS 2 packages under `src/` with READMEs; custom messages `Hazard`, `HazardArray`,
  `SafetyStatus` (CLEAR, BLOCKED, ESTOP, STALE) in `hrq_interfaces` [SYS-MOD-01, SYS-MOD-02, SYS-MOD-10].
- Go2 simulation from the project fork pinned in `hrq.repos` (CHAMP vendored) [SYS-SIM-01, SYS-MOD-09].
- `hrq_sim`: RGB-D camera overlay on the unchanged upstream model, 640x480 at 20 Hz, raw, depth,
  camera_info and compressed streams; wraps the upstream launch [SYS-SIM-05, SYS-VID-02, SYS-PRF-01].
- `hrq_teleop`: DualSense mapping (R1 deadman, left stick move, right stick turn, Circle e-stop,
  Options reset; USB and Bluetooth) and a C++ latched e-stop node [SYS-TEL-01, SYS-TEL-03, SYS-ENV-06].
- `hrq_safety`: C++ safety filter between teleop and the robot: pass-through, e-stop, 0.5 s
  command timeout, re-arm only after a neutral stick, status on `/hrq/safety/status`
  [SYS-TEL-02, SYS-TEL-03, SYS-PRF-04, SYS-PRF-05].
- `hrq_bringup`: robot profile `go2_sim.yaml` with every robot-specific value, profile loader
  with validation, one-command launch `hrq.launch.py` with `enable_*` switches and localhost
  discovery by default [SYS-MOD-03, SYS-MOD-07, SYS-MOD-08].
- Read-only Foxglove developer view (`enable_devview:=true`, layout in `hrq_bringup/devview/`)
  [SYS-OPV-06].
- `hrq_tools`: `check_motion.py`, `topic_rate.py`, `teleop_latency.py` checks [SYS-SIM-01,
  SYS-PRF-01, SYS-PRF-04, SYS-PRF-05].

### Fixes
- `check_motion` waits until subscribers have matched before driving; drives through the safety
  filter were cut short by DDS discovery [SYS-SIM-01].
- Robot profile path escaped in the `hrq_bringup` package description [SYS-MOD-10].

### Docs
- Project documents (BRD, SyRS, milestones, decision log), CI workflow, PR template, Git LFS rules.
- Requirement changes: STALE state in `SafetyStatus` [SYS-SAF-03]; C++ for safety- and
  timing-critical nodes [SYS-ENV-02]; the safety filter is always on [SYS-MOD-07].
- Decisions D-009 to D-018; dependency licences in `docs/licenses.md` [SYS-ENV-07].
- README quick start; Bluetooth notes in `hrq_teleop` [SYS-ENV-04, SYS-TEL-01].

### Known limitations
- CHAMP odometry under-reports distance by about 35 % (#9); camera image shakes while walking (#10).
- Missing e-stop signal is treated as "not pressed" (#11, M4).
- Developer view has no point cloud (#12).
