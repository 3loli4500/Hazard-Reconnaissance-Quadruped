# hrq_tools

Data capture, automatic labelling, model training, route driving and KPI evaluation scripts.

| For | Scripts |
|---|---|
| Making a world | `make_world.py` runs them all: `import_terrain.py`, `build_zone_models.py`, `layout_objects.py`, `build_objects.py`, `plan_route.py` |
| Checking a world | `terrain_report.py`, `zone_report.py`, `hazard_check.py`, `route_check.py` |
| Checking the running system | `system_check.py` (everything, any robot, any world), `check_motion.py`, `ground_check.py`, `topic_rate.py`, `sim_rate.py`, `teleop_latency.py` |
| Training the detector | `capture_dataset.py`, `dataset_report.py`, `train.py`, `export_model.py`, `score_model.py` |

The map tools work on one world: `--world <name>`, or `-p world:=<name>` for the ones that are ROS nodes. The
default is `hrq_terrain`. `hrq_tools/world_files.py` derives every file path from the name (D-049). Below,
`<world>/` stands for `hrq_worlds/config/worlds/<world>/`.

The route driver and the scripts for KPI-1 to KPI-3 are deferred until the project is extended (D-043).

Language (D-028): new ROS nodes are C++. Tools that need no ROS topics, such as
`layout_objects.py`, `build_objects.py`, `hazard_check.py`, `plan_route.py` and `route_check.py`,
are plain Python command-line tools: `argparse` plus a YAML file in `config/`, still started
with `ros2 run`. The older Python tool nodes stay as they are.

## Topics
Defaults from the SyRS "Interface requirements". Every name is a parameter or a remap.

Scripts list their own topics and arguments in `--help`.

## Scripts

### `make_world.py` (SYS-MOD-12)
Plain CLI. Makes a complete new world from elevation data by running the map tools in order: terrain, rocks,
embankment, mines and other objects, test route. It works in a temporary folder and copies the result into
`hrq_worlds` only when everything worked. If the objects or the route don't fit, it tries the next layout seed,
8 at most. Exit code 0 = world written. The guide is [docs/adding_a_world.md](../../docs/adding_a_world.md).

```bash
ros2 run hrq_tools make_world.py --terrain <zip> --name <world> --worlds-dir $PWD/src/hrq_worlds \
  [--center <x> <y>] [--seed <n>]
```

### `system_check.py` (SYS-MOD-04, SYS-MOD-05, SYS-MOD-12)
Plain CLI. Checks the whole running system with any robot in any world. It drives along the world's test route,
through the safety filter like the controller, and checks that the robot stands, moves and sends video to the
detector. Then it walks at the first 2 mines: each must be on the hazard list and block the robot in time, and
walking away must stay allowed. Exit code 0 = PASS. Logic is in `hrq_tools/driving.py` (no ROS, unit tested).

```bash
ros2 launch hrq_bringup hrq.launch.py robot:=<robot> world:=<world> headless:=true enable_joy:=false
ros2 run hrq_tools system_check.py --robot-profile src/hrq_bringup/config/robots/<robot>.yaml --world <world>
```
Add `max_speed:=0.4` and `--speed 0.4` to test another speed. Limits and times are in
`config/system_check.yaml`, with comments.

| Topic | Direction | Type |
|---|---|---|
| `/hrq/cmd_vel_teleop` | publishes | geometry_msgs/Twist |
| `topics.pose` of the profile | subscribes | nav_msgs/Odometry |
| `/hrq/detections` | subscribes | vision_msgs/Detection2DArray |
| `/hrq/hazards` | subscribes | hrq_interfaces/HazardArray |
| `/hrq/safety/status` | subscribes | hrq_interfaces/SafetyStatus |

### `check_motion.py` (SYS-SIM-01)
Waits until odometry, a valid clock and `min_subscribers` matched subscribers on the command topic
exist (a new publisher is matched 0.2 to 2 s after start; commands sent earlier are dropped), then
publishes a forward velocity for a fixed time and checks that odometry moved more than a threshold. Exit code
0 = pass, 1 = fail or timeout. Decision logic is in `hrq_tools/motion_check.py` (no ROS, unit
tested). When the safety filter runs, point `cmd_vel_topic` at its input (`/hrq/cmd_vel_teleop`),
because the filter owns `/cmd_vel`. Use a clear path: a robot pushing against an obstacle fails.

```bash
ros2 run hrq_tools check_motion.py --ros-args \
  --params-file $(ros2 pkg prefix hrq_tools)/share/hrq_tools/config/check_motion.yaml \
  -p use_sim_time:=true
```

| Topic (default) | Direction | Type |
|---|---|---|
| `/cmd_vel` | publishes | geometry_msgs/Twist |
| `/odom` | subscribes | nav_msgs/Odometry |

### `topic_rate.py` (SYS-PRF-01 and later rate checks)
Measures a topic's message rate over a window and checks it against a minimum. It subscribes
without deserialising, so large images are counted accurately (`ros2 topic hz` undercounts them).
Exit code 0 = pass, 1 = fail. Rate logic is in `hrq_tools/rate.py` (no ROS, unit tested).

```bash
ros2 run hrq_tools topic_rate.py --ros-args \
  --params-file $(ros2 pkg prefix hrq_tools)/share/hrq_tools/config/topic_rate.yaml \
  -p topic:=/camera/image_raw -p msg_type:=sensor_msgs/msg/Image -p min_rate_hz:=15.0
```

`config/topic_rate.yaml`: `topic`, `msg_type`, `window_s` (10.0 s), `min_rate_hz` (15.0),
`first_message_timeout_s` (10.0 s), `reliability` (`reliable` or `best_effort`), `qos_depth` (5).

### `teleop_latency.py` (SYS-PRF-04, SYS-PRF-05)
Measures the control chain end to end by injecting `sensor_msgs/Joy` messages, so run the teleop
launch with `enable_joy:=false` (no real controller) and the safety filter. Each trial:
1. reset the e-stop and re-arm the filter (enable button with a neutral stick), then idle;
2. **drive**: enable button + full forward stick; time until `cmd_topic` carries forward speed
   above `moving_epsilon` (SYS-PRF-04, limit `max_drive_latency_ms`);
3. **e-stop** while driving; time until `cmd_topic` is zero (SYS-PRF-05, limit `max_estop_latency_ms`).

It reports min, median and max per measurement and passes only when every trial responded and the
**max** is within the limit. Exit code 0 = pass, 1 = fail. Statistics are in
`hrq_tools/latency.py` (no ROS, unit tested). Wall-clock timing; the sim clock is not used.

```bash
ros2 run hrq_tools teleop_latency.py --ros-args \
  --params-file $(ros2 pkg prefix hrq_tools)/share/hrq_tools/config/teleop_latency.yaml
```

| Topic (default) | Direction | Type |
|---|---|---|
| `/joy` | publishes | sensor_msgs/Joy |
| `/cmd_vel` | subscribes | geometry_msgs/Twist |

`config/teleop_latency.yaml`: `joy_topic`, `cmd_topic`, `joy_buttons` (13) and `joy_axes` (6) (the
shape of the injected message), `enable_button` (5), `forward_axis` (1), `estop_button` (1),
`reset_button` (9) (must match `hrq_teleop/config/dualsense.yaml`), `trials` (20),
`max_drive_latency_ms` (200), `max_estop_latency_ms` (100), `moving_epsilon` (0.01 m/s),
`publish_rate_hz` (20), `response_timeout_s` (2.0), `discovery_wait_s` (2.0).

### `terrain_report.py` (SYS-SIM-02)
Reads a gazebo_terrain_generator result (`.zip` or unpacked folder: a `.world` file with an
inline `<heightmap>` and its 16-bit PNG) and reports the extent, metres per pixel, bit depth,
elevation range, slope percentiles and the share of flat, rolling and steep ground. Exit code
0 = 16-bit, both sides within the extent limits and every slope class above its minimum share;
1 otherwise. No ROS topics. Logic in `hrq_tools/terrain.py` (no ROS, unit tested); `zone_report.py` reuses it
for per-zone slopes.

```bash
ros2 run hrq_tools terrain_report.py --ros-args \
  --params-file $(ros2 pkg prefix hrq_tools)/share/hrq_tools/config/terrain_report.yaml \
  -p terrain:=$HOME/hrq_data/terrain_raw/<name>.zip
```

`config/terrain_report.yaml`: `terrain` (path), `flat_max_deg` (5), `rolling_max_deg` (15),
`steep_min_deg` (20), `required_bit_depth` (16), `min_extent_m` (75), `max_extent_m` (150),
`min_flat_share` (0.10), `min_rolling_share` (0.10), `min_steep_share` (0.03).

### `import_terrain.py` (SYS-SIM-02)
Turns a gazebo_terrain_generator result into the terrain of the world `name`. It writes into the
`hrq_worlds` source folder:

- `models/<name>/model.sdf`, `model.config`, `materials/textures/height_map.png`. The
  collision `<pose>` and the visual `<pos>` get the same offset, because DART and the renderer
  each read only one of them. The importer refuses input where they differ.
- `worlds/<name>.sdf`: the terrain plus the systems the robot needs.
- `config/worlds/<name>.yaml`: the world catalogue entry, with the spawn point (the flattest
  patch near the origin) and the ground height there.

It copies only the heightmap: never the satellite texture or the buildings (D-019, D-020). The
CC0 ground texture must already be in the model folder. The world also includes the models
`<name>_rocks` and `<name>_embankment`, so run `build_zone_models.py` next. No ROS topics. Exit code 0 = files
written. Logic is in `hrq_tools/terrain.py` and `hrq_tools/terrain_model.py` (no ROS, unit
tested). Commit the written files.

```bash
ros2 run hrq_tools import_terrain.py --ros-args \
  --params-file $(ros2 pkg prefix hrq_tools)/share/hrq_tools/config/import_terrain.yaml \
  -p terrain:=$HOME/hrq_data/terrain_raw/<name>.zip -p worlds_dir:=$PWD/src/hrq_worlds
```

`config/import_terrain.yaml`:
- `terrain` and `worlds_dir`: paths.
- `name`: `hrq_terrain`.
- `diffuse` and `normal`: texture paths inside the model folder.
- `texture_size_m`: 4.
- `step_size_s`: 0.001.
- `spawn_radius_m` (10), `spawn_search_m` (180), `spawn_step_m` (5) and `spawn_yaw` (0).
- `spawn_center_x` and `spawn_center_y` (0): where to search for the spawn point.
- `crop_size_m` (0 = whole terrain), `crop_center_x` and `crop_center_y` (0): crop a square from
  the terrain, in the generator's frame.
- `crop_pixels` (257): heightmap side after resampling; Gazebo needs 2^n + 1.

With a crop, the square's centre becomes the world origin, with the ground at z = 0 there. The
geographic origin moves with it.

### `build_zone_models.py` (SYS-SIM-02)
Builds the terrain-zone models from `<world>/zones.yaml` and writes them into the
`hrq_worlds` source folder:

- `models/<world>_rocks/`: seeded low-poly rock meshes, plus one static model holding every rock.
  The rocks (the `rocks:` block of `zones.yaml`) are spread evenly over the whole map by
  best-candidate sampling, clear of the spawn point (read from the world catalogue) and the
  embankment. Each rock rests on the heightmap and is partly buried.
- `models/<world>_embankment/`: the steep zone's earth embankment. Its faces reach below the lowest
  ground underneath, so no gap shows on sloping ground.

The same seed gives the same rocks. No ROS topics. Logic is in `hrq_tools/zones.py` and
`hrq_tools/meshes.py` (no ROS, unit tested).

```bash
ros2 run hrq_tools build_zone_models.py --ros-args \
  --params-file $(ros2 pkg prefix hrq_tools)/share/hrq_tools/config/build_zone_models.yaml \
  -p worlds_dir:=$PWD/src/hrq_worlds
```

`config/build_zone_models.yaml`:
- `worlds_dir` (path) and `world` (`hrq_terrain`).
- `rock_subdivisions` (2), `rock_roughness` (0.25), `rock_flatness` (0.6): rock shape.
- Texture paths, and `ground_texture_m` (4).

### `zone_report.py` (SYS-SIM-02)
Checks every zone in `zones.yaml` against its criteria:

- flat and rolling zones: the mean slope of the heightmap inside the polygon;
- the steep zone: the slope of the embankment's ramp faces, read from its mesh;
- the rocks: at least `count` of them, and every `coverage_cell_m` square cell of the map holds
  at least `min_per_cell` (D-032).

It also prints each zone's ground slope (mean, p90, max) and area. Exit code 0 = every zone
passes, all three kinds are present and the rocks cover the map.

```bash
ros2 run hrq_tools zone_report.py --ros-args \
  --params-file $(ros2 pkg prefix hrq_tools)/share/hrq_tools/config/zone_report.yaml \
  -p worlds_dir:=$(ros2 pkg prefix hrq_worlds)/share/hrq_worlds
```

`config/zone_report.yaml`:
- `worlds_dir` (path) and `world` (`hrq_terrain`).
- `max_walkable_face_deg` (60): faces steeper than this count as walls and are ignored.

### `layout_objects.py` (SYS-SIM-03)
Plain CLI. Writes a starting `<world>/hazards.yaml`: the hazards and distractors spread
evenly over the whole map by seeded best-candidate sampling (D-033). Hazards are placed first,
then the distractors around them. Every spot keeps the placement rules of `build_objects.yaml`.
Colour variants are used in turn, and yaw and burial are random within the configured ranges.
The file is the ground truth from then on; re-run this only for a fresh layout. Exit code 1 (and
nothing written) if the objects do not fit.

```bash
ros2 run hrq_tools layout_objects.py --worlds-dir $PWD/src/hrq_worlds [--world <name>] [--config <yaml>]
```

`config/layout_objects.yaml`:
- `seed` (11) and `candidates` (60, spots tried per object; more gives a more even spread).
- `hazards` and `distractors`: count per class (10 + 10 + 10; 5 cans, 5 bottles, 3 tyres,
  3 rocks).
- `buried`: `[min, max]` per class.
- `rock_scale` (`[1, 2]`) and `rock_variants` (8).

### `build_objects.py` (SYS-SIM-03)
Plain CLI. Reads `<world>/hazards.yaml`, checks it and the placement rules, and writes:
- `models/hrq_objects/meshes/<class>.obj`: one generated mesh per class at real size (mines,
  shell, can, bottle, tyre; rocks reuse the zone's rock meshes);
- the `hrq:objects` block of `worlds/<world>.sdf`: one static model per object, named after
  its id, flush with the slope (z and tilt from the heightmap), sunk by its `buried` share.
Nothing is written if any check fails (exit code 1).

```bash
ros2 run hrq_tools build_objects.py --worlds-dir $PWD/src/hrq_worlds [--world <name>] [--config <yaml>]
```

`config/build_objects.yaml`:
- `world` (`hrq_terrain`): the default world of every map tool.
- `normal_step_m` (0.25): half the baseline for the slope under each object.
- `roughness` (0.8): PBR roughness of the plain colours.
- `rules`: `min_spacing_m` (3), `min_hazard_spacing_m` (6), `min_spawn_m` (4), `min_rock_m` (1),
  `edge_margin_m` (1.5), `embankment_clear_m` (1), `min_hazards` (10), `min_distractors` (6).
- `classes`: for each class, `hazard`, `shape`, `size` (m) and `colours` (`[r, g, b]` or
  `[r, g, b, alpha]`; alpha below 1 is see-through). The first colour is the default.

### `hazard_check.py` (SYS-SIM-03, the M2 T4 check)
Plain CLI. Checks that `hazards.yaml` and the world agree:
- the file is valid, has at least 10 hazards and 6 distractors, and keeps the placement rules;
- the world's objects block holds exactly the file's objects, each at the pose `build_objects.py`
  computes from the file;
- with `--live`, the running simulation (`gz model -m <id> -p`) has each object at that pose.
Prints one line per object. Exit code 0 = PASS.

```bash
ros2 run hrq_tools hazard_check.py [--worlds-dir <hrq_worlds>] [--world <name>] [--live] [--config <yaml>]
```
The default `--worlds-dir` is the installed `hrq_worlds` share. For `--live`, the shell needs
`GZ_IP=127.0.0.1` like the simulation.

`config/hazard_check.yaml`:
- `build_objects` (''): class table and rules (empty means the installed `build_objects.yaml`).
- World-file tolerances: `world_tolerance_m` and `world_tolerance_rad` (0.001).
- Live tolerances: `live_xy_m`, `live_z_m` and `live_angle_rad` (0.05).
- `gz_timeout_s` (10).

### `plan_route.py` (SYS-SIM-04)
Plain CLI. Writes a starting `<world>/test_route.yaml`: a walk from the spawn point
past every hazard and back (rules: D-035). Logic in `hrq_tools/route.py`, file I/O in
`hrq_tools/route_files.py`.
- Visit order: a short closed tour of the hazards, by walking distance on a 0.25 m grid
  (nearest neighbour, then 2-opt), so walls such as the embankment count.
- Each hazard is passed once on a leg: a 3 m walk towards the pass point, on a heading turned
  50–70 deg towards the hazard so the hazard is ahead of the robot, then a 2 m walk past it. The
  pass point (2.5 m beside the hazard, or 2.25, 2.75, 3.0 m if a rock blocks it) is the closest
  approach. The leg must be free and keep the hazard in view for at least 0.5 m by itself.
- A* grid paths join the legs, shortened to straight lines while they stay free.
- Nothing is written unless the planned route passes `route_check.py`'s rules.

```bash
ros2 run hrq_tools plan_route.py --worlds-dir $PWD/src/hrq_worlds [--world <name>] [--config <yaml>]
```

### `route_check.py` (SYS-SIM-04, the M2 T5 check)
Plain CLI. Checks `test_route.yaml` (hand edits included) against `route.yaml`:
- it starts and finishes at the spawn point;
- every hazard is named once in `passes`, the route never comes within 2.0 m of it, and
  somewhere the hazard is 1–4 m away and within 30 deg of the walking direction;
- the route keeps 1.0 m from distractors, 0.6 m from rock centres, 1.0 m from the embankment
  footprint and 1.0 m from the map edge;
- it comes within 3 m of the embankment (passes beside it) and visits every zone.

Prints one line per hazard (closest distance, length of route with it in view) and per zone,
then the length and walking time. Exit code 0 = PASS. `--png <file>` also draws a top-down map:
shaded terrain, zones, embankment, rocks, distractors, hazards with their 2 m ring, and the route
with arrows and the numbered hazard passes.

```bash
ros2 run hrq_tools route_check.py [--worlds-dir <hrq_worlds>] [--world <name>] [--config <yaml>] [--png <file>]
```

`config/route.yaml` (shared by both):
- `build_objects` (''): class table and rules (empty means the installed `build_objects.yaml`).
- `clearance`: `hazard_m` 2.0, `distractor_m` 1.0, `rock_m` 0.6, `embankment_m` 1.0, `edge_m` 1.0.
- `view`: `min_range_m` 1.0, `max_range_m` 4.0, `half_angle_deg` 30 (a test criterion, narrower
  than the camera).
- `pass`: `offsets_m` [2.5, 2.25, 2.75, 3.0], `approach_m` 3.0, `approach_deg` [60, 50, 70],
  `exit_m` 2.0, `directions` 24, `min_seen_m` 0.5, `turn_cost_m` 1.0 (leg choice: 1 rad of
  turning costs as much as 1 m of walking).
- `embankment_visit_m` 3.0, `grid_cell_m` 0.25, `sample_step_m` 0.1, `start_tolerance_m` 0.3,
  `walk_speed_mps` 0.3 (time estimate only).

### `capture_dataset.py` (BR-12, D-039)
Captures a YOLO dataset of the hazards from the simulation, with labels computed automatically.
For every object layout it writes a temporary world, runs Gazebo headless, and moves a camera from
pose to pose. The camera has the robot's resolution, view, height and pitch, read from the robot
profile. `hrq_worlds` is only read. No ROS topics.

```bash
ros2 run hrq_tools capture_dataset.py --worlds-dir src/hrq_worlds \
  --robot-profile <robot profile>.yaml --out ~/hrq_data/datasets/<name>      # add --images 12 for a trial
ros2 run hrq_tools capture_dataset.py --worlds-dir src/hrq_worlds \
  --robot-profile <robot profile>.yaml --out ~/hrq_data/datasets/<name> --check-labels
```

- **Splits:** train and val use generated layouts (seeds in the config); test is the demo layout
  (`hazards.yaml`), which is refused in train and val.
- **Labels:** points on each hazard's mesh are projected into the image and compared with the depth
  image, so the box covers only what is visible. A hazard nearer than 10 m that is visible but too
  small or too hidden to label drops the whole image.
- **Output:** `images/`, `labels/` and `data.yaml` in YOLO format, `manifest.jsonl` (layout, light,
  camera pose and labels per image), `worlds/` (the temporary worlds and Gazebo's logs).
- **`--check-labels`** captures the depth of some images with and without the objects and compares
  the changed area with the saved labels; it writes `label_check.json`.
- Gazebo runs in its own transport partition, so it doesn't mix with another simulator. Both share
  the GPU, though: close other simulators first. The output folder must be new or empty.

Every number is in `config/capture_dataset.yaml`, with comments. Logic is in
`hrq_tools/labelling.py` and `hrq_tools/capture.py` (no ROS, no Gazebo, unit tested);
`hrq_tools/sim_camera.py` talks to Gazebo. The dataset card is `docs/dataset.md`.

**More rocks (D-047):** `config/capture_rocks.yaml` adds a `rock` share to the views, which aims the
camera at scattered rocks. `scripts/make_dataset_v2.sh`, run from the workspace root, uses it to make
`hrq_v2`: `hrq_v1` plus 1,000 images from copies of the world with other rocks.

### `dataset_report.py` (BR-12, D-039, the M3 T2 check)
Prints images and labels per split and class, checks the dataset and draws 20 random images with
their boxes (`spot_check.png`; `--seed` picks others). Exit code 0 = enough labelled images, every
class in every split, no layout shared between splits, files complete and the label check passed.

```bash
ros2 run hrq_tools dataset_report.py ~/hrq_data/datasets/<name>
```

### `export_model.py` (SYS-DET-03, D-037)
Plain CLI. Exports a YOLO model (a trained `.pt` file, or a stock model by name) to ONNX, the
format `hrq_perception` runs. The `.onnx` file holds the class names and the input size. Needs
the offline training environment below, so run it with that Python, not with `ros2 run`:

```bash
~/hrq_data/venv-train/bin/python src/hrq_tools/scripts/export_model.py   # stock yolo11n
```
- `--weights` (`yolo11n.pt`), `--out-dir` (`~/hrq_data/models`), `--imgsz` (640).
- It turns off Ultralytics' usage statistics and automatic package installs.

### `train.py` (BR-12, D-040)
Plain CLI. Fine-tunes the stock YOLO model on a dataset of `capture_dataset.py`, exports it to ONNX
and saves the boxes both models find in the val and test images. Training uses only the train and val
splits. Needs a GPU and the offline training environment below. Takes about 20 minutes; keep the
simulator closed meanwhile.

```bash
~/hrq_data/venv-train/bin/python src/hrq_tools/scripts/train.py \
  --data ~/hrq_data/datasets/hrq_v1 --name hrq_hazards_v1
```
- Writes `~/hrq_data/models/<name>.pt` and `.onnx`, and `~/hrq_data/training/<name>/`. It refuses to
  overwrite a model; `--predict-only` runs an existing one over the images again.
- `config/train.yaml`: training settings, and the scoring rules of `score_model.py`.

### `score_model.py` (BR-12, D-040)
Plain CLI. Compares the saved boxes with the true labels: hazards found per class and distance, false
alarms and what caused them, and mAP50, for our model and the stock one. The confidence threshold is
chosen on val, then used unchanged on test. Logic is in `hrq_tools/scoring.py` (no ROS, unit tested).

```bash
ros2 run hrq_tools score_model.py --data ~/hrq_data/datasets/hrq_v1 --model hrq_hazards_v1 \
  --worlds-dir src/hrq_worlds --robot-profile src/hrq_bringup/config/robots/<robot>.yaml
```
Exit code 0 = better than the stock model and at least 85% found per class within the working range.
Also writes `scores.json` next to the predictions. The results are in `docs/model_card.md`.

#### Offline training environment
Training and exporting need PyTorch and Ultralytics (AGPL-3.0, `docs/licenses.md`). They live in
their own environment, never on the robot (several GB):
```bash
uv venv --python 3.12 ~/hrq_data/venv-train
uv pip install --python ~/hrq_data/venv-train/bin/python -r src/hrq_tools/requirements-train.txt
```

### `sim_rate.py` (SYS-PRF-06)
Measures the real-time factor (simulated seconds per wall-clock second) from `/clock` over a
window and checks it against a minimum. Exit code 0 = pass, 1 = fail or no clock. Logic is in
`hrq_tools/sim_checks.py` (no ROS, unit tested).

```bash
ros2 run hrq_tools sim_rate.py --ros-args \
  --params-file $(ros2 pkg prefix hrq_tools)/share/hrq_tools/config/sim_rate.yaml
```

| Topic (default) | Direction | Type |
|---|---|---|
| `/clock` | subscribes | rosgraph_msgs/Clock |

`config/sim_rate.yaml`: `clock_topic` (`/clock`), `window_s` (20), `min_rtf` (0.5),
`first_message_timeout_s` (10).

### `ground_check.py` (SYS-SIM-02)
Checks that the robot stands on the terrain surface. It reads the robot's true pose from Gazebo
(`gz model -m <model> -p`, so `GZ_IP` must match the simulator's) several times and compares the
base height with the heightmap under it. It fails if the robot:

- sits too low (sunk or fallen);
- sits too high (floating);
- is tilted (not upright);
- keeps changing height while standing still (slowly sinking).

This proves that collision matches the heightmap the camera sees. Run it while the robot stands
still. Exit code 0 = pass, 1 = fail. Logic is in `hrq_tools/sim_checks.py` and
`hrq_tools/terrain.py`.

```bash
ros2 run hrq_tools ground_check.py --ros-args \
  --params-file $(ros2 pkg prefix hrq_tools)/share/hrq_tools/config/ground_check.yaml \
  -p model:=<robot.name from the robot profile> \
  -p terrain:=$(ros2 pkg prefix hrq_worlds)/share/hrq_worlds/models/hrq_terrain
```

`config/ground_check.yaml`:
- `model` and `terrain`: set per run.
- `samples` (5), `interval_s` (0.5), `gz_timeout_s` (10).
- Limits: `min_clearance_m` (0.10), `max_clearance_m` (0.60), `max_tilt_rad` (0.35),
  `max_z_change_m` (0.02). They are robot-agnostic.

## Parameters
`config/check_motion.yaml`:

| Parameter | Default | Meaning |
|---|---|---|
| `cmd_vel_topic` | `/cmd_vel` | velocity command topic |
| `odom_topic` | `/odom` | odometry topic to measure |
| `linear_speed` | 0.3 | forward speed sent, m/s |
| `duration_s` | 3.0 | how long to drive, s (sim time with `use_sim_time`) |
| `settle_s` | 1.0 | wait after stopping before reading the end pose, s |
| `min_distance_m` | 0.5 | the robot must move strictly more than this, m |
| `odom_timeout_s` | 60.0 | wall-time limit for odometry, clock and the drive itself, s |
| `rate_hz` | 20.0 | command publish rate, Hz |
| `min_subscribers` | 1 | drive only after this many subscribers matched the command publisher (2 if you also record the topic) |
