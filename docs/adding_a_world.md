# Adding a world

One command turns real elevation data into a world with rocks, mines, other objects and a test route
(SYS-MOD-12, D-049). It changes no code and no other world.

## 1. Get the elevation data
Generate an area with `gazebo_terrain_generator` and save the `.zip` outside the repository, for example in
`~/hrq_data/terrain_raw/`. Larger than 50 m x 50 m is fine: a square is cut out of it. To see the size and
slopes first:
```bash
ros2 run hrq_tools terrain_report.py --ros-args \
  --params-file $(ros2 pkg prefix hrq_tools)/share/hrq_tools/config/terrain_report.yaml \
  -p terrain:=<zip>
```

## 2. Make the world
```bash
ros2 run hrq_tools make_world.py --terrain <zip> --name <world> \
  --worlds-dir $PWD/src/hrq_worlds --center <x> <y>
```
`--center` is the middle of the square, in metres from the middle of the elevation data. It takes a few
seconds. A name that exists is refused unless you add `--replace`. If a step fails, nothing is written.

| Option | Default | Meaning |
|---|---|---|
| `--size` | 50 | side of the square, m. For another size also give `--zones`: the template's zones fit 50 m |
| `--seed` | as in the template | other rock and mine positions |
| `--spawn X Y`, `--spawn-yaw` | `16 16`, `-2.356` | the robot starts on the flattest spot near here, with this heading (rad) |
| `--template` | `hrq_terrain` | world whose textures and zones are used |
| `--zones`, `--layout` | the template's | your own `zones.yaml`, or object counts and seed |

Choose ground that suits the robot: the Go2 can fall on long slopes of 7 degrees or more, the rover drove
there without trouble ([test report](test_reports/M5.md)).

Two warnings can appear. Neither stops you from driving in the world:
- **a zone is not as planned**: the ground is flatter or steeper than `zones.yaml` says. Edit that file and
  run `zone_report.py`.
- **no test route**: no walk past every mine fits. The route is only needed for the test runs.

## 3. Check it and drive
```bash
colcon build --symlink-install --packages-select hrq_worlds && source install/setup.bash
ros2 launch hrq_bringup hrq.launch.py world:=<world>
```
For the full check, start it with `headless:=true enable_joy:=false` and run
`ros2 run hrq_tools system_check.py --robot-profile <profile> --world <world>` in a second terminal, with the
two variables from [adding_a_robot.md](adding_a_robot.md#3-check-it) set.

## What belongs to a world
All in `src/hrq_worlds`; commit these files to keep the world.

| File | Content |
|---|---|
| `config/worlds/<world>.yaml` | world file, spawn point, ground height there |
| `config/worlds/<world>/` | `hazards.yaml` (mines and objects), `zones.yaml`, `test_route.yaml` |
| `worlds/<world>.sdf` | the Gazebo world |
| `models/<world>/`, `<world>_rocks/`, `<world>_embankment/` | ground, rocks, embankment |

The object shapes in `models/hrq_objects/` are shared by all worlds.

## Other ground
The textures come from the template world, so a new world is green like the demo world. To change that,
replace `ground_diffuse.jpg` and `ground_normal.jpg` in `models/<world>/materials/textures/` and build
`hrq_worlds` again; the embankment uses the same pictures. The detector was trained on green ground only: on sand, expect it to find fewer
mines until it is trained with images of that world ([dataset.md](dataset.md)).
