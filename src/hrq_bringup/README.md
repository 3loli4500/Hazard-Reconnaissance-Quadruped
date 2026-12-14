# hrq_bringup

Launch files, one configuration profile per robot (`config/robots/<robot>.yaml`), and the
developer view. Robot-specific package: robot values live here and in `hrq_sim` only (SYS-MOD-03).

## Launch
```bash
ros2 launch hrq_bringup hrq.launch.py robot:=go2_sim                       # GUI
ros2 launch hrq_bringup hrq.launch.py robot:=go2_sim headless:=true        # no window (checks)
ros2 launch hrq_bringup hrq.launch.py robot:=go2_sim enable_devview:=true  # plus Foxglove bridge
ros2 launch hrq_bringup hrq.launch.py max_speed:=0.4                       # faster than normal
ros2 launch hrq_bringup hrq.launch.py robot:=rover_sim                     # the second robot
ros2 launch hrq_bringup hrq.launch.py world:=upstream headless:=true       # M1 test world (boxes)
```
The Go2 stands and accepts commands about 30 to 35 s after start (upstream controller timers).

`hrq.launch.py` always starts the simulation with the camera (`hrq_sim`) and the safety filter
(`hrq_safety`, not switchable: every motion command passes the e-stop, D-017). The other
subsystems are switchable (SYS-MOD-07):

| Argument | Default | Meaning |
|---|---|---|
| `robot` | `go2_sim` | robot profile: `config/robots/<robot>.yaml` |
| `world` | `hrq_terrain` | a world from the `hrq_worlds` catalogue (`config/worlds/<world>.yaml`), or `upstream` for the robot simulation's own flat test world |
| `max_speed` | empty | top speed forward, m/s; empty means the profile's `teleop.max_linear_x`. Sideways speed scales with it, turning stays the same. More than the robot's tested `teleop.speed_limit` stops the launch (SYS-TEL-04) |
| `headless` | `false` | `true`: Gazebo server only, no window |
| `discovery_range` | `LOCALHOST` | `ROS_AUTOMATIC_DISCOVERY_RANGE` for every node started here (D-016) |
| `enable_teleop` | `true` | joystick, joystick-to-velocity and e-stop (`hrq_teleop`) |
| `enable_joy` | `true` | `false`: no joystick driver (tests inject `/joy`) |
| `enable_devview` | `false` | developer view (Foxglove bridge), see below |
| `enable_perception` | `true` | hazard detector (`hrq_perception`); `false` also turns hazard blocking off |
| `detector_device` | `auto` | detector on the GPU if it works, else the CPU; or force `cuda` / `cpu` |
| `enable_mapping` | `true` | hazard list (`hrq_mapping`); `false` also turns hazard blocking off, and the launch warns about it |
| `enable_operator` | `true` | operator screen, http://localhost:8090 |
| `operator_address` | `127.0.0.1` | where the operator screen opens: this computer only; `0.0.0.0` = every device on the network can watch, without a password (D-045) |

Terminals you open yourself (for `ros2 topic`, Foxglove, scripts) need the same discovery
setting: `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`.

`launch/devview.launch.py` starts only the developer view (argument `devview_config`).

### Adding a subsystem launch file
- Include it with `include_file_scoped` (`hrq_bringup/includes.py`). Launch arguments are global,
  so without the scope two subsystems that both declare `config` get the same file. Only the
  simulation is included unscoped, because it sets `use_sim_time` for every node.
- If the launch file overrides values from its parameter file (a topic from the robot profile,
  for example), the parameter file must start with `/**:`, not the node's name. Otherwise ROS
  ignores the overrides, without an error, whenever `use_sim_time` is set.

## Topics
Starts the other packages; topics are set through the robot profile and launch arguments.
`topics.cmd_vel` from the profile becomes the safety filter's `output_topic`; teleop speeds come
from `teleop.*`. The camera topics are passed to `hrq_sim`.

`topics.pose` is the robot position for the hazard list and the safety filter. In both profiles it is the
simulator's true pose, **for the simulation only: a real robot will use GNSS** (D-044).

## Developer view (SYS-OPV-06, D-018)
`enable_devview:=true` starts `foxglove_bridge` with `config/devview.yaml`:

| Parameter | Value | Why |
|---|---|---|
| `address` | `127.0.0.1` | the bridge has no authentication; not exposed on other networks |
| `port` | `8766` | not Foxglove's default 8765, which other bridges on the machine may hold (D-038). If the port is taken, the launch prints an error and starts no bridge |
| `capabilities` | `[connectionGraph, assets]` | read-only: no client publishing, services or parameter writes, so a viewer cannot bypass the safety filter |
| `client_topic_whitelist` | `['(?!)']` | matches nothing |
| `use_sim_time` | `true` | timestamps follow the simulation |

Open it: Foxglove app -> Open connection -> Foxglove WebSocket `ws://localhost:8766`, then
Layouts -> Import from file -> `devview/hrq_dev.json` (installed to
`$(ros2 pkg prefix hrq_bringup)/share/hrq_bringup/devview/`). Panels: camera (compressed), depth,
3D with TF and robot model, velocity plot (teleop input vs robot command), `/hrq/estop`,
`/hrq/safety/status`, logs.

The view is replaceable: a future visualisation tool gets its own launch file in place of
`devview.launch.py`, and reads the same standard ROS topics.

## Robot profiles
`config/robots/<robot>.yaml` holds every robot-specific value. Current profiles: `go2_sim.yaml` and
`rover_sim.yaml`. To add one, see [docs/adding_a_robot.md](../../docs/adding_a_robot.md).
The world is chosen separately (`world:=`, resolved by `hrq_bringup/worlds.py`, tested by
`test/test_worlds.py`). The spawn z is the world's `ground_z` plus the robot's `spawn_height`.
`hrq_bringup/profile.py` loads and validates it (required keys, positive numbers); every shipped
profile is checked by `test/test_profile.py`.

| Key | Meaning |
|---|---|
| `robot.name` | Gazebo model name |
| `robot.sim_launch` | launch file in `hrq_sim/launch` that starts this robot |
| `robot.model` | only for robots with wheels: the robot's model, a file in `hrq_sim/urdf` |
| `robot.spawn_height` | trunk height above the ground at spawn (m). Where to spawn comes from the world catalogue (D-022) |
| `robot.stand_height` | trunk height when standing (m), for the training images and the system check |
| `robot.gait_file` | only for the Go2: how it walks: a file in `hrq_sim/config`; empty or missing = the upstream gait (D-042) |
| `robot.upstream_sensors` | only for the Go2: switches for the sensors in the upstream model (all off: HRQ uses its own camera) |
| `camera.parent_link`, `camera.mount` | link the camera is fixed to and its pose (m, rad) |
| `camera.frame_prefix` | camera frame names: `<prefix>_link`, `<prefix>_optical_frame` |
| `camera.width`, `height`, `horizontal_fov`, `update_rate`, `clip` | sensor settings |
| `camera.gz_topic` | Gazebo-side topic prefix |
| `teleop.max_linear_x`, `max_linear_y`, `max_angular_z` | speed at full stick (m/s, rad/s), passed to `hrq_teleop`. Sideways is 0 for robots that can't do it |
| `teleop.speed_limit` | fastest `max_speed` that passed the system check for this robot (m/s) |
| `topics.cmd_vel` | the robot's velocity input; the safety filter publishes here |
| `topics.odom` | the robot's odometry |
| `topics.image`, `topics.depth`, `topics.camera_info` | ROS topic names the camera is published on |

## Parameters
`config/devview.yaml` (above). Launch arguments are listed under Launch.
