# hrq_bringup

Launch files, one configuration profile per robot (`config/robots/<robot>.yaml`), and the developer view layouts. Robot-specific package.

Status: skeleton (M1 T1). Implemented in M1 (T5).

## Topics
Defaults from the SyRS "Interface requirements". Every name is a parameter or a remap.

Starts the other packages; topics are set through the robot profile and launch arguments.

## Robot profiles
`config/robots/<robot>.yaml` holds every robot-specific value. Current profile: `go2_sim.yaml`.

| Key | Meaning |
|---|---|
| `robot.name`, `robot.spawn` | Gazebo model name and spawn pose (m, rad) |
| `robot.upstream_sensors` | switches for the sensors in the upstream model (all off: HRQ uses its own camera) |
| `camera.parent_link`, `camera.mount` | link the camera is fixed to and its pose (m, rad) |
| `camera.frame_prefix` | camera frame names: `<prefix>_link`, `<prefix>_optical_frame` |
| `camera.width`, `height`, `horizontal_fov`, `update_rate`, `clip` | sensor settings |
| `camera.gz_topic` | Gazebo-side topic prefix |
| `teleop.max_linear_x`, `max_linear_y`, `max_angular_z` | speed at full stick (m/s, rad/s), passed to `hrq_teleop` |
| `topics.image`, `topics.depth`, `topics.camera_info` | ROS topic names the camera is published on |

## Parameters
None yet. Every tunable value will be a ROS parameter with its default in `config/*.yaml`.
