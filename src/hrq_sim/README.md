# hrq_sim

Starts Gazebo, spawns the robot the profile asks for, gives it HRQ's camera, and connects Gazebo to
ROS 2. **Robot-specific package**: together with the robot profiles in `hrq_bringup`, the
only place where robot names, frames and upstream packages may appear (SYS-MOD-03).

Started by `hrq_bringup/launch/hrq.launch.py`. To add a robot, see
[docs/adding_a_robot.md](../../docs/adding_a_robot.md).

## How it works
`launch/sim.launch.py` is the same for every robot: it starts the launch file named in the profile
(`robot.sim_launch`), bridges the camera and republishes a compressed stream. The world file and spawn
pose come from launch arguments, which `hrq_bringup` fills from the `hrq_worlds` catalogue and the
profile.

| File | What it does |
|---|---|
| `launch/go2.launch.py` | starts the Unitree Go2: wraps the upstream launch file without editing it (D-013) and switches the upstream sensors off |
| `launch/wheeled.launch.py` | starts any robot with wheels, driven by Gazebo's own plugins; the profile names its model (`robot.model`) |
| `urdf/camera.urdf.xacro` | HRQ's camera for every robot: `<prefix>_link`, `<prefix>_optical_frame` and a Gazebo `rgbd_camera`, filled from the profile |
| `urdf/go2.urdf.xacro` | the upstream robot model, unchanged, plus the camera |
| `urdf/rover.urdf.xacro` | the second robot, a simple four-wheeled rover made of plain shapes (D-048) |
| `config/go2_gait.yaml` | how the Go2 walks, named by `robot.gait_file` (D-042) |

- The Go2's walking controller never goes faster than its gait file says. When `max_linear_x` or
  `max_linear_y` is higher, `go2.launch.py` starts it with a temporary copy that allows that speed.
- Keep comments in `go2.urdf.xacro` free of colon-space sequences: the upstream launch hands the URDF to
  ROS as a parameter that is parsed as YAML (`test/test_robot_urdf.py` guards this).

```bash
ros2 launch hrq_sim sim.launch.py \
  robot_profile:=$(ros2 pkg prefix hrq_bringup)/share/hrq_bringup/config/robots/go2_sim.yaml \
  headless:=true
```
The Go2 can walk about 35 s after launch (upstream starts its controllers on timers); the rover can drive
at once.

## Launch arguments
| Argument | Default | Meaning |
|---|---|---|
| `robot_profile` | required | path to `hrq_bringup/config/robots/<robot>.yaml` |
| `headless` | `false` | `true`: Gazebo server only (`-s --headless-rendering`), no window |
| `world_file` | empty | path to the Gazebo world; empty means a flat test world |
| `spawn_x`, `spawn_y`, `spawn_yaw` | `0.0` | spawn position (m) and heading (rad) |
| `spawn_z` | `0.375` | spawn height of the trunk in world z (m), ground height included |
| `max_linear_x`, `max_linear_y` | `0.3`, `0.25` | fastest speeds the robot must reach (m/s) |
| `gz_ip` | `127.0.0.1` | `GZ_IP` for Gazebo transport; loopback avoids lost topics on machines with several network interfaces |

## Topics
Names come from the profile's `topics` section. Defaults (go2_sim):

### Publishes
| Topic | Type | Rate / QoS |
|---|---|---|
| `/camera/image_raw` | sensor_msgs/Image (rgb8) | 20 Hz; reliable |
| `/camera/depth/image_raw` | sensor_msgs/Image (32FC1, metres) | 20 Hz; reliable |
| `/camera/camera_info` | sensor_msgs/CameraInfo | 20 Hz |
| `/camera/image_raw/compressed` | sensor_msgs/CompressedImage | 20 Hz |
| `/odom`, `/tf`, `/clock` | from the upstream simulation | |

Image headers use the frame `<prefix>_optical_frame` (`hrq_camera_optical_frame`).
Subscribe to the raw images with **reliable** QoS: with best effort on this machine's default
kernel UDP buffers, large frames are dropped (measured 8 to 14 Hz instead of 20 Hz).

### Subscribes
| Topic | Type |
|---|---|
| `/cmd_vel` | geometry_msgs/Twist (walking controller input) |

## Parameters
None of its own: all values come from the robot profile (see `hrq_bringup/README.md`).
