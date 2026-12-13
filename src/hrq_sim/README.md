# hrq_sim

Starts Gazebo, spawns the robot, adds HRQ's camera to the upstream robot model, and connects
Gazebo to ROS 2. **Robot-specific package**: together with the robot profiles in `hrq_bringup`, the
only place where robot names, frames and upstream packages may appear (SYS-MOD-03).

Status: v0.1.0 (M1): camera overlay and launch. Started by `hrq_bringup/launch/hrq.launch.py`.

## How it works
- `urdf/hrq_robot.urdf.xacro` includes the upstream robot model unchanged and adds
  `<prefix>_link`, `<prefix>_optical_frame` and a Gazebo `rgbd_camera` sensor. Every value is an
  xacro argument filled from the robot profile.
- `launch/sim.launch.py` wraps the upstream launch file without editing it (D-013): the overlay
  goes in through its `unitree_go2_description_path` argument and Gazebo flags through `world`.
  The world file and spawn pose come from launch arguments; `hrq_bringup` fills them from the
  `hrq_worlds` catalogue and the robot profile.
  It switches the upstream sensors off, bridges the camera, and republishes a compressed stream.
- The walk comes from `config/go2_gait.yaml`, which the robot profile names (`robot.gait_file`).
  It goes in through the `gait_file` argument that our fork adds to the upstream launch (D-042).
- Keep comments in the xacro free of colon-space sequences: the upstream launch hands the URDF to
  ROS as a parameter that is parsed as YAML (`test/test_overlay_urdf.py` guards this).

```bash
ros2 launch hrq_sim sim.launch.py \
  robot_profile:=$(ros2 pkg prefix hrq_bringup)/share/hrq_bringup/config/robots/go2_sim.yaml \
  headless:=true
```
The robot can walk about 35 s after launch (upstream starts its controllers on timers).

## Launch arguments
| Argument | Default | Meaning |
|---|---|---|
| `robot_profile` | required | path to `hrq_bringup/config/robots/<robot>.yaml` |
| `headless` | `false` | `true`: Gazebo server only (`-s --headless-rendering`), no window |
| `world_file` | empty | path to the Gazebo world; empty means the upstream test world |
| `spawn_x`, `spawn_y`, `spawn_yaw` | `0.0` | spawn position (m) and heading (rad) |
| `spawn_z` | `0.375` | spawn height of the trunk in world z (m), ground height included |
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
