# hrq_sim

Starts Gazebo, spawns the robot, adds HRQ's camera to the upstream robot model, and connects
Gazebo to ROS 2. **Robot-specific package**: together with the robot profiles in `hrq_bringup`, the
only place where robot names, frames and upstream packages may appear (SYS-MOD-03).

Status: M1 T3 (camera overlay and launch). Called by `hrq_bringup` from M1 T5.

## How it works
- `urdf/hrq_robot.urdf.xacro` includes the upstream robot model unchanged and adds
  `<prefix>_link`, `<prefix>_optical_frame` and a Gazebo `rgbd_camera` sensor. Every value is an
  xacro argument filled from the robot profile.
- `launch/sim.launch.py` wraps the upstream launch file without editing it (D-013): the overlay
  goes in through its `unitree_go2_description_path` argument and Gazebo flags through `world`.
  It switches the upstream sensors off, bridges the camera, and republishes a compressed stream.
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
| `pointcloud` | `false` | `true`: also bridge the camera point cloud to `topics.points` (own bridge process, about 10 MB per cloud) |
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
| `/camera/points` | sensor_msgs/PointCloud2 (xyz + rgb) | only with `pointcloud:=true` |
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
