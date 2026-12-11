# hrq_sim

Starts Gazebo, spawns the robot, adds the camera to the upstream robot model, and connects Gazebo to ROS 2. Robot-specific package.

Status: skeleton (M1 T1). Implemented in M1 (T2, T3).

## Topics
Defaults from the SyRS "Interface requirements". Every name is a parameter or a remap.

### Subscribes
| Topic (default) | Type | Rate / QoS |
|---|---|---|
| `/cmd_vel` | geometry_msgs/Twist | walking controller input |

### Publishes
| Topic (default) | Type | Rate / QoS |
|---|---|---|
| `/camera/image_raw` | sensor_msgs/Image | 15 Hz |
| `/camera/depth/image_raw` | sensor_msgs/Image | 15 Hz |
| `/camera/camera_info` | sensor_msgs/CameraInfo | 15 Hz |
| `/odom`, `/tf` | nav_msgs/Odometry, TF2 | 30 Hz |
| `/clock` | rosgraph_msgs/Clock | sim time |

## Parameters
None yet. Every tunable value will be a ROS parameter with its default in `config/*.yaml`.
