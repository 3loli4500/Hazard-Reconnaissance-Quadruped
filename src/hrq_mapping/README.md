# hrq_mapping

Turns detections into a list of confirmed hazards with map positions.

Status: skeleton (M1 T1). Implemented in M4.

## Topics
Defaults from the SyRS "Interface requirements". Every name is a parameter or a remap.

### Subscribes
| Topic (default) | Type | Rate / QoS |
|---|---|---|
| `/hrq/detections` | vision_msgs/Detection2DArray | 5 Hz |
| `/camera/depth/image_raw` | sensor_msgs/Image | 15 Hz |
| `/camera/camera_info` | sensor_msgs/CameraInfo | 15 Hz |
| `/odom`, `/tf` | nav_msgs/Odometry, TF2 | 30 Hz |

### Publishes
| Topic (default) | Type | Rate / QoS |
|---|---|---|
| `/hrq/hazards` | hrq_interfaces/HazardArray | 2 Hz; reliable + transient_local |
| `/hrq/hazards/markers` | visualization_msgs/MarkerArray | 2 Hz |

## Parameters
None yet. Every tunable value will be a ROS parameter with its default in `config/*.yaml`.
