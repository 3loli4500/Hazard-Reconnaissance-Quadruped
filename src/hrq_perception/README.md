# hrq_perception

Hazard detector node with a swappable detection backend.

Status: skeleton (M1 T1). Implemented in M3.

## Topics
Defaults from the SyRS "Interface requirements". Every name is a parameter or a remap.

### Subscribes
| Topic (default) | Type | Rate / QoS |
|---|---|---|
| `/camera/image_raw` | sensor_msgs/Image | 15 Hz |
| `/camera/camera_info` | sensor_msgs/CameraInfo | 15 Hz |

### Publishes
| Topic (default) | Type | Rate / QoS |
|---|---|---|
| `/hrq/detections` | vision_msgs/Detection2DArray | 5 Hz |
| `/hrq/detections/image` | sensor_msgs/Image (annotated) | 5 Hz |

## Parameters
None yet. Every tunable value will be a ROS parameter with its default in `config/*.yaml`.
