# hrq_operator

Operator web interface, separate from the developer view: annotated video, hazard map, safety state and alerts in any browser on the network.

Status: skeleton (M1 T1). Implemented in M5.

## Topics
Defaults from the SyRS "Interface requirements". Every name is a parameter or a remap.

### Subscribes
| Topic (default) | Type | Rate / QoS |
|---|---|---|
| `/hrq/detections/image` | sensor_msgs/Image (annotated) | 5 Hz |
| `/hrq/hazards` | hrq_interfaces/HazardArray | 2 Hz |
| `/hrq/hazards/markers` | visualization_msgs/MarkerArray | 2 Hz |
| `/hrq/safety/status` | hrq_interfaces/SafetyStatus | 2 Hz |

### Publishes
None.

## Parameters
None yet. Every tunable value will be a ROS parameter with its default in `config/*.yaml`.
