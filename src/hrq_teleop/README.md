# hrq_teleop

Joystick configuration (reference controller: Sony DualSense) and the emergency-stop button mapping.

Status: skeleton (M1 T1). Implemented in M1 (T4).

## Topics
Defaults from the SyRS "Interface requirements". Every name is a parameter or a remap.

### Subscribes
| Topic (default) | Type | Rate / QoS |
|---|---|---|
| `/joy` | sensor_msgs/Joy | 20 Hz |

### Publishes
| Topic (default) | Type | Rate / QoS |
|---|---|---|
| `/hrq/cmd_vel_teleop` | geometry_msgs/Twist | 20 Hz while driving |
| `/hrq/estop` | std_msgs/Bool | on change; reliable + transient_local |

## Parameters
None yet. Every tunable value will be a ROS parameter with its default in `config/*.yaml`.
