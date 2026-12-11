# hrq_safety

Safety filter: passes teleop commands to the robot, stops on emergency stop, and blocks forward motion toward a confirmed hazard.

Status: skeleton (M1 T1). Implemented in M1 (T4: pass-through and e-stop), M4 (hazard blocking).

## Topics
Defaults from the SyRS "Interface requirements". Every name is a parameter or a remap.

### Subscribes
| Topic (default) | Type | Rate / QoS |
|---|---|---|
| `/hrq/cmd_vel_teleop` | geometry_msgs/Twist | 20 Hz while driving |
| `/hrq/estop` | std_msgs/Bool | on change |
| `/hrq/hazards` | hrq_interfaces/HazardArray | 2 Hz |
| `/odom`, `/tf` | nav_msgs/Odometry, TF2 | 30 Hz |

### Publishes
| Topic (default) | Type | Rate / QoS |
|---|---|---|
| `/cmd_vel` | geometry_msgs/Twist | 20 Hz while driving |
| `/hrq/safety/status` | hrq_interfaces/SafetyStatus | 2 Hz and on change |

## Parameters
None yet. Every tunable value will be a ROS parameter with its default in `config/*.yaml`.
