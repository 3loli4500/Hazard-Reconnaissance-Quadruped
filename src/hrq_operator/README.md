# hrq_operator

The screen for the person driving the robot: live video with the hazard boxes drawn in, the safety
state, and an alert for every new hazard. It runs in any browser, on this computer or a tablet.
Robot-agnostic, and separate from the developer view (Foxglove, `hrq_bringup`).

```bash
ros2 launch hrq_bringup hrq.launch.py                              # then open http://localhost:8090
ros2 launch hrq_bringup hrq.launch.py operator_address:=0.0.0.0    # also for a tablet on the network:
                                                                   # http://<this computer's address>:8090
```
With `0.0.0.0` anyone on the network can watch (there is no password). Nobody can control the robot
through the page: the server only answers read requests (D-045).

## What the screen says
| Banner | Meaning |
|---|---|
| CLEAR (green) | Walking allowed; shows the distance to the nearest listed hazard |
| BLOCKED (amber) | A listed hazard is in the way. Turn, or walk another way |
| NO HAZARD DATA (amber) | Detection or the robot position stopped, so walking is blocked |
| HAZARD PROTECTION OFF (amber) | Started without the detector or the hazard list: nothing blocks the robot |
| E-STOP (red) | Emergency stop pressed |
| LINK LOST (grey) | No data for 2 s. Old values are hidden; the page reconnects by itself |

A new hazard flashes, and beeps every 2 s, until you press OK. OK only silences it on that device:
the robot still won't walk towards that hazard. Browsers allow sound only after a tap, so press
"Turn sound on" once.

## Node `operator_screen` (C++)
One address serves the page (`web/`), `/state` (JSON) and `/frame.jpg` (the newest picture). The page
asks for the next one when it has shown the last, so a slow tablet gets fewer pictures instead of a
growing delay. If the detector stops, the page shows the plain camera picture, without hazard boxes.
What the page shows is decided in `include/hrq_operator/operator_state.hpp`, ROS-free. The node
publishes nothing.

## Topics
| Topic (default) | Direction | Type | QoS |
|---|---|---|---|
| `/hrq/detections/image` | in | sensor_msgs/Image | reliable, depth 1 (D-014) |
| `/camera/image_raw` | in | sensor_msgs/Image | reliable, depth 1; only while the detector sends no pictures |
| `/hrq/safety/status` | in | hrq_interfaces/SafetyStatus | reliable |
| `/hrq/hazards` | in | hrq_interfaces/HazardArray | reliable + transient_local |
| `/odom/ground_truth` | in | nav_msgs/Odometry | sensor data |
| `/hrq/cmd_vel_teleop` | in | geometry_msgs/Twist | reliable; only tells that the enable button is held |

The robot position is the simulator's true pose **for the simulation only: a real robot will use
GNSS** (D-044). `topics.pose` in the robot profile sets it.

## Parameters
`config/operator.yaml` (no defaults in code: the node refuses to start without them):

| Parameter | Default | Meaning |
|---|---|---|
| `address`, `port` | 127.0.0.1, 8090 | where the page is served |
| `web_dir` | `''` | folder of the page; empty = the installed one |
| `image_topic`, `fallback_image_topic`, `status_topic`, `hazards_topic`, `pose_topic`, `drive_topic` | see above | topics |
| `hazard_blocking` | true | false: the page warns that hazard protection is off |
| `estop_hint` | Press Options ... | how to reset the emergency stop |
| `class_names`, `class_labels` | 3 classes | how the operator reads the detector's class names |
| `jpeg_quality` | 80 | video picture quality |
| `poll_period_s` | 0.2 | time between two updates of the page |
| `link_timeout_s` | 2.0 | without fresh data for this long: LINK LOST |
| `video_timeout_s` | 2.0 | without a new picture for this long: NO VIDEO |
| `fallback_after_s` | 1.0 | without a picture from the detector for this long: plain camera |
| `drive_timeout_s` | 0.5 | without a drive command for this long: enable button released |

Launch arguments: `config`; `address`, `fallback_image_topic`, `pose_topic` and `hazard_blocking` override the
file. `hrq_bringup` sets them.
