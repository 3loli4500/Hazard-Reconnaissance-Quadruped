# hrq_safety

Safety filter between the operator and the robot. Robot-agnostic. Every velocity command to the
robot passes through it.

Emergency stop, command timeout, and no walking towards a listed hazard, in any direction.

## Node `safety_filter` (C++, D-015)
Rules, in priority order (`include/hrq_safety/filter_logic.hpp`, ROS-free, gtest in
`test/test_filter_logic.cpp`):

1. **E-stop latched**: send zero, state ESTOP, disarm.
2. **No command yet, or none for `cmd_timeout_s`**: send zero, arm.
3. **Not armed** (just after an e-stop reset): send zero until a neutral command (stick released)
   or a timeout is seen, then arm. Stops the robot lurching if R1 and the stick are still held
   when the e-stop is reset.
4. **No hazard list or valid robot position yet, or none for `hazard_timeout_s`**: no walking in any
   direction, turning passes, state STALE.
5. **A listed hazard within `block_distance_m` and within `block_half_angle_deg` either side of the
   direction of travel** (forward, backward, sideways or diagonal): no walking, turning passes, state
   BLOCKED. The operator can always turn or walk in a direction that doesn't lead to a hazard.
6. Otherwise pass the command through unchanged, state CLEAR.

STALE is also reported while standing still; BLOCKED only while the operator pushes towards a hazard.
The distance is measured from the robot's centre. `hazard_blocking: false` turns rules 4 and 5 off;
`hrq_bringup` does that when the detector or the hazard list is switched off.

Limits: a mine the camera never saw is not on the list, so the robot can still back or sidestep onto
it. The angle rule stops the robot walking at a hazard; it doesn't guarantee that the feet stay clear
if someone deliberately circles in closer and closer.

**Robot position: the simulator's true pose is for the simulation only. A real robot will use GNSS**
(D-044), set by `topics.pose` in its profile, without code changes. A stop at 1.5 m needs accurate GNSS
(RTK, a few centimetres; plain GNSS is off by metres) and a heading source.

A command is forwarded as soon as it arrives and an e-stop is applied as soon as it arrives
(latency, SYS-PRF-04/05). A wall-clock timer also republishes the current decision at
`output_rate_hz`, zero when idle, because the walking controller keeps executing the last
command it got. Timeouts use a steady clock, so a stalled simulation clock cannot keep the robot
moving.

```bash
ros2 launch hrq_safety safety.launch.py
```

## Topics
| Topic (default) | Direction | Type | QoS / rate |
|---|---|---|---|
| `/hrq/cmd_vel_teleop` | in | geometry_msgs/Twist | reliable |
| `/hrq/estop` | in | std_msgs/Bool | reliable + transient_local |
| `/hrq/hazards` | in | hrq_interfaces/HazardArray | reliable + transient_local |
| `/odom/ground_truth` | in | nav_msgs/Odometry | sensor data |
| `/cmd_vel` | out | geometry_msgs/Twist | on every input and at `output_rate_hz` |
| `/hrq/safety/status` | out | hrq_interfaces/SafetyStatus | `status_rate_hz` and on every change |

## Parameters
`config/safety.yaml` (no defaults in code: the node refuses to start without them):

| Parameter | Default | Meaning |
|---|---|---|
| `input_topic` | `/hrq/cmd_vel_teleop` | teleop command in |
| `output_topic` | `/cmd_vel` | robot command out |
| `estop_topic` | `/hrq/estop` | latched e-stop in |
| `status_topic` | `/hrq/safety/status` | state out |
| `hazards_topic` | `/hrq/hazards` | hazard list in |
| `pose_topic` | `/odom/ground_truth` | robot position in, same frame as the hazard list |
| `hazard_blocking` | true | false: ignore hazards |
| `block_distance_m` | 1.5 | hazards this close to the robot's centre block walking towards them |
| `block_half_angle_deg` | 30 | either side of the direction of travel |
| `hazard_timeout_s` | 2.0 | s without hazard list or position before walking is blocked |
| `cmd_timeout_s` | 0.5 | s without a command before sending zero |
| `neutral_epsilon` | 0.001 | below this a command counts as stick released |
| `output_rate_hz` | 20.0 | minimum `/cmd_vel` rate |
| `status_rate_hz` | 2.0 | status rate |

Launch arguments: `config` (path to the parameter file); `input_topic`, `output_topic`,
`estop_topic`, `pose_topic` and `hazard_blocking` override the file (defaults = the file values).
`hrq_bringup` sets `output_topic` and `pose_topic` from the robot profile.
