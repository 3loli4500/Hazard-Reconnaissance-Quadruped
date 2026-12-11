# hrq_safety

Safety filter between the operator and the robot. Robot-agnostic. Every velocity command to the
robot passes through it.

Status: v0.1.0 (M1): pass-through, emergency stop, command timeout and re-arm after reset.
Hazard blocking and STALE come in M4.
M4 adds hazard blocking (states BLOCKED and STALE) to the same logic.

## Node `safety_filter` (C++, D-015)
Rules, in priority order (`include/hrq_safety/filter_logic.hpp`, ROS-free, gtest in
`test/test_filter_logic.cpp`):

1. **E-stop latched**: send zero, state ESTOP, disarm.
2. **No command yet, or none for `cmd_timeout_s`**: send zero, state CLEAR, arm.
3. **Not armed** (just after an e-stop reset): send zero until a neutral command (stick released)
   or a timeout is seen, then arm. Stops the robot lurching if R1 and the stick are still held
   when the e-stop is reset.
4. Otherwise pass the command through unchanged.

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
| `/cmd_vel` | out | geometry_msgs/Twist | on every input and at `output_rate_hz` |
| `/hrq/safety/status` | out | hrq_interfaces/SafetyStatus | `status_rate_hz` and on every change |

M4 adds `/hrq/hazards` (in) and `/odom`, `/tf` (in).

## Parameters
`config/safety.yaml` (no defaults in code: the node refuses to start without them):

| Parameter | Default | Meaning |
|---|---|---|
| `input_topic` | `/hrq/cmd_vel_teleop` | teleop command in |
| `output_topic` | `/cmd_vel` | robot command out |
| `estop_topic` | `/hrq/estop` | latched e-stop in |
| `status_topic` | `/hrq/safety/status` | state out |
| `cmd_timeout_s` | 0.5 | s without a command before sending zero |
| `neutral_epsilon` | 0.001 | below this a command counts as stick released |
| `output_rate_hz` | 20.0 | minimum `/cmd_vel` rate |
| `status_rate_hz` | 2.0 | status rate |

Launch arguments: `config` (path to the parameter file); `input_topic`, `output_topic`,
`estop_topic` override the file (defaults = the file values). `hrq_bringup` sets `output_topic`
from the robot profile.
