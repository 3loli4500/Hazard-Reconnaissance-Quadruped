# hrq_teleop

Joystick teleoperation and the latched emergency stop. Robot-agnostic: the controller mapping
comes from a config file, speed scales and topics from launch arguments.

Status: v0.1.0 (M1). Reference controller: Sony DualSense (SYS-ENV-06).

## Nodes
| Node | Language | What it does |
|---|---|---|
| `joy_node` (package `joy`) | C++ | reads the controller, publishes `/joy` at 20 Hz while a button is held |
| `teleop_twist_joy_node` (package `teleop_twist_joy`) | C++ | turns sticks into velocity, only while the enable button is held |
| `estop_node` (this package) | C++ | latches the emergency stop on one button, resets on another |

The e-stop decision is in `EstopLatch` (`include/hrq_teleop/estop_latch.hpp`), a small library
with no ROS dependency, tested with gtest (`test/test_estop_latch.cpp`). If the joystick reports
too few buttons to read the e-stop button, the node latches the stop.

## Controls (DualSense, `config/dualsense.yaml`)
The [main README](../../README.md#drive-with-the-dualsense) has a picture with the buttons marked.

| Control | Action |
|---|---|
| **R1** (hold) | enable: the robot moves only while it is held |
| Left stick | forward/back and sideways |
| Right stick left/right | turn |
| **Circle** | emergency stop: stops everything and stays stopped |
| **Options** | reset the emergency stop |

USB, legacy Linux layout from live `/joy` data: buttons 0 Cross, 1 Circle, 2 Triangle, 3 Square,
4 L1, 5 R1, 6 L2, 7 R2, 8 Create, 9 Options, 10 PS, 11 L3, 12 R3; axes 0/1 left stick,
2 L2 trigger, 3/4 right stick, 5 R2 trigger.

Bluetooth (checked live, M1 T4): the same button and axis indices, so `dualsense.yaml` works for
both. Bluetooth adds two axes (6/7, D-pad, unused). Pair it with Settings -> Bluetooth, holding
Create + PS until the light bar flashes; restart the teleop launch after switching USB/Bluetooth
(`joy_node` opens the device at start).

Known hardware issue: the test controller's left stick drifts mechanically on axis 0 (sideways),
spiking to about +1.0 with nobody touching it. While R1 is held this commands sideways motion.
The deadzone does not hide spikes this large; use a controller without stick drift.

Another controller: copy `dualsense.yaml`, change the indices, pass it as `controller_config`.

## Launch
```bash
ros2 launch hrq_teleop teleop.launch.py max_linear_x:=0.3 max_linear_y:=0.25 max_angular_z:=0.5
```
| Argument | Default | Meaning |
|---|---|---|
| `controller_config` | `config/dualsense.yaml` | controller mapping |
| `joy_topic` | `/joy` | joystick topic |
| `cmd_vel_topic` | `/hrq/cmd_vel_teleop` | velocity output (goes to `hrq_safety`, not to the robot) |
| `estop_topic` | `/hrq/estop` | e-stop output |
| `max_linear_x`, `max_linear_y`, `max_angular_z` | `config/speed_limits.yaml` (0.2, 0.2, 0.5) | speed at full stick, m/s and rad/s; the robot profile sets them |
| `enable_joy` | `true` | `false`: no joystick driver, for tests that inject `/joy` |

## Topics
| Topic (default) | Direction | Type | QoS |
|---|---|---|---|
| `/joy` | in/out | sensor_msgs/Joy | 20 Hz while a button is held |
| `/hrq/cmd_vel_teleop` | out | geometry_msgs/Twist | while enabled, plus one zero on release |
| `/hrq/estop` | out | std_msgs/Bool | reliable + transient_local, at start and on change |

## Parameters
`config/dualsense.yaml`:

| Node | Parameter | Value | Meaning |
|---|---|---|---|
| `joy_node` | `device_id` | 0 | `/dev/input/js<N>` |
| `joy_node` | `deadzone` | 0.05 | stick values below this read as zero |
| `joy_node` | `autorepeat_rate` | 20.0 | Hz while held |
| `teleop_twist_joy_node` | `enable_button` | 5 | R1 |
| `teleop_twist_joy_node` | `axis_linear.x` / `.y`, `axis_angular.yaw` | 1 / 0, 3 | stick axes |
| `estop_node` | `estop_button` / `reset_button` | 1 / 9 | Circle / Options |
| `estop_node` | `joy_topic`, `estop_topic` | from launch | |

`estop_node` has no defaults in code: it refuses to start without these parameters.
