# hrq_tools

Data capture, automatic labelling, model training, route driving and KPI evaluation scripts.

Status: M1 adds `check_motion.py`, `topic_rate.py` and `teleop_latency.py`; M2 adds
`terrain_report.py`. More scripts come in M2 to M5.

## Topics
Defaults from the SyRS "Interface requirements". Every name is a parameter or a remap.

Scripts list their own topics and arguments in `--help`.

## Scripts

### `check_motion.py` (SYS-SIM-01)
Waits until odometry, a valid clock and `min_subscribers` matched subscribers on the command topic
exist (a new publisher is matched 0.2 to 2 s after start; commands sent earlier are dropped), then
publishes a forward velocity for a fixed time and checks that odometry moved more than a threshold. Exit code
0 = pass, 1 = fail or timeout. Decision logic is in `hrq_tools/motion_check.py` (no ROS, unit
tested). When the safety filter runs, point `cmd_vel_topic` at its input (`/hrq/cmd_vel_teleop`),
because the filter owns `/cmd_vel`. Use a clear path: a robot pushing against an obstacle fails.

```bash
ros2 run hrq_tools check_motion.py --ros-args \
  --params-file $(ros2 pkg prefix hrq_tools)/share/hrq_tools/config/check_motion.yaml \
  -p use_sim_time:=true
```

| Topic (default) | Direction | Type |
|---|---|---|
| `/cmd_vel` | publishes | geometry_msgs/Twist |
| `/odom` | subscribes | nav_msgs/Odometry |

### `topic_rate.py` (SYS-PRF-01 and later rate checks)
Measures a topic's message rate over a window and checks it against a minimum. It subscribes
without deserialising, so large images are counted accurately (`ros2 topic hz` undercounts them).
Exit code 0 = pass, 1 = fail. Rate logic is in `hrq_tools/rate.py` (no ROS, unit tested).

```bash
ros2 run hrq_tools topic_rate.py --ros-args \
  --params-file $(ros2 pkg prefix hrq_tools)/share/hrq_tools/config/topic_rate.yaml \
  -p topic:=/camera/image_raw -p msg_type:=sensor_msgs/msg/Image -p min_rate_hz:=15.0
```

`config/topic_rate.yaml`: `topic`, `msg_type`, `window_s` (10.0 s), `min_rate_hz` (15.0),
`first_message_timeout_s` (10.0 s), `reliability` (`reliable` or `best_effort`), `qos_depth` (5).

### `teleop_latency.py` (SYS-PRF-04, SYS-PRF-05)
Measures the control chain end to end by injecting `sensor_msgs/Joy` messages, so run the teleop
launch with `enable_joy:=false` (no real controller) and the safety filter. Each trial:
1. reset the e-stop and re-arm the filter (enable button with a neutral stick), then idle;
2. **drive**: enable button + full forward stick; time until `cmd_topic` carries forward speed
   above `moving_epsilon` (SYS-PRF-04, limit `max_drive_latency_ms`);
3. **e-stop** while driving; time until `cmd_topic` is zero (SYS-PRF-05, limit `max_estop_latency_ms`).

It reports min, median and max per measurement and passes only when every trial responded and the
**max** is within the limit. Exit code 0 = pass, 1 = fail. Statistics are in
`hrq_tools/latency.py` (no ROS, unit tested). Wall-clock timing; the sim clock is not used.

```bash
ros2 run hrq_tools teleop_latency.py --ros-args \
  --params-file $(ros2 pkg prefix hrq_tools)/share/hrq_tools/config/teleop_latency.yaml
```

| Topic (default) | Direction | Type |
|---|---|---|
| `/joy` | publishes | sensor_msgs/Joy |
| `/cmd_vel` | subscribes | geometry_msgs/Twist |

`config/teleop_latency.yaml`: `joy_topic`, `cmd_topic`, `joy_buttons` (13) and `joy_axes` (6) (the
shape of the injected message), `enable_button` (5), `forward_axis` (1), `estop_button` (1),
`reset_button` (9) (must match `hrq_teleop/config/dualsense.yaml`), `trials` (20),
`max_drive_latency_ms` (200), `max_estop_latency_ms` (100), `moving_epsilon` (0.01 m/s),
`publish_rate_hz` (20), `response_timeout_s` (2.0), `discovery_wait_s` (2.0).

### `terrain_report.py` (SYS-SIM-02)
Reads a gazebo_terrain_generator result (`.zip` or unpacked folder: a `.world` file with an
inline `<heightmap>` and its 16-bit PNG) and reports the extent, metres per pixel, bit depth,
elevation range, slope percentiles and the share of flat, rolling and steep ground. Exit code
0 = 16-bit, both sides within the extent limits and every slope class above its minimum share;
1 otherwise. No ROS topics. Logic in `hrq_tools/terrain.py` (no ROS, unit tested); M2 T3 reuses it
for per-zone slopes.

```bash
ros2 run hrq_tools terrain_report.py --ros-args \
  --params-file $(ros2 pkg prefix hrq_tools)/share/hrq_tools/config/terrain_report.yaml \
  -p terrain:=$HOME/hrq_data/terrain_raw/<name>.zip
```

`config/terrain_report.yaml`: `terrain` (path), `flat_max_deg` (5), `rolling_max_deg` (15),
`steep_min_deg` (20), `required_bit_depth` (16), `min_extent_m` (150), `max_extent_m` (300),
`min_flat_share` (0.10), `min_rolling_share` (0.10), `min_steep_share` (0.03).

## Parameters
`config/check_motion.yaml`:

| Parameter | Default | Meaning |
|---|---|---|
| `cmd_vel_topic` | `/cmd_vel` | velocity command topic |
| `odom_topic` | `/odom` | odometry topic to measure |
| `linear_speed` | 0.3 | forward speed sent, m/s |
| `duration_s` | 3.0 | how long to drive, s (sim time with `use_sim_time`) |
| `settle_s` | 1.0 | wait after stopping before reading the end pose, s |
| `min_distance_m` | 0.5 | the robot must move strictly more than this, m |
| `odom_timeout_s` | 60.0 | wall-time limit for odometry, clock and the drive itself, s |
| `rate_hz` | 20.0 | command publish rate, Hz |
| `min_subscribers` | 1 | drive only after this many subscribers matched the command publisher (2 if you also record the topic) |
