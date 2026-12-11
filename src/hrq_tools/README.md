# hrq_tools

Data capture, automatic labelling, model training, route driving and KPI evaluation scripts.

Status: M1 T2 adds `check_motion.py`. More scripts come in M2 to M5.

## Topics
Defaults from the SyRS "Interface requirements". Every name is a parameter or a remap.

Scripts list their own topics and arguments in `--help`.

## Scripts

### `check_motion.py` (SYS-SIM-01)
Publishes a forward velocity for a fixed time and checks that odometry moved more than a
threshold. Exit code 0 = pass, 1 = fail or timeout. Decision logic is in
`hrq_tools/motion_check.py` (no ROS, unit tested).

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
