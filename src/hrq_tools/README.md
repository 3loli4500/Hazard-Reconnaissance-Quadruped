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
