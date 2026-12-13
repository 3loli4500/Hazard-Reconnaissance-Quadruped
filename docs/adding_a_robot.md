# Adding a robot

A new robot needs a profile and something that starts it. The teleop, perception, mapping, safety and
operator packages stay as they are (SYS-MOD-04, SYS-MOD-05). This was tested with a four-wheeled rover
next to the Go2 (D-048).

## 1. Write the profile
Copy `src/hrq_bringup/config/robots/rover_sim.yaml` (wheels) or `go2_sim.yaml` (legs) to
`<robot>_sim.yaml` and fill in the robot's values. Every key is explained in the
[hrq_bringup README](../src/hrq_bringup/README.md#robot-profiles). The ones to think about:

- `topics`: use the robot's own topic names. `topics.pose` is its position in the world: the simulator's
  true position in simulation, GNSS on a real robot (D-044).
- `robot.stand_height` and `camera.mount`: the detector was trained with the camera 0.30 m above the
  ground, looking 15 degrees down. The rover's camera, at 0.41 m and 17 degrees, works too. A very
  different height or angle needs new training images ([dataset.md](dataset.md)).
- `teleop.max_linear_y`: 0 for a robot that can't move sideways.
- `teleop.speed_limit`: the fastest speed that passes the check in step 3. Start with the normal speed.

## 2. Say how it starts
`robot.sim_launch` names a launch file in `src/hrq_sim/launch`.

**A robot with wheels** uses `wheeled.launch.py`, which is there already. Add the robot's model to
`src/hrq_sim/urdf` and name it in `robot.model`. Use `rover.urdf.xacro` as the example. The model must:
- take the xacro arguments that `wheeled.launch.py` passes (topics, speeds, camera);
- include `camera.urdf.xacro`, which adds HRQ's camera;
- have Gazebo's `DiffDrive` plugin for driving and `OdometryPublisher` for the true position;
- use `base_link` as the frame of that position. The camera is located from it.

**Any other robot** gets its own launch file, as `go2.launch.py` does. It receives the arguments in
`ROBOT_LAUNCH_ARGS` (`src/hrq_sim/hrq_sim/robot_launch.py`) and must start Gazebo with that world, put
the robot at the spawn point, and serve the `cmd_vel`, `odom` and `pose` topics of the profile plus
`/clock` and the robot's TF frames.

## 3. Check it
```bash
colcon build --symlink-install && source install/setup.bash
colcon test --packages-select hrq_bringup hrq_sim && colcon test-result --verbose
ros2 launch hrq_bringup hrq.launch.py robot:=<robot>_sim headless:=true enable_joy:=false
# in a second terminal:
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 run hrq_tools system_check.py --robot-profile src/hrq_bringup/config/robots/<robot>_sim.yaml
```
The check drives the robot along the test route. It passes when the robot stands, moves and sends video,
two real mines get on the hazard list, and walking at them is blocked. Repeat it with a higher
`max_speed:=` on the launch and `--speed` on the check to find the speed limit.
