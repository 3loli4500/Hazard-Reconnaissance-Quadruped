# Demo video: shot list

The demo for `v1.0.0` is four short clips in [docs/videos/](videos/) (D-051). This list is for a longer, narrated video,
if one is wanted later.

At most 3 minutes (BR-11). Record the screen at 1920 x 1080. Speak the text in the last column or put it on
screen. Before recording: close other simulators, plug in the DualSense, turn the sound of the operator page on.

| # | Length | Show | Say |
|---|---|---|---|
| 1 | 0:15 | `docs/images/operator.gif`, then the BRD title | Finding landmines by hand puts people in danger. HRQ lets an operator do it from a distance |
| 2 | 0:20 | The diagram in the README | The controller never reaches the robot directly. Every command passes the safety filter |
| 3 | 0:25 | Simulator window left, operator page right. Drive forward, sideways, turn | Real elevation data, a walking Go2, live video |
| 4 | 0:25 | Operator page full screen. From the start, turn right by 90 degrees: the first shell is 4 m away. Walk towards it | The detector finds it, the page raises an alert with name, distance and direction |
| 5 | 0:30 | Same mine. Push the stick at it: forward, then turn and try backward, then sideways. Walk away | Blocked at 1.5 m in every direction, and turning and walking away always work |
| 6 | 0:10 | Press Circle, then Options | Emergency stop |
| 7 | 0:15 | Foxglove with the developer view, then the operator page again | Developers see everything, the operator sees only what they need |
| 8 | 0:20 | The rover on the same terrain, walking at the same mine | Another robot, other topics, another camera: one profile, no code change |
| 9 | 0:20 | The results table in the README | What was measured, and what is deferred |

## Commands
```bash
# shots 3 to 7
ros2 launch hrq_bringup hrq.launch.py enable_devview:=true
# shot 8
ros2 launch hrq_bringup hrq.launch.py robot:=rover_sim
```
Operator page: <http://localhost:8090>. Foxglove: `ws://localhost:8766` with the layout
`src/hrq_bringup/devview/hrq_dev.json`.

If the robot falls at the start (seen once in 10 starts), stop and launch again.
