# M4 — Hazard list and safety stop: the robot won't walk onto a detected mine

| | |
|---|---|
| Branch | `m4-map-safety` |
| Release | `v0.4.0` |
| Gate | None (KPI-4 measured here) |
| Requirements | SYS-MAP-01..03, SYS-SAF-01..04, SYS-PRF-07, SYS-PRF-10 |

## Goal
When a mine is detected, its position goes on a list. The safety filter blocks walking towards any
mine on that list, in whichever direction the robot is driven. The full hazard map and everything
built on it wait until the project is extended (D-043).

```
detector boxes + depth + robot position  ->  hazard list  ->  safety filter  ->  robot
```

## Robot position: simulator now, GNSS on a real robot
Both nodes read the robot's position from one `nav_msgs/Odometry` topic, named by `topics.pose` in
the robot profile. **In the simulation this is the simulator's true pose. That is for the simulation
only: a real robot will use GNSS** (D-044). Only the topic name in the profile changes, not the code.
A stop at 1.5 m needs accurate GNSS (RTK, a few centimetres; plain GNSS is off by metres) and a
heading source, fused into that one topic.

## Tasks

### T1 — Hazard list  `[SYS-MAP-01..03]`
1. `hrq_mapping/hazard_list_node` (C++): match each `/hrq/detections` message with the depth image of
   the same moment.
2. Position: median depth in the middle of the box, then the camera parameters, then the camera
   mount, then the robot's position at that moment. Skip boxes without valid depth or farther than
   `max_range_m` (5 m).
3. A detection within `merge_radius_m` (0.75 m) of a known spot counts as the same hazard, whatever its class.
   After `confirm_count` (3) sightings the spot is on the list and stays there until a restart.
4. Publish `/hrq/hazards` (`HazardArray`) for every detector message, also when the list is empty:
   "nothing found" differs from "no data".
5. Unit tests for the position maths and the list, without ROS.

**Check:** unit tests pass; live, a mine the robot walks up to appears on `/hrq/hazards`.

### T2 — Safety block  `[SYS-SAF-01..04, SYS-PRF-07, SYS-PRF-10]`
Extend the M1 `safety_filter` (the e-stop and command timeout rules stay first):
1. **Blocked** when a listed hazard is within `block_distance_m` (1.5 m) and within
   `block_half_angle_deg` (30°) either side of the **direction of travel**: forward, backward,
   sideways or diagonal. Walking stops; turning passes.
2. Walking in any other direction stays allowed, so the operator can always move away.
3. No hazard list or no robot position for `hazard_timeout_s` (2 s): walking is blocked in every
   direction until it returns (STALE). Turning passes.
4. `/hrq/safety/status` reports the state and the nearest listed hazard.
5. With `enable_perception:=false` or `enable_mapping:=false` there is no list, so hazard blocking is
   off and the launch says so.

**Check:** unit tests for every direction and the boundaries. One headless run with 10 approaches to
real mines (4 forward, 2 backward, 2 left, 2 right): all blocked, and the robot can walk away each
time (KPI-4). Then I confirm with the DualSense.

### T3 — Close the milestone
Run `/close-milestone M4 v0.4.0`.

## Known limits
- The camera only looks forward. A mine it never saw is not on the list, so the robot can still back
  or sidestep onto it.
- A false detection seen three times in one spot stays on the list until a restart.
- The 30° rule stops the robot walking at a mine. It does not guarantee that the feet stay clear if
  someone deliberately circles in closer and closer.

## Done checklist
- [x] Hazard list and safety filter are robot-agnostic (frames and topics from params)
- [x] Walking towards a listed hazard is blocked forward, backward and sideways; turning and walking
      away allowed; missing data blocks
- [x] KPI-4 report in `docs/test_reports/`
- [x] Docs say that the simulator pose is for the simulation and a real robot uses GNSS
- [ ] `v0.4.0` released

## Out of scope for M4 (deferred to the extension, D-043)
The full mapper with map markers and CSV export, the route driver and mobility report (#34), the KPI
scripts for KPI-1 to KPI-3 (#35). Also: the operator UI (M5), autonomous avoidance or path planning,
and #11 (moving without a working e-stop signal).
