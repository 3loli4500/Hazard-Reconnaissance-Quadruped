# M4 — Hazard map and safety: detections change how the robot moves

| | |
|---|---|
| Branch | `m4-map-safety` |
| Release | `v0.4.0` |
| Gate | None (KPI-1 to KPI-4 measured here, re-run at acceptance) |
| Requirements | SYS-MAP-01..05, SYS-SAF-01..04, SYS-PRF-03, SYS-PRF-07..10, SYS-SIM-04 (route driver), SYS-SIM-06 (mobility report) |

## Goal
Turn per-frame detections into a list of **confirmed** hazards with map positions, and make
the safety filter refuse forward motion toward them, while backing away and turning still work.

## Tasks

### T1 — Hazard mapper  `[SYS-MAP-01..05]`
1. `hrq_mapping/mapper_node`: synchronise `/hrq/detections` with `/camera/depth/image_raw`
   (`message_filters` ApproximateTime on the image stamp) and `/camera/camera_info`.
2. Position: median depth inside the central part of the box → back-project with the camera
   intrinsics → transform to `map` with tf2 at the image time. Reject invalid depth.
3. Association (pure module): a detection within `merge_radius` (default 0.75 m) of a known
   hazard of the same class updates it (running average, observation count, last seen);
   otherwise it creates a tentative hazard. **Confirmed** after `confirm_count` (default 3)
   observations. Tentative hazards not seen for `forget_after_s` are dropped.
4. Publish `/hrq/hazards` (`HazardArray`, confirmed only, 2 Hz, reliable + transient_local) and
   `/hrq/hazards/markers` (IDs as labels).
5. Export: `~/export` service and on shutdown → CSV (id, class, x, y, z, confidence, observations,
   first_seen, last_seen) in `~/hrq_data/runs/<timestamp>/hazards.csv`.
6. Unit tests: back-projection maths against hand-computed cases; association and confirmation.

**Check:** on the test route, confirmed hazards appear as markers close to their true places.

### T2 — Safety filter, full version  `[SYS-SAF-01..04, SYS-PRF-07]`
Extend the M1 `safety_filter` (keep the e-stop and teleop timeout logic):
1. Transform confirmed hazards into `base_link`. **Blocked** when any hazard is within
   `block_distance` (1.5 m) and inside ±`block_half_angle` (30°) of the heading.
2. When blocked: clamp forward `linear.x` to ≤ 0. Backward, turning and sideways stay allowed.
3. Watchdog: no `/hrq/hazards` for `hazard_timeout_s` (2 s) → block forward until data returns.
4. Publish `/hrq/safety/status` (`SafetyStatus`: CLEAR / BLOCKED / ESTOP / STALE, nearest hazard id
   and distance) at 2 Hz and on every change.
5. All of it in a pure decision module with a table of unit test cases (inside/outside cone,
   at the boundary, reverse allowed, stale data, e-stop priority).

**Check:** unit tests pass; live: walking toward a confirmed hazard stops at ≈ 1.5 m and the
robot can back away (I confirm with the DualSense).

### T3 — Route driver  `[SYS-SIM-04]` (moved from M2 T5, D-034)
1. `hrq_tools/route_driver`: a C++ node (D-028) that walks `hrq_worlds/config/test_route.yaml`
   (read with yaml-cpp) by publishing `/hrq/cmd_vel_teleop`, so every command still passes the
   safety filter. Turn towards the next waypoint, then walk with a simple heading controller.
   This is a **test tool** for repeatable KPI runs, not an autonomy feature.
2. `hrq_tools` becomes a mixed ament_cmake + ament_cmake_python package; the steering logic is a
   ROS-free library tested with gtest.
3. Decide first (with me): steer by the simulator's true pose or by the robot's own estimate.
   In M1 the estimate reported about 35% too little distance (#9), which speaks for the true pose.

4. Mobility report (moved from M2 T6, D-036) `[SYS-SIM-06, BR-08]`: from the driver's runs,
   record pass or fail per zone (flat, rolling, steep beside the embankment, plus one climb over
   it) with the failure mode (slips, stalls, falls) in `docs/test_reports/mobility.md`. If a zone
   fails, adjust the route to avoid it and say so in the report.

**Check:** the driver completes the route headless (or reports exactly where it fails), and the
mobility report has a result for every zone.

### T4 — KPI evaluation scripts  `[SYS-PRF-03, SYS-PRF-08..10]`
In `hrq_tools/scripts/`, each writes a Markdown result into `docs/test_reports/`:
- `kpi_detection.py` — KPI-1 (≥ 85% of hazards that entered the view were confirmed) and
  KPI-2 (≤ 2 false confirmed hazards per run), over 3 runs of the route driver (T3).
- `kpi_map.py` — KPI-3: share of confirmed hazards within 1.0 m of `hazards.yaml` (target ≥ 90%).
- `kpi_safety.py` — KPI-4: 10 scripted approaches toward hazards; every one must be blocked.
- Per-image check along the route, moved from M3 T4 (D-041, #27): hazards in view that were
  detected, and false detections on distractors.
- Also report alert latency (hazard fully in view → confirmed), target ≤ 1.5 s (SYS-PRF-03).

**Check:** all four KPI reports generated. If a KPI misses, report it honestly with the cause
and proposed fix. Don't tune thresholds just to pass without telling me.

### T5 — Close the milestone
Run `/close-milestone M4 v0.4.0`.

## Done checklist
- [ ] Mapper and safety filter are robot-agnostic (frames and topics from params)
- [ ] Confirmed hazards on the map; CSV export works
- [ ] Forward motion blocked near hazards; reverse and turning allowed; watchdog works
- [ ] Route driver walks the test route; mobility report per zone
- [ ] KPI-1..KPI-4 reports in `docs/test_reports/`
- [ ] `v0.4.0` released

## Out of scope for M4
The operator UI (M5). Autonomous avoidance or path planning.
