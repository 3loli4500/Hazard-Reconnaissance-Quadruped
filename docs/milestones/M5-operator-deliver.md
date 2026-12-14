# M5 — Operator view and delivery

| | |
|---|---|
| Branch | `m5-deliver` |
| Release | `v1.0.0` |
| Gate | **Gate 3**: acceptance review against every BRD KPI |
| Requirements | SYS-OPV-01..06, SYS-VID-02, SYS-PRF-03, SYS-MOD-04, SYS-MOD-05, SYS-MOD-11, SYS-MOD-12, SYS-TEL-04, SYS-ENV-02..04, SYS-CM-10 |

## Goal
An operator interface that is clearly **not** the developer view: a purpose-built screen for the
person driving the robot. Then package everything so a stranger can run it, prove the
platform-independence claim with a second robot profile, and run the acceptance review.

## Developer view vs operator view

| | Developer view (exists since M1) | Operator view (this milestone) |
|---|---|---|
| Who | Me, while building and debugging | The person driving the robot in the field |
| Tool | Foxglove layout + RViz (`hrq_bringup/devview/`) | `hrq_operator` web app in any browser |
| Shows | Every topic, TF tree, raw + depth images, logs, parameters | Annotated video, safety state, alerts, connection status |
| Design | Dense, configurable | Big, simple, high-contrast, no ROS words, works on a tablet |

## Tasks

### T1 — Operator web app  `[SYS-OPV-01..05, SYS-VID-02]`
1. `hrq_operator` is one C++ node that serves a static web app (plain HTML/CSS/JS, no build step),
   the system state as JSON and the annotated video, all at one address and read-only (D-045).
   Everything is local: the robot may have no internet.
2. Layout (one screen, landscape tablet and laptop):
   - **Video**: large annotated camera stream.
   - **Safety banner** from `/hrq/safety/status`: CLEAR (green) / BLOCKED (amber, with "hazard 1.2 m
     away") / NO HAZARD DATA (amber, walking blocked) / E-STOP (red) / LINK LOST (grey). Below the
     video, the state of the enable button.
   - **Alerts list**: newest first, "#4 Anti-tank mine, 3.2 m, front left", with a sound and flash
     for a new hazard until it is acknowledged. Measure the time from a hazard being fully in view
     and close enough to be listed to the alert: at most 1.5 s (SYS-PRF-03).
   - No hazard map and no export button: both are deferred (D-043).
3. Connection handling: auto-reconnect; if data stops, show LINK LOST rather than stale values.
4. The host/port come from config, so it runs on a separate computer on the network (SYS-OPV-04).
5. Show me screenshots at each step (headless browser) so I can review the design.

**Check:** I drive the full test route using only the DualSense and the operator page on a
second device; all three panels update; no raw topic names appear anywhere in the UI.

### T2 — Any robot, any world, speed argument  `[SYS-MOD-04, SYS-MOD-05, SYS-MOD-11, SYS-MOD-12, SYS-TEL-04, KPI-5]`
1. **Robot:** add `config/robots/rover_sim.yaml`, a simple four-wheeled rover with another camera and
   other topic names (D-048). `git diff --stat` must show **zero changes** in `hrq_teleop`,
   `hrq_perception`, `hrq_mapping`, `hrq_safety`, `hrq_operator`. Guide: `docs/adding_a_robot.md`.
2. **World:** one command builds a world from an elevation file, next to the existing ones (D-049).
   Guide: `docs/adding_a_world.md`.
3. **Speed:** `max_speed:=<m/s>` sets the top speed, up to the limit tested for the robot.

**Check:** `system_check.py` passes for both robots in both the demo world and a second world
(4 of 4): the robot stands, moves and sends video, a real mine is listed, and walking at it is blocked.

### T3 — Docker and README  `[SYS-ENV-03, SYS-ENV-04, KPI-6]`
1. `docker/Dockerfile` (Jazzy + Gazebo Harmonic + deps; GPU through NVIDIA Container Toolkit; X11 for
   the Gazebo window) and `docker/compose.yaml`: `docker compose up` starts the full demo.
2. README: what HRQ is (3 lines + GIF), architecture diagram, quick start (Docker), native
   install, how to drive (controller map), operator vs developer view, KPI results table, links to docs.
3. Time a clean setup following only the README (target ≤ 30 min). I do the timing run.

### T4 — Acceptance run  `[Gate 3, KPI-1..7]`
1. Re-run the KPI-4 check on `main` with the release candidate, and collect KPI-5 to KPI-7. Report
   KPI-1 to KPI-3, BR-05 and BR-08 as deferred, not as passed (D-043). Results go into
   `docs/test_reports/acceptance.md`: every BR-xx with pass/fail and evidence links.
2. Update the traceability matrix in `docs/syrs.md` with final status.

### T5 — Demo video (me, with your help)
≤ 3 minutes: problem → architecture → drive with DualSense → hazard detected → blocked
forward, backward and sideways → operator vs developer view → second robot profile → KPI table. You prepare a shot list and
any launch presets; I record.

### T6 — Release `v1.0.0`
Run `/close-milestone M5 v1.0.0`. The release notes summarise all KPIs.

## Gate 3 checklist
- [x] All Must BRD requirements pass; BR-06, BR-07 and BR-10 all pass (BRD success rule with BR-08
      deferred, D-043). BR-01, BR-07 and BR-10 are accepted without a tablet drive and a timed setup (D-051)
- [x] Operator view is separate from the developer view, and usable on another device (not checked on a
      tablet, accepted: D-051)
- [x] Second robot profile runs with zero code changes in robot-agnostic packages
- [x] Docker one-command start; README setup ≤ 30 min (not timed, accepted: D-051)
- [ ] Acceptance report (done) and demo video (done, four clips) done; `v1.0.0` released
