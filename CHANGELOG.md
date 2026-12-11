# Changelog

All notable changes are documented here. Format: [Keep a Changelog](https://keepachangelog.com/en/1.1.0/);
versions follow [Semantic Versioning](https://semver.org/). Each milestone is one minor release.

## [Unreleased]

## [0.1.0] - 2026-12-11
M1 Foundation: the simulated Go2 walks in Gazebo under DualSense control through the HRQ safety
filter, and the RGB-D camera streams into ROS 2. Gate 1 passed; evidence in
[docs/test_reports/M1.md](docs/test_reports/M1.md).

### Features
- Ten ROS 2 packages under `src/` with READMEs; custom messages `Hazard`, `HazardArray`,
  `SafetyStatus` (CLEAR, BLOCKED, ESTOP, STALE) in `hrq_interfaces` [SYS-MOD-01, SYS-MOD-02, SYS-MOD-10].
- Go2 simulation from the project fork pinned in `hrq.repos` (CHAMP vendored) [SYS-SIM-01, SYS-MOD-09].
- `hrq_sim`: RGB-D camera overlay on the unchanged upstream model, 640x480 at 20 Hz, raw, depth,
  camera_info and compressed streams; wraps the upstream launch [SYS-SIM-05, SYS-VID-02, SYS-PRF-01].
- `hrq_teleop`: DualSense mapping (R1 deadman, left stick move, right stick turn, Circle e-stop,
  Options reset; USB and Bluetooth) and a C++ latched e-stop node [SYS-TEL-01, SYS-TEL-03, SYS-ENV-06].
- `hrq_safety`: C++ safety filter between teleop and the robot: pass-through, e-stop, 0.5 s
  command timeout, re-arm only after a neutral stick, status on `/hrq/safety/status`
  [SYS-TEL-02, SYS-TEL-03, SYS-PRF-04, SYS-PRF-05].
- `hrq_bringup`: robot profile `go2_sim.yaml` with every robot-specific value, profile loader
  with validation, one-command launch `hrq.launch.py` with `enable_*` switches and localhost
  discovery by default [SYS-MOD-03, SYS-MOD-07, SYS-MOD-08].
- Read-only Foxglove developer view (`enable_devview:=true`, layout in `hrq_bringup/devview/`)
  [SYS-OPV-06].
- `hrq_tools`: `check_motion.py`, `topic_rate.py`, `teleop_latency.py` checks [SYS-SIM-01,
  SYS-PRF-01, SYS-PRF-04, SYS-PRF-05].

### Fixes
- `check_motion` waits until subscribers have matched before driving; drives through the safety
  filter were cut short by DDS discovery [SYS-SIM-01].
- Robot profile path escaped in the `hrq_bringup` package description [SYS-MOD-10].

### Docs
- Project documents (BRD, SyRS, milestones, decision log), CI workflow, PR template, Git LFS rules.
- Requirement changes: STALE state in `SafetyStatus` [SYS-SAF-03]; C++ for safety- and
  timing-critical nodes [SYS-ENV-02]; the safety filter is always on [SYS-MOD-07].
- Decisions D-009 to D-018; dependency licences in `docs/licenses.md` [SYS-ENV-07].
- README quick start; Bluetooth notes in `hrq_teleop` [SYS-ENV-04, SYS-TEL-01].

### Known limitations
- CHAMP odometry under-reports distance by about 35 % (#9); camera image shakes while walking (#10).
- Missing e-stop signal is treated as "not pressed" (#11, M4).
- Developer view has no point cloud (#12).
