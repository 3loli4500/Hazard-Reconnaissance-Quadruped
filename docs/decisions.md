# Decision log

One entry per decision that had real alternatives. Newest at the bottom. Never delete an entry;
supersede it with a new one.

| ID | Date | Decision | Alternatives considered | Reason | Requirements |
|---|---|---|---|---|---|
| D-001 | 2026-12-09 | Simulate in Gazebo Harmonic, not Isaac Sim or a custom simulator | Isaac Sim, MuJoCo, custom tool | Available GPU is below Isaac Sim's needs; Gazebo is native to ROS 2 Jazzy and a working Go2 package exists | SYS-ENV-01 |
| D-002 | 2026-12-09 | Walk with the CHAMP controller from the upstream Go2 package | Write a controller; RL policy | Not feasible in 5 days; RL walking is a future phase. Known limit on rough terrain, reported under BR-08 | SYS-SIM-01 |
| D-003 | 2026-12-11 | Use upstream through a fork of khaledgabr77/unitree_go2_ros2, pinned by commit | Vendor the code; depend on upstream directly | Lets us make small, logged fixes on a `hrq` branch while keeping upstream history and licensing clear | SYS-MOD-09 |
| D-004 | 2026-12-11 | Sony DualSense is the reference controller | Keyboard, Xbox pad | Available hardware; supported by the Linux kernel driver and `joy` | SYS-ENV-06 |
| D-005 | 2026-12-11 | Build terrain from real elevation data with gazebo_terrain_generator | Hand-made heightmap; procedural noise | Realistic ground and a stronger story; tile licence to be checked in M2 | SYS-SIM-02 |
| D-006 | 2026-12-09 | RGB-D camera in simulation for hazard positions | Flat-ground projection of 2D boxes | Hilly terrain breaks flat-ground projection; KPI-3 needs 1 m accuracy | SYS-SIM-05, SYS-MAP-01 |
| D-007 | 2026-12-11 | Operator view is a separate web app (`hrq_operator`); developer view stays Foxglove/RViz | One Foxglove layout for both | Operators need a simple, purpose-built screen; developers need everything | SYS-OPV-05, SYS-OPV-06 |
| D-008 | 2026-12-09 | Ultralytics YOLO as the first detection backend, behind a backend interface | yolo_ros (GPL-3.0); YOLOX (Apache-2.0) | Fastest path to a trained model; AGPL-3.0 accepted for the PoC and isolated so it can be replaced | SYS-DET-03, SYS-ENV-07 |
| D-009 | 2026-12-11 | The GitHub repository `hrq` is private; the repository license is deferred while HRQ is a proof of concept | Public repo for portfolio use; choose Apache-2.0 or MIT now | Customer confidentiality at PoC stage; the license is chosen before any release outside the project, taking the AGPL-3.0 backend (D-008) into account | SYS-CM-01 |
| D-010 | 2026-12-11 | The repository root is the colcon workspace `~/HRQ_ws`; AI-assistant working files (`CLAUDE.md`, `.claude/`, `KICKOFF.md`, the starter kit) stay local and are git-ignored | Repo at `~/hrq`; push the assistant files with the code | Keeps the repository to project deliverables: docs, code, CI and build configuration | SYS-CM-01, SYS-CM-09 |
| D-011 | 2026-12-11 | `main` is not protected by GitHub branch protection; "no direct commits to `main`, merge only through pull requests with CI green" is kept as a working rule instead. SYS-CM-02 is partly met (process, not enforced) | Upgrade to GitHub Pro; make the repository public (reverses D-009) | Branch protection on a private repository needs a paid plan (GitHub API: HTTP 403). Not worth the cost for a 5-day PoC; CI still runs on every pull request | SYS-CM-02 |
