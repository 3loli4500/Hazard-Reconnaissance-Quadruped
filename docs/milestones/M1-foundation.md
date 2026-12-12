# M1 — Foundation: fork, simulation, DualSense, camera

| | |
|---|---|
| Branch | `m1-foundation` |
| Release | `v0.1.0` |
| Gate | **Gate 1**: the robot walks in Gazebo under DualSense control and camera video is live |
| Requirements | SYS-SIM-01, SYS-SIM-05, SYS-TEL-01..03, SYS-VID-01, SYS-PRF-01, SYS-PRF-04, SYS-PRF-05, SYS-MOD-01..03, SYS-MOD-07..10 (skeleton), SYS-CM-01..09, SYS-ENV-01, SYS-ENV-06 |
| If the gate fails | Cut scope to Must requirements only (BRD risk table) and tell me before M2 |

## Goal
A working, versioned base: the repo with CI, the forked Go2 simulation building and walking,
the DualSense driving it through our own teleop and safety pass-through, and an RGB-D camera
streaming into ROS 2. Every later milestone builds on this without restructuring.

## Prerequisites (done by me before the session)
- Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic installed; `gz sim shapes.sdf` opens.
- `gh auth status` is logged in; Git LFS installed; repo `hrq` exists and this kit is pushed to `main`.
- DualSense connected (USB for the first test). `ls /dev/input/js*` shows a device.

## Tasks

### T1 — Repository skeleton and CI  `[SYS-CM-01..09, SYS-MOD-01, SYS-MOD-10]`
1. Create the 10 packages under `src/` (`ros2 pkg create`): `hrq_interfaces` as `ament_cmake`,
   the rest `ament_python`. Each gets `config/`, `launch/` (where relevant), `test/`, README stub.
2. In `hrq_interfaces`, define `Hazard.msg`, `HazardArray.msg`, `SafetyStatus.msg` exactly as
   the SyRS "Custom messages" section describes.
3. Confirm `.github/workflows/ci.yml` runs on the draft PR.
4. ~~Set branch protection on `main` (PRs required, CI must pass) with `gh api`; show me the command first.~~
   Not available on a free private repository; replaced by a working rule (D-011).

**Check:** `colcon build` passes with all 10 packages; CI is green on the draft PR;
`ros2 interface show hrq_interfaces/msg/HazardArray` prints the message.

### T2 — Fork and pin the Go2 simulation  `[SYS-SIM-01, SYS-MOD-09]`
1. Fork: `gh repo fork khaledgabr77/unitree_go2_ros2 --clone=false`. Create branch `hrq` in the fork.
2. Record the upstream license in `docs/licenses.md` (and CHAMP's). Flag anything copyleft to me.
3. Read the fork's README for any extra repos it needs (CHAMP etc.). Put the fork (branch `hrq`,
   pinned commit) and every extra dependency into `hrq.repos`.
4. `vcs import src/external < hrq.repos`, `rosdep install`, `colcon build`. List any apt installs
   you need and wait for me to run them.
5. Launch the upstream simulation as documented, then drive it with
   `ros2 run teleop_twist_keyboard teleop_twist_keyboard` (I check visually).
6. Write `hrq_tools/scripts/check_motion.py`: publishes a forward `/cmd_vel` for 3 s headless and
   checks the robot moved more than 0.5 m in `/odom`. Exit code 0/1.
7. Log the fork decision in `docs/decisions.md`: fork pinned by commit, and why (logged as D-012; D-001 was already taken).

**Check:** `check_motion.py` passes headless; I confirm it walks in the GUI.
**Stop if:** the fork doesn't build on Jazzy after one focused attempt. Tell me the errors and options.

### T3 — Camera overlay  `[SYS-SIM-05, SYS-VID-01, SYS-PRF-01, SYS-MOD-03]`
1. In `hrq_sim`, create an overlay xacro that includes the upstream Go2 description and adds a
   `camera_link` on the front with a Gazebo `rgbd_camera` sensor (640×480, ≥15 Hz). Mount pose
   and sensor settings come from `hrq_bringup/config/robots/go2_sim.yaml`, not hard-coded.
2. `hrq_sim` launch: start Gazebo, spawn the overlay robot, start CHAMP as upstream does, and a
   `ros_gz_bridge` (YAML config) for `/camera/image_raw`, `/camera/depth/image_raw`,
   `/camera/camera_info`, `/clock`. Prefer wrapping upstream launch files; if upstream hard-codes its
   description, make the smallest change on the fork's `hrq` branch and log it (D-00x).
3. Publish a compressed stream as well (`image_transport` republish) for remote viewers [SYS-VID-02].

**Check:** `ros2 topic hz /camera/image_raw` ≥ 15 Hz and `/camera/depth/image_raw` ≥ 15 Hz headless,
with the robot walking. `check_motion.py` still passes. I confirm the image in `rqt_image_view`.

### T4 — DualSense teleoperation and e-stop  `[SYS-TEL-01..03, SYS-ENV-06, SYS-PRF-04, SYS-PRF-05]`
1. Map the controller from live data: run `ros2 run joy joy_node` and `ros2 topic echo /joy`, ask me
   to press each control, and record indices. Start from `teleop_twist_joy`'s PS5 config.
   Proposed mapping (confirm with me): left stick = forward/back + sideways, right stick = turn,
   **R1 held = enable (deadman)**, **Circle = emergency stop**, **Options = reset e-stop**.
2. `hrq_teleop/config/dualsense.yaml`: joy + teleop_twist_joy params, output `/hrq/cmd_vel_teleop`.
3. `hrq_teleop` node `estop_node`: watches `/joy`, publishes latched `/hrq/estop` (Bool, reliable,
   transient_local). Pressing e-stop latches true; only reset clears it. Logic in a pure module + tests.
4. `hrq_safety` node `safety_filter` (M1 version): passes `/hrq/cmd_vel_teleop` → `/cmd_vel`, outputs
   zero velocity when e-stop is latched, and zero if no teleop command for 0.5 s. Hazard logic comes
   in M4; design the node so it slots in. Decision logic in a pure module with unit tests.
5. Test Bluetooth as well as USB; note any mapping difference in the README.

**Check:** unit tests pass; a script measures `/joy`→`/cmd_vel` latency ≤ 200 ms and
e-stop→zero velocity ≤ 100 ms; I drive the robot with the DualSense and test e-stop and reset.

### T5 — Bringup and developer view  `[SYS-MOD-03, SYS-MOD-07, SYS-OPV-06]`
1. `hrq_bringup/launch/hrq.launch.py` with args `robot:=go2_sim`, `headless`, and
   `enable_teleop/enable_perception/enable_mapping/enable_operator` (later ones may be no-ops for now).
   ~~`enable_safety`~~: the safety filter always runs (D-017).
2. Robot profile `config/robots/go2_sim.yaml` holds every robot-specific value.
3. Developer view: `foxglove_bridge` launched by `enable_devview:=true`, plus a Foxglove layout
   file in `hrq_bringup/devview/` showing camera, depth, TF, /cmd_vel, /hrq/estop, logs.

**Check:** one command starts sim + teleop + camera + safety pass-through; turning
`enable_teleop:=false` still leaves the sim and camera running.

### T6 — Close the milestone
Run `/close-milestone M1 v0.1.0`. Test evidence goes in `docs/test_reports/M1.md`.

## Gate 1 checklist
- [x] CI green on `main` after merge (checked at release)
- [x] Robot walks under DualSense control, with deadman and e-stop working (I confirm)
- [x] Camera ≥ 15 Hz, depth ≥ 15 Hz, visible in the developer view
- [x] Latency checks pass (PRF-04, PRF-05)
- [x] No robot-specific values outside `hrq_sim` and `hrq_bringup`
- [x] `v0.1.0` tagged and released (checked at release); CHANGELOG, traceability and decisions updated

Evidence: [docs/test_reports/M1.md](../test_reports/M1.md).

## Out of scope for M1
Terrain world, hazards, detection, mapping, hazard-based blocking, the operator UI, Docker.
