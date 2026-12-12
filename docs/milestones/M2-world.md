# M2 — World: real-elevation terrain, hazards and the test route

| | |
|---|---|
| Branch | `m2-world` |
| Release | `v0.2.0` |
| Gate | None (Gate 2 is at the end of M3) |
| Requirements | SYS-SIM-02, SYS-SIM-03, SYS-SIM-04, SYS-SIM-06, SYS-PRF-06, SYS-MOD-08 |

## Goal
A ~50 m × 50 m world (D-031; first ~200 m, then ~100 m) built from real elevation data, with three terrain zones and rocks over the whole map (D-032), at least 10
hazards plus look-alike distractor objects, a fixed test route, and a recorded verdict on where
the robot can and cannot walk. Hazard positions come from one ground-truth file that every
later KPI script scores against.

## Tool
[gazebo_terrain_generator](https://github.com/saiaravind19/gazebo_terrain_generator): a local web
app (`uv sync`, `uv run scripts/server.py`, open `http://localhost:8080`). You draw an area on a map,
set a spawn point, and it produces a ready Gazebo Harmonic world (`.zip`) with a heightmap and
satellite texture. Drawing the area is a GUI step, so **I do it**; you install and integrate.

## Tasks

### T1 — Install the generator and pick the area  `[SYS-SIM-02]`
1. Clone the generator outside `src/` (e.g. `~/tools/`), record its license in `docs/licenses.md`.
2. **Check the map tile source's terms** (the default is a Google satellite tile URL). The repo is
   public, so we either use a tile source whose license allows redistribution, or commit only the
   heightmap and use a plain ground texture. Bring me the options; log the choice as a decision.
3. Help me choose terrain: about 200 m × 200 m with flat ground, rolling hills and at least one
   steep slope (I draw it). Generate at 16-bit heightmap precision.

**Check:** the generated `.zip` is in `~/hrq_data/terrain_raw/` (not committed).

### T2 — Integrate the terrain into `hrq_worlds`  `[SYS-SIM-02, SYS-PRF-06]`
1. Move the terrain model into `hrq_worlds/models/` and the world into `hrq_worlds/worlds/`.
   Set `GZ_SIM_RESOURCE_PATH` via the package's environment hook, so no absolute paths exist.
2. `hrq_bringup` gets a `world:=` launch arg; the robot profile sets the spawn pose.
3. Confirm collision matches the visual terrain (the robot stands on it, does not sink or float).
4. Measure the real-time factor with the camera and all M1 nodes running.

**Check:** headless launch loads the world; `check_motion.py` passes on the flat zone;
real-time factor ≥ 0.5 (if not, reduce heightmap resolution or texture size and log it).

### T3 — Terrain zones  `[SYS-SIM-02]`
Mark the zones in `hrq_worlds/config/zones.yaml` (name, polygon or centre + radius):
flat, rolling hills, steep slope. Natural terrain gives flat and hills; the steep slope is an
artificial embankment (D-024). Rocks are scattered over the whole map by a seeded script
(in-house models, D-025); the separate rocky zone was dropped at the T4 review (D-032).

**Check:** a script prints each zone's average slope from the heightmap; I confirm it visually.

### T4 — Hazard and distractor models  `[SYS-SIM-03]`
1. Build simple in-house models (no license questions): 3 hazard classes, e.g. a round anti-tank
   style disc (~30 cm), a small anti-personnel disc (~8 cm) and a cylindrical "UXO" shell.
   Plain colours/textures, realistic sizes, sitting on the surface.
2. Distractors (not hazards) for false-alert testing: rocks, a can, a plastic bottle, a tyre.
3. **Single source of truth:** `hrq_worlds/config/hazards.yaml` lists every object
   (id, class, x, y, yaw, is_hazard). A script places them on the terrain surface (z from the
   heightmap) and writes the world includes. ≥ 10 hazards along the route, ≥ 6 distractors.
   (Built: 30 hazards and 16 distractors spread over the whole map, D-033.)

**Check:** `hazards.yaml` and the world agree (script compares spawned model poses with the file).

### T5 — Test route  `[SYS-SIM-04]`
1. `hrq_worlds/config/test_route.yaml`: ordered waypoints visiting every zone and passing within
   camera view of every hazard (route passes ~2–3 m beside each hazard, never over it).
   (Built: written by `plan_route.py`, 296 m past all 30 hazards at 2.5 m; rules in D-035.)
2. The route driver moves to M4 (D-034): a C++ node there, before the KPI scripts that need it.

**Check:** `route_check.py --png <file>` passes: every hazard passed once and in view, every zone
visited, all clearances kept; the map image is checked by eye.

### T6 — Mobility report  `[SYS-SIM-06, BR-08]`
Drive each zone (my manual DualSense run along the test route; the driver comes in M4, D-034)
and record pass/fail with the failure
mode (slips, stalls, falls) in `docs/test_reports/M2_mobility.md`. If a zone fails, adjust the
route to avoid it (expected for CHAMP on steep or rocky ground) and say so in the report.

### T7 — Close the milestone
Run `/close-milestone M2 v0.2.0`.

## Done checklist
- [ ] World from real elevation data loads headless and in the GUI; RTF ≥ 0.5
- [ ] 3 zones defined (D-032); ≥ 10 hazards + ≥ 6 distractors placed from `hazards.yaml`
- [ ] Test route defined and checked (route driver in M4, D-034)
- [ ] Mobility report written
- [ ] Tile/texture license decision logged; nothing unlicensed committed
- [ ] `v0.2.0` released

## Out of scope for M2
Detection, mapping, blocking, operator UI. No autonomy beyond the test route driver.
