# hrq_worlds

Terrain from real elevation data, terrain zones, hazard models and the fixed test route.
Data-only `ament_cmake` package (D-021); its scripts live in `hrq_tools`.

Status: M2. T2 adds the terrain world `hrq_terrain`; T3 adds the four terrain zones (rocks,
steep embankment); T4 adds 12 hazards and 8 distractors. The route comes in T5.

## Contents
| Path | What it is |
|---|---|
| `models/hrq_terrain/` | Gazebo terrain model: 16-bit heightmap, CC0 ground texture (ambientCG Ground037), `model.sdf`, `model.config` |
| `worlds/hrq_terrain.sdf` | world: the terrain, sun and sky, site coordinates, and the systems the robot needs |
| `config/worlds/hrq_terrain.yaml` | world catalogue entry: world file and spawn point with its ground height (read by `hrq_bringup`) |
| `config/zones.yaml` | the four terrain zones (polygons and pass criteria), the rock spec and the embankment spec |
| `models/hrq_rocks/` | 200 seeded rocks of the rocky zone: 8 generated meshes and a CC0 rock texture (ambientCG Rock030), D-025 |
| `models/hrq_embankment/` | artificial earth embankment of the steep zone, 22 deg, 3 m high (D-024) |
| `config/hazards.yaml` | ground truth of the hazard and distractor objects: id, class, x, y, yaw, is_hazard (SYS-SIM-03) |
| `models/hrq_objects/meshes/` | generated meshes of the object classes, at real size (D-029) |

## Terrain zones (SYS-SIM-02)
World metres. The robot spawns at (29, 16), just north of the rocky zone and facing it.
Checked by `ros2 run hrq_tools zone_report.py`:

| Zone | Area (x, y) | Ground |
|---|---|---|
| flat | 10..48, 20..48 (north-east) | mean slope 3.8 deg |
| rocky | 15..40, -15..10 (east) | mean 4.4 deg, 200 rocks 0.08 to 0.45 m |
| steep | 12..40, -42..-22 (south of the rocks) | artificial embankment at (26, -32), 22 deg ramp rising towards +x |
| rolling | -48..-20, -45..15 (west) | mean slope 6.7 deg |

To change a zone, edit `config/zones.yaml`, then:
1. Rebuild the zone models: `ros2 run hrq_tools build_zone_models.py ... -p worlds_dir:=$PWD/src/hrq_worlds`.
2. Run `zone_report.py` to check the zones.
3. Commit the changed files.

`models/hrq_terrain/`, `worlds/` and `config/worlds/` are written by `hrq_tools import_terrain.py`.
`models/hrq_rocks/` and `models/hrq_embankment/` are written by `build_zone_models.py`. Rerun
the tools instead of editing these files by hand. Only the heightmap comes from the terrain generator: never the
satellite texture or the buildings (D-019, D-020).

## Hazards and distractors (SYS-SIM-03)
`config/hazards.yaml` is the single source of truth: every object, its class, position and yaw, and
whether it is a hazard. `hrq_tools build_objects.py` puts each entry on the terrain (z and tilt
from the heightmap, partly buried if `buried` is set) and writes it into `worlds/hrq_terrain.sdf`
between the `hrq:objects` markers, as a static model named after its id (D-030). So
`gz model -m hz_01 -p` gives the true pose of hazard `hz_01` in the running simulation.

| Class | Hazard | Size | Count | Colours |
|---|---|---|---|---|
| `at_mine` | yes | disc 0.32 m x 0.11 m with a fuze | 4 | olive, sand, black |
| `ap_mine` | yes | 0.09 m x 0.05 m with a pressure plate | 5 | green, tan, black |
| `uxo_shell` | yes | shell 0.12 m x 0.45 m, lying | 3 | rust, olive, grey |
| `rock` | no | 0.3 m (scalable), the zone's rock meshes | 2 | rock texture |
| `can` | no | 0.066 m x 0.12 m, lying | 2 | red, silver, blue |
| `bottle` | no | 0.07 m x 0.24 m, lying, see-through | 2 | clear, green, brown |
| `tyre` | no | 0.6 m ring, lying flat | 2 | black, worn |

Where: 6 hazards in the flat zone, 3 in or next to the rocky zone, 3 in the rolling zone; none on
the embankment. The placement rules are checked by both tools: at least 3 m between objects, 5 m
from the spawn point, 1 m from every zone rock, 2 m inside the terrain edge, at least 10 hazards
and 6 distractors. Classes, sizes, colours and rules are in `hrq_tools/config/build_objects.yaml`.

To change an object, edit `config/hazards.yaml`, then:
1. `ros2 run hrq_tools build_objects.py --worlds-dir $PWD/src/hrq_worlds`
2. `ros2 run hrq_tools hazard_check.py --worlds-dir $PWD/src/hrq_worlds` (and with `--live`
   against a running simulation).
3. Commit the changed files.

## Build order
`import_terrain.py` (terrain, world, catalogue) → `build_zone_models.py` (rocks, embankment) →
`build_objects.py` (hazards and distractors). A re-import writes an empty objects block, so run
`build_objects.py` again after it. Rerun the tools instead of editing these files by hand.

When the workspace is sourced, the environment hook adds `share/hrq_worlds/models` to
`GZ_SIM_RESOURCE_PATH`, so worlds use `model://` URIs and no file holds an absolute path.

## Current terrain (provisional, D-020, D-023, D-027)
- **Source:** UKrine, cropped to a 100 m square. The world origin is the crop centre.
  Elevation: SRTM (NASA/USGS) via Mapbox Terrain-DEM.
- **Size:** 100 m x 100 m, 11.6 m relief, 257 x 257 px heightmap (0.39 m/px), spanning x and y
  from -50 to 50 m.
- **Ground:** 45 % flat, 55 % rolling. There is no natural steep slope (steepest 7.6 deg), so the
  steep zone is an artificial embankment (D-024). Replacement is tracked in #21.
- **Spawn:** (29, 16), facing south towards the rocky zone; ground z 1.083 m (D-026).
- **Import command:** the one below, with
  `-p crop_size_m:=100.0 -p crop_center_x:=-142.0 -p crop_center_y:=91.0`
  `-p spawn_center_x:=27.0 -p spawn_center_y:=14.0 -p spawn_search_m:=2.0 -p spawn_step_m:=1.0`
  `-p spawn_yaw:=-1.5708`. Then run `build_zone_models.py` and `build_objects.py`.

## Replacing the terrain
1. Generate a new area and save the `.zip` to `~/hrq_data/terrain_raw/`.
2. Check it: `ros2 run hrq_tools terrain_report.py ... -p terrain:=<zip>` (see the
   `hrq_tools` README).
3. Import it: `ros2 run hrq_tools import_terrain.py ... -p terrain:=<zip> -p worlds_dir:=$PWD/src/hrq_worlds`.
   To use only part of a larger area, add `crop_size_m`, `crop_center_x` and `crop_center_y`.
4. Check the zones in `config/zones.yaml` against the new slope map, then run
   `build_zone_models.py` and `zone_report.py`.
5. Check the object positions in `config/hazards.yaml` against the new zones, then run
   `build_objects.py` and `hazard_check.py`.
6. Rebuild, then run `ground_check.py` and `check_motion.py` on the new world. Commit the written
   files.

## Topics
None: this package holds data only.

## Parameters
None. The world catalogue entries are read by `hrq_bringup` (`world:=<name>`).
