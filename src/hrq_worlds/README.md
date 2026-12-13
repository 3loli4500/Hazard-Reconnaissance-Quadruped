# hrq_worlds

Terrain from real elevation data, terrain zones, hazard models and the fixed test route.
Data-only `ament_cmake` package (D-021); its scripts live in `hrq_tools`.

Status: M2. T2 adds the terrain world `hrq_terrain`; T3 adds the terrain zones and rocks
(steep embankment); T4 adds 30 hazards and 16 distractors on a 50 m map (D-031 to D-033). The route comes in T5.

## Contents
| Path | What it is |
|---|---|
| `models/hrq_terrain/` | Gazebo terrain model: 16-bit heightmap, CC0 ground texture (ambientCG Ground037), `model.sdf`, `model.config` |
| `worlds/hrq_terrain.sdf` | world: the terrain, sun and sky, site coordinates, and the systems the robot needs |
| `config/worlds/hrq_terrain.yaml` | world catalogue entry: world file and spawn point with its ground height (read by `hrq_bringup`) |
| `config/zones.yaml` | the three terrain zones (polygons and pass criteria), the embankment spec and the rock scatter over the whole map |
| `models/hrq_rocks/` | 80 seeded rocks spread over the whole map: 8 generated meshes and a CC0 rock texture (ambientCG Rock030), D-025, D-032 |
| `models/hrq_embankment/` | artificial earth embankment of the steep zone, 22 deg, 2 m high (D-024, D-031) |
| `config/hazards.yaml` | ground truth of the hazard and distractor objects: id, class, x, y, yaw, is_hazard (SYS-SIM-03) |
| `models/hrq_objects/meshes/` | generated meshes of the object classes, at real size (D-029) |
| `config/test_route.yaml` | the test route: ordered waypoints from the spawn past every hazard and back (SYS-SIM-04, D-035) |

## Terrain zones and rocks (SYS-SIM-02)
World metres; the map spans -25..25 in x and y. The robot spawns at (14, 19) in the flat zone,
facing south-west into the map. Checked by `ros2 run hrq_tools zone_report.py`:

| Zone | Area (x, y) | Ground |
|---|---|---|
| flat | -5..25, 5..25 (north-east) | mean slope 3.8 deg |
| steep | 3..25, -25..-3 (south-east) | artificial embankment at (14, -14): 22 deg ramp rising towards +x, 2 m high, 5 m wide |
| rolling | -25..-5, -25..5 (west) | mean slope 6.1 deg |

There is no separate rocky zone (D-032): 80 rocks (0.08 to 0.35 m, at least 3 m apart) cover the
whole map, clear of the spawn point and the embankment. `zone_report.py` checks that every
10 m x 10 m cell holds at least one rock.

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
| `at_mine` | yes | disc 0.32 m x 0.11 m with a fuze | 10 | sand, black, grey |
| `ap_mine` | yes | 0.09 m x 0.05 m with a pressure plate | 10 | tan, black, light grey |
| `uxo_shell` | yes | shell 0.12 m x 0.45 m, lying | 10 | rust, grey, black |
| `rock` | no | 0.3 to 0.6 m, the rock meshes | 3 | rock texture |
| `can` | no | 0.066 m x 0.12 m, lying | 5 | red, silver, blue |
| `bottle` | no | 0.07 m x 0.24 m, lying: lightly see-through body, label band, cap | 5 | clear with red label, brown, clear with blue label |
| `tyre` | no | 0.6 m ring, lying flat | 3 | black, worn |

Colours are realistic but contrast with the green ground (D-033). The objects are spread evenly
over the whole map; none stand on the embankment. Placement rules, checked by both tools:
- at least 6 m between hazards, and 3 m between any two objects;
- at least 4 m from the spawn point, 1 m from every rock and 1 m from the embankment;
- at least 1.5 m inside the terrain edge;
- at least 10 hazards and 6 distractors.

Classes, sizes, colours and rules are in `hrq_tools/config/build_objects.yaml`.

The layout was written by `hrq_tools layout_objects.py` (seeded, `config/layout_objects.yaml`:
counts per class, burial ranges). From then on `hazards.yaml` is the ground truth and can be
edited by hand. To make a fresh even layout (for example after a map change):
`ros2 run hrq_tools layout_objects.py --worlds-dir $PWD/src/hrq_worlds`.

To change an object, edit `config/hazards.yaml`, then:
1. `ros2 run hrq_tools build_objects.py --worlds-dir $PWD/src/hrq_worlds`
2. `ros2 run hrq_tools hazard_check.py --worlds-dir $PWD/src/hrq_worlds` (and with `--live`
   against a running simulation).
3. Commit the changed files.

## Test route (SYS-SIM-04)
`config/test_route.yaml` is the walk every KPI run follows: about 296 m (16 min at 0.3 m/s),
from the spawn point past each of the 30 hazards once (2.5 m beside it, with it ahead of the
robot on the way in) and back, through all three zones, beside the embankment but never over it
(D-035). Each waypoint is `{name, x, y}`; `passes: <hazard id>` marks the closest approach to a
hazard. The C++ driver that walks it is deferred (D-043, #34); until then it can be walked by hand.

It was written by `hrq_tools plan_route.py` and can be edited by hand. Check it after any change
to the route, the hazards or the map:
1. `ros2 run hrq_tools plan_route.py --worlds-dir $PWD/src/hrq_worlds` (only for a new route)
2. `ros2 run hrq_tools route_check.py --worlds-dir $PWD/src/hrq_worlds --png route.png`

## Build order
`import_terrain.py` (terrain, world, catalogue) → `build_zone_models.py` (rocks, embankment) →
`layout_objects.py` (only for a fresh layout) → `build_objects.py` (hazards and distractors) →
`plan_route.py` (only for a new route; else `route_check.py`). A re-import writes an empty objects block, so run
`build_objects.py` again after it. Rerun the tools instead of editing these files by hand.

When the workspace is sourced, the environment hook adds `share/hrq_worlds/models` to
`GZ_SIM_RESOURCE_PATH`, so worlds use `model://` URIs and no file holds an absolute path.

## Current terrain (provisional, D-020, D-023, D-027, D-031)
- **Source:** UKrine, cropped to a 50 m square. The world origin is the crop centre.
  Elevation: SRTM (NASA/USGS) via Mapbox Terrain-DEM.
- **Size:** 50 m x 50 m, 5.0 m relief, 257 x 257 px heightmap (0.20 m/px), spanning x and y
  from -25 to 25 m.
- **Ground:** 46 % flat, 54 % rolling. There is no natural steep slope (steepest 7.4 deg), so the
  steep zone is an artificial embankment (D-024). Replacement is tracked in #21.
- **Spawn:** (14, 19), facing south-west into the map; ground z 1.103 m.
- **Import command:** the one below, with
  `-p crop_size_m:=50.0 -p crop_center_x:=-160.0 -p crop_center_y:=125.0`
  `-p spawn_center_x:=16.0 -p spawn_center_y:=16.0 -p spawn_search_m:=4.0 -p spawn_step_m:=1.0`
  `-p spawn_yaw:=-2.356`. Then run `build_zone_models.py` and `build_objects.py`.

## Replacing the terrain
1. Generate a new area and save the `.zip` to `~/hrq_data/terrain_raw/`.
2. Check it: `ros2 run hrq_tools terrain_report.py ... -p terrain:=<zip>` (see the
   `hrq_tools` README).
3. Import it: `ros2 run hrq_tools import_terrain.py ... -p terrain:=<zip> -p worlds_dir:=$PWD/src/hrq_worlds`.
   To use only part of a larger area, add `crop_size_m`, `crop_center_x` and `crop_center_y`.
4. Check the zones in `config/zones.yaml` against the new slope map, then run
   `build_zone_models.py` and `zone_report.py`.
5. Make a fresh object layout with `layout_objects.py` (or check the old positions by hand),
   then run `build_objects.py` and `hazard_check.py`.
6. Rebuild, then run `ground_check.py` and `check_motion.py` on the new world. Commit the written
   files.

## Topics
None: this package holds data only.

## Parameters
None. The world catalogue entries are read by `hrq_bringup` (`world:=<name>`).
