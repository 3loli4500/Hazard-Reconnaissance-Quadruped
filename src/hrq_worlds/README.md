# hrq_worlds

Terrain from real elevation data, terrain zones, hazard models and the fixed test route.
Data-only `ament_cmake` package (D-021); its scripts live in `hrq_tools`.

Status: M2. T2 adds the terrain world `hrq_terrain`. Zones, hazards and the route come in
T3 to T5.

## Contents
| Path | What it is |
|---|---|
| `models/hrq_terrain/` | Gazebo terrain model: 16-bit heightmap, CC0 ground texture (ambientCG Ground037), `model.sdf`, `model.config` |
| `worlds/hrq_terrain.sdf` | world: the terrain, sun and sky, site coordinates, and the systems the robot needs |
| `config/worlds/hrq_terrain.yaml` | world catalogue entry: world file and spawn point with its ground height (read by `hrq_bringup`) |

`models/`, `worlds/` and `config/worlds/` are written by `hrq_tools import_terrain.py`. Rerun it
instead of editing them by hand. Only the heightmap comes from the terrain generator: never the
satellite texture or the buildings (D-019, D-020).

When the workspace is sourced, the environment hook adds `share/hrq_worlds/models` to
`GZ_SIM_RESOURCE_PATH`, so worlds use `model://` URIs and no file holds an absolute path.

## Current terrain (provisional, D-020, D-023)
- **Source:** UKrine, cropped to a 200 m square around its hills. The world origin is the crop
  centre: lat 49.27334, lon 31.42800. Elevation: SRTM (NASA/USGS) via Mapbox Terrain-DEM.
- **Size:** 200 m x 200 m, 21.0 m relief, 257 x 257 px heightmap (0.78 m/px), spanning x and y
  from -100 to 100 m.
- **Ground:** 51 % flat, 49 % rolling. There is no steep slope (steepest 9.1 deg); replacement
  is tracked in #21.
- **Spawn:** (10, 70), ground z 3.473 m, maximum slope within 10 m 4.1 deg.
- **Import command:** the one below, with
  `-p crop_size_m:=200.0 -p crop_center_x:=-137.0 -p crop_center_y:=106.0 -p spawn_search_m:=90.0`.

## Replacing the terrain
1. Generate a new area and save the `.zip` to `~/hrq_data/terrain_raw/`.
2. Check it: `ros2 run hrq_tools terrain_report.py ... -p terrain:=<zip>` (see the
   `hrq_tools` README).
3. Import it: `ros2 run hrq_tools import_terrain.py ... -p terrain:=<zip> -p worlds_dir:=$PWD/src/hrq_worlds`.
   To use only part of a larger area, add `crop_size_m`, `crop_center_x` and `crop_center_y`.
4. Rebuild, then run `ground_check.py` and `check_motion.py` on the new world. Commit the written
   files.

## Topics
None: this package holds data only.

## Parameters
None. The world catalogue entries are read by `hrq_bringup` (`world:=<name>`).
