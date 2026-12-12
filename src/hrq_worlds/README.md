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

## Current terrain (provisional, D-020)
- **Source:** UKrine, lat 49.2724, lon 31.4299. Elevation: SRTM (NASA/USGS) via Mapbox
  Terrain-DEM.
- **Size:** 481.7 m x 528.0 m, 37.4 m relief, 513 x 513 px heightmap.
- **Ground:** 81 % flat, 19 % rolling. There is no steep slope (steepest 9.1 deg), and the area
  is larger than SYS-SIM-02's 200 m. Replacement is tracked in #21.
- **Spawn:** (-175, -95), ground z -3.693 m, maximum slope within 10 m 1.9 deg.

## Replacing the terrain
1. Generate a new area and save the `.zip` to `~/hrq_data/terrain_raw/`.
2. Check it: `ros2 run hrq_tools terrain_report.py ... -p terrain:=<zip>` (see the
   `hrq_tools` README).
3. Import it: `ros2 run hrq_tools import_terrain.py ... -p terrain:=<zip> -p worlds_dir:=$PWD/src/hrq_worlds`.
4. Rebuild, then run `ground_check.py` and `check_motion.py` on the new world. Commit the written
   files.

## Topics
None: this package holds data only.

## Parameters
None. The world catalogue entries are read by `hrq_bringup` (`world:=<name>`).
