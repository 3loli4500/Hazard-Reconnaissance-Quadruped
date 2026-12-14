# Dataset card: `hrq_v1`

Simulated camera images of surface hazards with automatic labels, for training the HRQ detector
(BR-12, M3 T2). Made by `hrq_tools/scripts/capture_dataset.py` on 2026-12-12. The images are not in
the repository; the steps below regenerate them.

## Contents
2,500 images (640 x 480, JPEG), 2,341 of them with at least one labelled hazard. YOLO format.

| Split | Images | Without a hazard | `at_mine` | `ap_mine` | `uxo_shell` | Object layouts |
|---|---|---|---|---|---|---|
| train | 1,800 | 118 | 1,181 | 480 | 1,200 | 6 generated (seeds 101 to 106) |
| val | 300 | 18 | 217 | 83 | 182 | 1 generated (seed 202) |
| test | 400 | 23 | 246 | 113 | 238 | the demo layout (`hazards.yaml`) |

Labels by distance from the camera, all splits:

| Class | under 3 m | 3 to 8 m | 8 to 12 m | over 12 m |
|---|---|---|---|---|
| `at_mine` (32 cm) | 231 | 643 | 609 | 161 |
| `ap_mine` (9 cm) | 648 | 28 | 0 | 0 |
| `uxo_shell` (45 cm) | 255 | 558 | 368 | 439 |

Cans, bottles, tyres and rocks appear without labels: they are the "not a hazard" examples.

## How it was made
- **Split by object layout** (D-039). The demo layout, which the robot is tested on, is never in
  train or val.
- **Camera:** the robot's resolution, field of view, height and pitch, with small random height and
  tilt changes. 70% of the views are aimed at a hazard, 15% at a distractor, 15% at open ground.
- **Light:** a random sun direction, height, brightness and warmth per generated layout. The test
  split uses the demo world's own light.
- **Labels:** computed from each hazard's mesh, pose and the depth image. A box covers only the
  visible part, and is written when its longer side is at least 10 px.
- **Dropped images:** 346 views (12%) where a hazard within 10 m was visible but too small or too
  hidden to label fairly.

## Checks
- `dataset_report.py`: every check passed.
- Independent label check: over 98 labels, the boxes overlap the area where the objects change the
  depth image by 94.6% on average (needs 85%). The lowest scores are two objects overlapping in the
  image, which that check cannot separate.

## Known limits
- **Simulation only.** Terrain, textures, shapes and the three colours per class are the same in
  every split. A good test score says nothing about real mines.
- **Anti-personnel mines only up to about 3 m**: farther away they are under 10 px wide.
- **Far labels are thin.** Beyond about 10 m a mine is 2 to 4 px high, so scores should be read per
  distance.
- **Few images without any hazard** (6%), because distant hazards are in most views.
- The sky is the same in every image.

## Regenerate
Close other simulators first. Takes about 15 minutes and 310 MB.
```bash
ros2 run hrq_tools capture_dataset.py --worlds-dir src/hrq_worlds \
  --robot-profile src/hrq_bringup/config/robots/go2_sim.yaml --out ~/hrq_data/datasets/hrq_v1
ros2 run hrq_tools capture_dataset.py --worlds-dir src/hrq_worlds \
  --robot-profile src/hrq_bringup/config/robots/go2_sim.yaml --out ~/hrq_data/datasets/hrq_v1 --check-labels
ros2 run hrq_tools dataset_report.py ~/hrq_data/datasets/hrq_v1
```
The same config gives the same camera poses, light and layouts. Which frame Gazebo renders can differ
slightly, so images may not match to the last pixel.

## `hrq_v2`: more small rocks
Made on 2026-12-13 for `hrq_hazards_v2` (D-047). It is `hrq_v1` plus 1,000 training images; val and
test are the same.

| Split | Images | Without a hazard | `at_mine` | `ap_mine` | `uxo_shell` |
|---|---|---|---|---|---|
| train | 2,800 | 272 | 1,805 | 638 | 1,832 |

- **Views:** 592 aimed at a scattered rock up to 5 m away, the rest at hazards and distractors.
- **Other rocks than the demo world's:** 4 copies of the world, each with its own rock shapes and
  positions (8 to 22 cm) and its own object layout (seeds 107 to 110).

```bash
# Needs hrq_v1; about 10 minutes.
src/hrq_tools/scripts/make_dataset_v2.sh src/hrq_bringup/config/robots/go2_sim.yaml
```
