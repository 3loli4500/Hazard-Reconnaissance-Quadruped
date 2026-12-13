# Model card: `hrq_hazards_v1`

Finds three kinds of simulated surface hazard in the robot's camera image: `at_mine` (anti-tank
mine), `ap_mine` (anti-personnel mine) and `uxo_shell` (unexploded shell). Trained on 2026-12-12
(BR-12, M3 T3, D-040). The detector in `hrq_perception` runs it by default.

> **Simulation only.** This model has never seen a real mine. Never use it to judge real ground.

## Model
| | |
|---|---|
| File | `src/hrq_perception/models/hrq_hazards_v1.onnx` (10.6 MB, Git LFS) |
| SHA-256 | `edf49f6cab4cebbe81550a6e7c1cbedf3e225c4e2f5b28071e2f02f65293b815` |
| Network | YOLO11n, 2.6 million parameters, 640 x 640 px input |
| Starting point | Ultralytics' stock `yolo11n.pt` (trained on COCO photos) |
| Confidence threshold | 0.7 in the running system (D-046); the scores below are at 0.6, chosen on val |
| Licence | AGPL-3.0, from Ultralytics (`docs/licenses.md`) |

## Training
- **Data:** the train split of `hrq_v1` (1,800 images, `docs/dataset.md`). The 300 val images chose
  the best epoch and the confidence threshold.
- **Settings:** 100 epochs, batch 16, seed 0, otherwise Ultralytics 8.4.235 defaults
  (`hrq_tools/config/train.yaml`). It took 17 minutes on an RTX 4060 Laptop GPU.
- **Best epoch:** 96 of 100, with mAP50 0.873 and mAP50-95 0.651 on val.

## Scores on the test images
400 images of the demo layout, which was never used for training or for choosing anything. A hazard
counts as found when a box of the right class overlaps it by at least 30% (IoU 0.3), because on a
10 x 3 px mine one pixel of difference already costs a third of the overlap. The mAP50 figures use
the usual 50%.

| | `hrq_hazards_v1` | stock `yolo11n` |
|---|---|---|
| mAP50 | **0.898** | 0 (doesn't know these classes) |
| AP50, class names ignored | **0.920** | 0.277 |
| False alarms per 100 images | **1.8** | 64.2 |

The stock model is scored generously: any box on a hazard counts, whatever its name, at its own best
threshold (0.1).

Hazards found, by distance from the camera:

| Class | Working range | under 3 m | 3 to 8 m | 8 to 12 m | over 12 m |
|---|---|---|---|---|---|
| `at_mine` | **99%** (136 of 138, to 8 m) | 32 of 32 | 104 of 106 | 42 of 87 | 0 of 21 |
| `ap_mine` | **99%** (108 of 109, to 3 m) | 108 of 109 | 2 of 4 | none | none |
| `uxo_shell` | **94%** (107 of 114, to 8 m) | 42 of 42 | 65 of 72 | 27 of 52 | 10 of 72 |

Each class needs 85% within its working range.

- **At 0.7**, the threshold in use since D-046: `at_mine` 96%, `ap_mine` 99%, `uxo_shell` 91% within
  the working range, and 4 false alarms.
- **False alarms at 0.6:** 7 in 400 images: 5 rocks, 1 tyre, 1 on plain ground.
- **Wrong class:** 6 shells were called `at_mine`. They count as missed above, although the operator
  would still be warned.

## In the running system
- The C++ detector gives the same boxes as the Python model scored above: 20 test images, on CPU and
  GPU, no mismatch, at most 0.01 px apart.
- Live with the full simulator: 14.8 Hz on the GPU and 12.4 Hz on the CPU (SYS-PRF-02 needs 5 Hz).

## Known limits
- **Only labelled hazards are scored.** Those too small or too hidden to label are left out: an
  anti-personnel mine is labelled only up to about 3 m, so the model is blind to it farther away.
- **Beyond 8 m it misses about half** of the mines and shells, and beyond 12 m nearly all.
- **Test and training images look alike.** Terrain, textures, shapes and colours are the same; only
  the positions and the light differ. New terrain or new hazard shapes need new training data.
- **Never scored on a walk.** All scores are from single images with the camera still. The run along
  the test route, with the camera shaking, is deferred until the project is extended (D-043, #27), together with KPI-1 and KPI-2.

## Reproduce
```bash
~/hrq_data/venv-train/bin/python src/hrq_tools/scripts/train.py \
  --data ~/hrq_data/datasets/hrq_v1 --name hrq_hazards_v1
ros2 run hrq_tools score_model.py --data ~/hrq_data/datasets/hrq_v1 --model hrq_hazards_v1 \
  --worlds-dir src/hrq_worlds --robot-profile src/hrq_bringup/config/robots/go2_sim.yaml
```
A new training run gives similar scores, not the exact same file.
