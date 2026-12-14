# Model card: `hrq_hazards_v2`

Finds three kinds of simulated surface hazard in the robot's camera image: `at_mine` (anti-tank
mine), `ap_mine` (anti-personnel mine) and `uxo_shell` (unexploded shell). Trained on 2026-12-13
(BR-12, D-047). The detector in `hrq_perception` runs it by default. It replaces `hrq_hazards_v1`
(D-040), which took too many small rocks for anti-personnel mines.

> **Simulation only.** This model has never seen a real mine. Never use it to judge real ground.

## Model
| | |
|---|---|
| File | `src/hrq_perception/models/hrq_hazards_v2.onnx` (10.6 MB, Git LFS) |
| SHA-256 | `1d687dacc24c30b818a729f4da308a7b8eb49eecbdb8c5dfebe4ed60e423b8df` |
| Network | YOLO11n, 2.6 million parameters, 640 x 640 px input |
| Starting point | Ultralytics' stock `yolo11n.pt` (trained on COCO photos) |
| Confidence threshold | 0.7, together with 12 sightings before a hazard is listed (D-046) |
| Licence | AGPL-3.0, from Ultralytics (`docs/licenses.md`) |

## Training
- **Data:** the train split of `hrq_v2` (2,800 images: the 1,800 of `hrq_v1` and 1,000 new ones, 60%
  of them aimed at small rocks; `docs/dataset.md`). The 300 val images chose the best epoch.
- **Settings:** as for v1: 100 epochs, batch 16, seed 0, otherwise Ultralytics defaults
  (`hrq_tools/config/train.yaml`). It took 24 minutes on an RTX 4060 Laptop GPU.
- **Best epoch:** 89 of 100, with mAP50 0.893 and mAP50-95 0.658 on val.

## Scores on the test images
400 images of the demo layout, never used for training. The threshold of 0.7 was chosen on a walk
through that layout (D-046), so for the threshold they are not fully independent. A hazard
counts as found when a box of the right class overlaps it by at least 30% (IoU 0.3), because on a
10 x 3 px mine one pixel of difference already costs a third of the overlap.

| At threshold 0.7 | **v2** | v1 |
|---|---|---|
| `at_mine` found, up to 8 m | **95%** (131 of 138) | 96% |
| `ap_mine` found, up to 3 m | **98%** (107 of 109) | 99% |
| `uxo_shell` found, up to 8 m | **91%** (104 of 114) | 91% |
| False alarms per 100 images | **0.8** | 1.0 |
| mAP50, all thresholds | **0.906** | 0.898 |

Each class needs 85% within its working range. The stock `yolo11n` doesn't know these classes; with
the class names ignored its AP50 is 0.277, against 0.919 for v2.

## On a walk
The whole test route in reverse, both models with the settings above:

| | v2 | v1 |
|---|---|---|
| Hazards listed | 25 | 25 |
| False alerts | **2** | 7 |

Five hazards lie behind the camera when the route is walked in reverse. More in
`docs/test_reports/M5.md`.

## In the running system
Measured with v1, which has the same network and size:
- The C++ detector gives the same boxes as the Python model: 20 test images, on CPU and GPU, no
  mismatch, at most 0.01 px apart.
- Live with the full simulator: 14.8 Hz on the GPU and 12.4 Hz on the CPU (SYS-PRF-02 needs 5 Hz).

## Known limits
- **Some small dark rocks are still taken for mines**, about 2 per walk of the test route.
- **Only labelled hazards are scored.** Those too small or too hidden to label are left out: an
  anti-personnel mine is labelled only up to about 3 m, so the model is nearly blind to it farther away.
- **Beyond 8 m it misses more than half** of the mines and half of the shells, and beyond 12 m
  nearly all.
- **Test and training images look alike.** Terrain, textures and colours are the same; only the
  positions, the light and some rocks differ. New terrain or new hazard shapes need new training data.

## Reproduce
```bash
# After capturing hrq_v1 (docs/dataset.md):
src/hrq_tools/scripts/make_dataset_v2.sh src/hrq_bringup/config/robots/go2_sim.yaml
~/hrq_data/venv-train/bin/python src/hrq_tools/scripts/train.py \
  --data ~/hrq_data/datasets/hrq_v2 --name hrq_hazards_v2
ros2 run hrq_tools score_model.py --data ~/hrq_data/datasets/hrq_v2 --model hrq_hazards_v2 \
  --worlds-dir src/hrq_worlds --robot-profile src/hrq_bringup/config/robots/go2_sim.yaml
```
`score_model.py` picks its own threshold on val (0.6). A new training run gives similar scores, not
the exact same file.
