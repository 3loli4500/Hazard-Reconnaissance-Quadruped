# hrq_perception

Hazard detector: reads any camera topic, runs a detection model and publishes boxes. C++ node
with a swappable backend; the first backend runs YOLO models with ONNX Runtime (D-037).

## Run
```bash
ros2 launch hrq_bringup hrq.launch.py                                # with the full system
ros2 launch hrq_perception perception.launch.py image_topic:=/my/cam # on its own, any camera
```
The trained hazard model is in `models/` (Git LFS: run `git lfs pull` if the node says the file is
only a pointer). What it can and cannot do is in `docs/model_card.md`. To use another model, export
it with `hrq_tools/scripts/export_model.py` and set `model_path`.

## Topics
Every name is a parameter.

### Subscribes
| Topic (default) | Type | QoS |
|---|---|---|
| `/camera/image_raw` | sensor_msgs/Image | reliable, keep-last 1 (D-014) |

While the detector is busy, the queue of one keeps only the newest frame, so old frames are
dropped, never queued.

### Publishes
| Topic (default) | Type | QoS |
|---|---|---|
| `/hrq/detections` | vision_msgs/Detection2DArray | reliable, keep-last 10 |
| `/hrq/detections/image` | sensor_msgs/Image (annotated) | reliable, keep-last 1 |

- Each detection holds the class name (`class_id`), score and box in pixels of the input image.
- The header is the image's own, so later nodes can look up the robot's pose at that moment.
- An empty array is published when nothing is found: "nothing seen" differs from "detector stopped".
- The annotated image is drawn only while someone subscribes to it.

## Parameters (`config/detector.yaml`)
| Parameter | Default | Meaning |
|---|---|---|
| `image_topic`, `detections_topic`, `annotated_topic` | see above | topic names |
| `backend` | `onnxruntime` | registered backend name |
| `model_path` | `hrq_hazards_v2.onnx` | a file in this package's `models/`, or a full path (`~` works) |
| `device` | `auto` | `auto` (GPU if it works, else CPU), `cuda` (fail if it does not work) or `cpu` |
| `cpu_threads` | 4 | threads for CPU inference; 0 = every core |
| `conf_threshold` | 0.7 | drop detections scoring below this |
| `iou_threshold` | 0.5 | same-class boxes overlapping more than this count as one object |
| `classes` | `['']` | publish only these classes; `['']` = all |
| `max_rate_hz` | 15.0 | skip frames above this rate; 0 = every frame |
| `publish_annotated` | true | allow the annotated image |
| `stats_period_s` | 10.0 | s between log lines with the rate and time per frame |

Launch arguments: `config`, `image_topic`, `model_path`, `device`, `gpu_lib_dir`.

## GPU (optional)
The system ONNX Runtime is CPU-only. For the GPU, run once (about 900 MB, no sudo):
```bash
ros2 run hrq_perception setup_gpu.sh
```
The launch file uses `~/hrq_data/onnxruntime-gpu/lib` when it exists; no rebuild. It needs an
NVIDIA driver and the CUDA 12 runtime libraries. The node logs which device it uses and, when it
falls back to the CPU, why.

## Adding a backend (SYS-MOD-06)
1. Write a class that implements `DetectorBackend` (`include/hrq_perception/detector_backend.hpp`)
   and put `HRQ_REGISTER_BACKEND("name", Class);` in its source file.
2. Add the file to `detector_backends` in `CMakeLists.txt`.
3. Set `backend: name`. The node does not change.

## Code
- `detection_logic`: padding, box decoding, overlap filtering, class and rate limits. No ROS, no OpenCV.
- `detector_backend`, `onnx_backend`, `annotate`: OpenCV images, no ROS.
- `detector_node`: parameters, topics and messages only.
- `test/data/tiny.onnx`: hand-checkable model for the backend test, made by `make_tiny_model.py`.
