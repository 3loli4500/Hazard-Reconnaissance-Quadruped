#!/usr/bin/env python3
"""Export a YOLO model to ONNX, the format the detector node runs (SYS-DET-03, D-037).

Takes a trained .pt file, or the name of a stock Ultralytics model (downloaded next to the
output). The .onnx file holds the class names and the input size, so the detector needs nothing
else. A plain command-line tool, not a ROS node (D-028). It needs the offline training
environment (requirements-train.txt), so run it with that environment's Python:
  ~/hrq_data/venv-train/bin/python src/hrq_tools/scripts/export_model.py
  [--weights yolo11n.pt | /path/to/best.pt] [--out-dir ~/hrq_data/models] [--imgsz 640]

Exit code 0 = exported; 1 = failed.
"""

import argparse
import os
import pathlib
import sys

OPSET = 17                          # ONNX operator set; ONNX Runtime 1.24 runs it on CPU and CUDA


def main() -> int:
    """Export the model and return the exit code."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--weights', default='yolo11n.pt', help='.pt file or stock model name')
    parser.add_argument('--out-dir', default='~/hrq_data/models', help='folder for the result')
    parser.add_argument('--imgsz', type=int, default=640, help='network input size (px)')
    args = parser.parse_args()
    os.environ.setdefault('YOLO_AUTOINSTALL', 'false')   # never install packages behind our back
    try:
        from ultralytics import settings, YOLO
    except ImportError:
        print('FAIL: ultralytics is not installed here; use the training environment '
              '(hrq_tools README, "Offline training environment")', file=sys.stderr)
        return 1
    settings.update({'sync': False})                     # no usage statistics
    out_dir = pathlib.Path(args.out_dir).expanduser()
    out_dir.mkdir(parents=True, exist_ok=True)
    weights = pathlib.Path(args.weights).expanduser()
    if weights.parent == pathlib.Path('.') and not weights.exists():
        weights = out_dir / weights                      # stock model: downloaded here
    try:
        model = YOLO(str(weights))
        exported = pathlib.Path(model.export(format='onnx', imgsz=args.imgsz, opset=OPSET,
                                             simplify=False, dynamic=False, nms=False))
    except (OSError, RuntimeError, ValueError) as error:
        print(f'FAIL: {type(error).__name__}: {error}', file=sys.stderr)
        return 1
    target = out_dir / exported.name
    if exported.resolve() != target.resolve():
        exported.replace(target)
    print(f'exported {target}: {len(model.names)} classes, input {args.imgsz} px')
    return 0


if __name__ == '__main__':
    sys.exit(main())
