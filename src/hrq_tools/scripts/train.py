#!/usr/bin/env python3
"""Train the hazard model, export it to ONNX and save its predictions (BR-12, D-040).

Fine-tunes a stock YOLO model on a dataset of capture_dataset.py, using only its train and val
splits, then runs the trained and the stock model over val and test for score_model.py. A plain
command-line tool, not a ROS node (D-028). It needs the offline training environment
(requirements-train.txt), so run it with that environment's Python:
  ~/hrq_data/venv-train/bin/python src/hrq_tools/scripts/train.py
  --data ~/hrq_data/datasets/hrq_v1 --name hrq_hazards_v1
  [--config <train.yaml>] [--models-dir ~/hrq_data/models] [--runs-dir ~/hrq_data/training]
  [--predict-only]   use an already trained model

Writes <models-dir>/<name>.pt and .onnx, and <runs-dir>/<name>/predictions_<model>_<split>.jsonl.
Exit code 0 = done; 1 = failed. Refuses to overwrite a trained model.
"""

import argparse
import json
import os
import pathlib
import shutil
import subprocess
import sys

HERE = pathlib.Path(__file__).resolve().parent


def predict(model, data: pathlib.Path, split: str, cfg, out: pathlib.Path) -> None:
    """Save every box the model finds in a split, one JSON line per image."""
    images = sorted((data / 'images' / split).glob('*.jpg'))
    with open(out, 'w', encoding='utf-8') as handle:
        for path in images:
            # rect=False: the same square, padded input as the detector node.
            (result,) = model.predict(str(path), imgsz=cfg['train']['imgsz'], rect=False,
                                      conf=cfg['predict']['min_confidence'],
                                      iou=cfg['predict']['iou_threshold'], verbose=False)
            boxes = [{'class': result.names[int(c)], 'score': round(float(s), 4),
                      'box': [round(float(v), 2) for v in box]}
                     for c, s, box in zip(result.boxes.cls, result.boxes.conf, result.boxes.xyxy)]
            handle.write(json.dumps({'image': f'{split}/{path.stem}', 'boxes': boxes}) + '\n')
    print(f'wrote {out} ({len(images)} images)', flush=True)


def main() -> int:
    """Train and export the model; return the exit code."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--data', required=True, help='dataset folder with data.yaml')
    parser.add_argument('--name', required=True, help='name of the new model')
    parser.add_argument('--config', default=str(HERE.parent / 'config' / 'train.yaml'))
    parser.add_argument('--models-dir', default='~/hrq_data/models')
    parser.add_argument('--runs-dir', default='~/hrq_data/training')
    parser.add_argument('--predict-only', action='store_true',
                        help='only run an already trained model over the images')
    args = parser.parse_args()
    os.environ.setdefault('YOLO_AUTOINSTALL', 'false')   # never install packages behind our back
    try:
        from ultralytics import settings, YOLO
        from ultralytics.utils import YAML               # this environment has no PyYAML
    except ImportError:
        print('FAIL: ultralytics is not installed here; use the training environment '
              '(hrq_tools README, "Offline training environment")', file=sys.stderr)
        return 1
    settings.update({'sync': False})                     # no usage statistics
    data, models, runs = (pathlib.Path(p).expanduser().resolve()
                          for p in (args.data, args.models_dir, args.runs_dir))
    trained = models / f'{args.name}.pt'
    try:
        cfg = YAML.load(args.config)
        models.mkdir(parents=True, exist_ok=True)
        base = models / cfg['base_weights']
        if not args.predict_only:
            if trained.exists() or (runs / args.name).exists():
                raise FileExistsError(f'{args.name} exists already: choose another name')
            YOLO(str(base)).train(data=str(data / 'data.yaml'), project=str(runs), name=args.name,
                                  **cfg['train'])
            shutil.copy2(runs / args.name / 'weights' / 'best.pt', trained)
            subprocess.run([sys.executable, str(HERE / 'export_model.py'), '--weights',
                            str(trained), '--out-dir', str(models), '--imgsz',
                            str(cfg['train']['imgsz'])], check=True)
        for weights in (trained, base):
            model = YOLO(str(weights))
            for split in cfg['predict']['splits']:
                predict(model, data, split, cfg,
                        runs / args.name / f'predictions_{weights.stem}_{split}.jsonl')
    except (OSError, KeyError, RuntimeError, ValueError,
            subprocess.CalledProcessError) as error:
        print(f'FAIL: {type(error).__name__}: {error}', file=sys.stderr)
        return 1
    print(f'trained {trained}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
