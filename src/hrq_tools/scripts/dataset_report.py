#!/usr/bin/env python3
"""Check a captured dataset and draw its spot-check sheet (BR-12, D-039).

Counts images and labels per split and class, checks the splits, and draws random images with
their label boxes. A plain command-line tool, not a ROS node (D-028).
Usage:
  ros2 run hrq_tools dataset_report.py ~/hrq_data/datasets/<name>
  [--config <capture_dataset.yaml>] [--seed 0]   another seed draws other images

Writes spot_check.png into the dataset folder. Exit code 0 = every check passed; 1 = failed.
"""

import argparse
from collections import Counter, defaultdict
import json
import os
import sys

from ament_index_python.packages import get_package_share_directory
from hrq_tools.labelling import Camera, parse_yolo_line
from hrq_tools.object_layout import read_yaml
import numpy as np
from PIL import Image, ImageDraw
import yaml

COLOURS = ['#ff3030', '#ffd000', '#30c0ff', '#ff60ff']      # per class


def read_labels(root: str, name: str, camera: Camera):
    """Return [(class id, box)] of one image."""
    with open(os.path.join(root, 'labels', name + '.txt'), encoding='utf-8') as handle:
        return [parse_yolo_line(line, camera) for line in handle if line.strip()]


def draw_sheet(root: str, entries, names, columns: int) -> str:
    """Draw images with their boxes in a grid; return the file path."""
    tiles = []
    for entry in entries:
        image = Image.open(os.path.join(root, 'images', entry['image'] + '.jpg')).convert('RGB')
        draw = ImageDraw.Draw(image)
        for cls, box in read_labels(root, entry['image'], Camera(*image.size, 1.0)):
            left, top, right, bottom = box
            colour = COLOURS[cls % len(COLOURS)]
            draw.rectangle((left - 3, top - 3, right + 2, bottom + 2), outline=colour, width=1)
            draw.text((left - 3, top - 15), names[cls], fill=colour)
        draw.text((6, 6), entry['image'], fill='white')
        tiles.append(image)
    width, height = tiles[0].size
    rows = -(-len(tiles) // columns)
    sheet = Image.new('RGB', (columns * width, rows * height))
    for i, tile in enumerate(tiles):
        sheet.paste(tile, (i % columns * width, i // columns * height))
    path = os.path.join(root, 'spot_check.png')
    sheet.save(path)
    return path


def report(root: str, cfg, seed: int) -> bool:
    """Print the counts and checks; return whether every check passed."""
    names = read_yaml(os.path.join(root, 'data.yaml'))['names']
    with open(os.path.join(root, 'manifest.jsonl'), encoding='utf-8') as handle:
        entries = [json.loads(line) for line in handle]
    images, empty, layouts = Counter(), Counter(), defaultdict(set)
    labels, mismatched = defaultdict(Counter), 0
    for entry in entries:
        split = entry['split']
        images[split] += 1
        layouts[split].add(str(entry['layout']))
        with Image.open(os.path.join(root, 'images', entry['image'] + '.jpg')) as image:
            found = read_labels(root, entry['image'], Camera(*image.size, 1.0))
        empty[split] += not found
        labels[split].update(names[cls] for cls, _ in found)
        mismatched += [names[cls] for cls, _ in found] != [b['class'] for b in entry['labels']]
    classes = list(names.values())
    print(f'{"split":8}{"images":>8}{"no hazard":>11}' + ''.join(f'{c:>12}' for c in classes)
          + '  layouts')
    for split, count in images.items():
        print(f'{split:8}{count:>8}{empty[split]:>11}'
              + ''.join(f'{labels[split][c]:>12}' for c in classes)
              + '  ' + ', '.join(sorted(layouts[split])))
    labelled = sum(images.values()) - sum(empty.values())
    need = int(cfg['report']['min_labelled_images'])
    stored = sum(len(files) for _, _, files in os.walk(os.path.join(root, 'images')))
    trained_on = layouts['train'] | layouts['val']
    check_path = os.path.join(root, 'label_check.json')
    label_check = read_yaml(check_path) if os.path.isfile(check_path) else None
    checks = [
        (f'{labelled} labelled images (needs {need})', labelled >= need),
        ('every class is in every split',
         all(labels[s][c] for s in cfg['splits'] for c in classes)),
        ('the test layout is not in train or val', not trained_on & layouts['test']),
        ('train and val use different layouts', not layouts['train'] & layouts['val']),
        (f'{stored} image files match the manifest and the label files',
         stored == len(entries) and not mismatched),
        ('labels match the depth images: ' + (
            f'{100 * label_check["mean_iou"]:.1f}% overlap over {len(label_check["boxes"])} '
            f'labels (needs {100 * float(cfg["label_check"]["min_mean_iou"]):.0f}%)'
            if label_check else 'not run (capture_dataset.py --check-labels)'),
         bool(label_check and label_check['passed'])),
    ]
    for text, passed in checks:
        print(f'{"PASS" if passed else "FAIL"}: {text}')
    rng = np.random.default_rng(seed)
    count = min(int(cfg['report']['sheet_images']), len(entries))
    picked = [entries[i] for i in sorted(rng.choice(len(entries), count, replace=False))]
    print('spot-check sheet:', draw_sheet(root, picked, names,
                                          int(cfg['report']['sheet_columns'])))
    return all(passed for _, passed in checks)


def main() -> int:
    """Check the dataset, draw the sheet and return the exit code."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('dataset', help='dataset folder written by capture_dataset.py')
    parser.add_argument('--config', default='', help='capture_dataset.yaml')
    parser.add_argument('--seed', type=int, default=0, help='which images the sheet shows')
    args = parser.parse_args()
    default = os.path.join(get_package_share_directory('hrq_tools'), 'config',
                           'capture_dataset.yaml')
    try:
        passed = report(os.path.abspath(os.path.expanduser(args.dataset)),
                        read_yaml(args.config or default), args.seed)
    except (OSError, KeyError, ValueError, yaml.YAMLError) as error:
        print(f'FAIL: {type(error).__name__}: {error}', file=sys.stderr)
        return 1
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())
