#!/usr/bin/env python3
"""Check the test route against its rules (M2 T5 check, SYS-SIM-04).

Reads test_route.yaml and the world's objects, rocks and zones, then checks: the route starts and
finishes at the spawn point, passes every hazard once at a safe distance with it in view, keeps
clear of distractors, rocks, the embankment and the map edge, passes beside the embankment and
visits every zone (rules in route.yaml, D-035). Prints one line per hazard and zone, the length
and the walking time. With --png, also draws a top-down map of the route. A plain command-line
tool, not a ROS node (D-028).
Usage:
  ros2 run hrq_tools route_check.py [--worlds-dir <hrq_worlds folder>] [--world <name>]
  [--config <route.yaml>] [--png <file>]   (defaults: installed hrq_worlds share, installed config)

Exit code 0 = PASS; 1 = FAIL.
"""

import argparse
import math
import os
import sys

from ament_index_python.packages import get_package_share_directory
from hrq_tools.object_layout import read_yaml
from hrq_tools.route import check_route, parse_route, Report, Scene
from hrq_tools.route_files import load_scene, read_route, rules
from hrq_tools.terrain import load_terrain
from hrq_tools.world_files import WorldFiles
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import yaml

PX_PER_M = 20                       # map image scale
MARGIN_PX = 40


def config_path(name: str) -> str:
    """Return the installed config file hrq_tools/config/<name>."""
    return os.path.join(get_package_share_directory('hrq_tools'), 'config', name)


def draw_map(path: str, scene: Scene, elevation: np.ndarray, route, passes, report: Report):
    """Save a top-down map: shaded terrain, zones, embankment, objects and the numbered route."""
    x0, x1, y0, y1 = scene.bounds
    width = int((x1 - x0) * PX_PER_M) + 2 * MARGIN_PX
    height = int((y1 - y0) * PX_PER_M) + 2 * MARGIN_PX + 30

    def px(p):
        return (MARGIN_PX + (p[0] - x0) * PX_PER_M, MARGIN_PX + (y1 - p[1]) * PX_PER_M)

    gy, gx = np.gradient(elevation.astype(float))
    shade = np.clip(0.75 + 2.0 * (gx - gy), 0.35, 1.0)    # light from the north-west
    rgb = np.stack([shade * 150, shade * 175, shade * 120], axis=-1).astype(np.uint8)
    ground = Image.fromarray(rgb).resize((int((x1 - x0) * PX_PER_M), int((y1 - y0) * PX_PER_M)))
    img = Image.new('RGB', (width, height), (255, 255, 255))
    img.paste(ground, (MARGIN_PX, MARGIN_PX))
    draw = ImageDraw.Draw(img)
    font = ImageFont.load_default(size=13)
    small = ImageFont.load_default(size=11)
    for name, poly in scene.zones.items():
        draw.polygon([px(p) for p in poly], outline=(60, 60, 60), width=2)
        cx, cy = px((min(p[0] for p in poly) + 0.5, max(p[1] for p in poly) - 0.5))
        draw.text((cx, cy), name, fill=(30, 30, 30), font=font)
    for poly in scene.keep_out:
        draw.polygon([px(p) for p in poly], fill=(150, 110, 70), outline=(90, 60, 30))
    for rx, ry in scene.rocks:
        cx, cy = px((rx, ry))
        draw.ellipse((cx - 3, cy - 3, cx + 3, cy + 3), fill=(110, 110, 110))
    for name, (dx, dy) in scene.distractors.items():
        cx, cy = px((dx, dy))
        draw.rectangle((cx - 4, cy - 4, cx + 4, cy + 4), fill=(30, 90, 220))
    points = [px(p) for p in route]
    draw.line(points, fill=(20, 20, 20), width=3, joint='curve')
    for a, b in zip(route, route[1:]):                   # direction arrows mid-leg
        if math.dist(a, b) < 1.5:
            continue
        mid = px(((a[0] + b[0]) / 2, (a[1] + b[1]) / 2))
        ang = math.atan2(-(b[1] - a[1]), b[0] - a[0])
        tip = [(mid[0] + 7 * math.cos(ang + d), mid[1] + 7 * math.sin(ang + d))
               for d in (0.0, 2.5, -2.5)]
        draw.polygon(tip, fill=(20, 20, 20))
    for name, (hx, hy) in scene.hazards.items():
        cx, cy = px((hx, hy))
        ring = 2.0 * PX_PER_M
        draw.ellipse((cx - ring, cy - ring, cx + ring, cy + ring), outline=(220, 60, 60))
        draw.ellipse((cx - 5, cy - 5, cx + 5, cy + 5), fill=(220, 0, 0))
        draw.text((cx + 6, cy - 14), name, fill=(150, 0, 0), font=small)
    for order, index in enumerate(sorted(passes), start=1):
        cx, cy = px(route[index])
        draw.ellipse((cx - 8, cy - 8, cx + 8, cy + 8), fill=(255, 200, 0), outline=(20, 20, 20))
        draw.text((cx, cy), str(order), fill=(0, 0, 0), font=small, anchor='mm')
    sx, sy = px(scene.spawn)
    draw.regular_polygon((sx, sy, 10), 5, fill=(0, 160, 0), outline=(0, 0, 0))
    verdict = 'PASS' if not report.errors else f'FAIL ({len(report.errors)} problems)'
    draw.text((MARGIN_PX, 10), f'Test route: {report.length_m:.0f} m, {len(passes)} hazard '
              f'passes (numbered, yellow), {verdict}', fill=(0, 0, 0), font=font)
    draw.text((MARGIN_PX, height - 30),
              'red: hazard (ring = 2 m clearance)   blue: distractor   grey: rock   brown: '
              'embankment   green star: spawn / finish', fill=(0, 0, 0), font=small)
    img.save(path)


def main() -> int:
    """Check every rule and return the exit code."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--worlds-dir', default='', help='hrq_worlds folder (default: installed)')
    parser.add_argument('--world', default='', help='world name (default: build_objects.yaml)')
    parser.add_argument('--config', default='', help='route.yaml')
    parser.add_argument('--png', default='', help='also draw the route map to this PNG file')
    args = parser.parse_args()
    try:
        cfg = read_yaml(args.config or config_path('route.yaml'))
        build_cfg = read_yaml(cfg['build_objects'] or config_path('build_objects.yaml'))
        build_cfg['world'] = args.world or build_cfg['world']
        worlds_dir = args.worlds_dir or get_package_share_directory('hrq_worlds')
        files = WorldFiles(worlds_dir, build_cfg['world'])
        scene = load_scene(worlds_dir, build_cfg)
        route, passes = parse_route(read_route(files.route))
        clearance, view, _ = rules(cfg)
        report = check_route(route, passes, scene, clearance, view, cfg['embankment_visit_m'],
                             cfg['sample_step_m'], cfg['start_tolerance_m'])
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as error:
        print(f'FAIL: {type(error).__name__}: {error}')
        return 1
    print(f'route: {len(route)} waypoints, {len(passes)} hazard passes')
    for name in sorted(scene.hazards):
        ok = (report.closest_m[name] >= clearance.hazard_m - 1e-6 and report.seen_m[name] > 0
              and list(passes.values()).count(name) == 1)
        print(f'{name:6} closest {report.closest_m[name]:5.2f} m  in view for '
              f'{report.seen_m[name]:4.1f} m  {"OK" if ok else "FAIL"}')
    for name, visited in report.zones_visited.items():
        print(f'zone {name:8} {"visited" if visited else "NOT visited"}')
    minutes = report.length_m / cfg['walk_speed_mps'] / 60.0
    print(f'length {report.length_m:.1f} m, about {minutes:.0f} min at '
          f'{cfg["walk_speed_mps"]:g} m/s')
    if args.png:
        terrain = load_terrain(files.model_dir(files.terrain_model))
        draw_map(args.png, scene, terrain.elevation, route, passes, report)
        print(f'map: {args.png}')
    for error in report.errors:
        print(f'  - {error}')
    if report.errors:
        print(f'FAIL: {len(report.errors)} problem(s)')
        return 1
    print(f'PASS: {len(scene.hazards)}/{len(scene.hazards)} hazards passed once and seen, '
          f'{len(report.zones_visited)}/{len(report.zones_visited)} zones visited, '
          f'clearances held')
    return 0


if __name__ == '__main__':
    sys.exit(main())
