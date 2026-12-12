"""
Load, generate and write the object layout of an hrq_worlds world: shared by the object tools.

Reads files only (no ROS): hazards.yaml, the terrain model, the world catalogue (spawn point), the
rocks model, zones.yaml (the embankment to keep clear of) and the class table of
build_objects.yaml. Placement logic is in hrq_tools.objects.
"""

from dataclasses import dataclass
import os
from typing import Any, Dict, List, Optional, Tuple
import xml.etree.ElementTree as ET

from hrq_tools import meshes
from hrq_tools.objects import (generate_layout, ObjectError, place, Placed, placement_errors,
                               Rules, validate_objects)
from hrq_tools.terrain import load_terrain, parse_offset, read_files, Terrain, terrain_bounds
from hrq_tools.terrain_model import (object_sdf, OBJECTS_BEGIN, OBJECTS_END, plain_material,
                                     texture_material)
from hrq_tools.zones import embankment_polygon, rock_poses, validate_zones
import numpy as np
import yaml

SHAPES = {
    'at_mine': meshes.at_mine, 'ap_mine': meshes.ap_mine, 'uxo_shell': meshes.uxo_shell,
    'can': meshes.can, 'bottle': meshes.bottle, 'tyre': meshes.tyre,
}
ROCK_SHAPE = 'rock'


@dataclass
class Site:
    """The ground a layout is placed on: terrain, spawn point and what to keep clear of."""

    terrain: Terrain
    offset: Tuple[float, float, float]
    spawn: Tuple[float, float]
    rocks: List[Tuple[float, float]]
    keep_out: List[List[Tuple[float, float]]]


@dataclass
class Layout:
    """Everything needed to write or check the objects of one world."""

    objects: List[Dict[str, Any]]
    placed: List[Placed]
    errors: List[str]                       # placement-rule breaks (empty = fine)
    class_meshes: Dict[str, Dict[str, meshes.Mesh]]   # by class, then part (rocks excluded)
    world_path: str
    site: Site


def read_yaml(path: str) -> Any:
    """Load a YAML file."""
    with open(path, encoding='utf-8') as handle:
        return yaml.safe_load(handle)


def check_classes(classes: Dict[str, Any]) -> None:
    """Reject a class table with an unknown shape, no colours or wrong sizes."""
    if not isinstance(classes, dict) or not classes:
        raise ObjectError('the class table is empty')
    for name, spec in classes.items():
        shape = spec.get('shape')
        if shape != ROCK_SHAPE and shape not in SHAPES:
            raise ObjectError(f'class {name}: unknown shape {shape!r}')
        if not isinstance(spec.get('hazard'), bool):
            raise ObjectError(f'class {name}: hazard must be true or false')
        if shape != ROCK_SHAPE and not spec.get('colours'):
            raise ObjectError(f'class {name}: needs at least one colour')
        for variant, colour in (spec.get('colours') or {}).items():
            values = colour.values() if isinstance(colour, dict) else [colour]
            if any(not isinstance(v, list) or len(v) not in (3, 4) for v in values):
                raise ObjectError(f'class {name}: colour {variant} must be [r, g, b(, a)] or '
                                  'one such per part')


SINGLE = ''          # part name of a one-part object


def build_meshes(classes: Dict[str, Any]) -> Dict[str, Dict[str, meshes.Mesh]]:
    """
    Generate each non-rock class's meshes at real size: {class: {part: mesh}}.

    One-part shapes have the single part ''. Multi-part shapes (the bottle) name their parts;
    the first part is also the collision shape.
    """
    result = {}
    for name, spec in classes.items():
        if spec['shape'] == ROCK_SHAPE:
            continue
        made = SHAPES[spec['shape']](**spec['size'])
        result[name] = made if isinstance(made, dict) else {SINGLE: made}
    return result


def mesh_file(cls: str, part: str) -> str:
    """Return the mesh file name of one part of a class."""
    return f'{cls}.obj' if part == SINGLE else f'{cls}_{part}.obj'


def part_colour(colour: Any, part: str) -> List[float]:
    """Return a part's [r, g, b(, a)]: a variant is one colour, or a colour per part."""
    return list(colour[part]) if isinstance(colour, dict) else list(colour)


def mesh_scale(obj: Dict[str, Any], spec: Dict[str, Any]) -> float:
    """Return the scale the object's mesh is drawn at (rocks: their size in m)."""
    if spec['shape'] == ROCK_SHAPE:
        return float(spec['size']['size_m']) * float(obj.get('scale', 1.0))
    return float(obj.get('scale', 1.0))


def variant_of(obj: Dict[str, Any], spec: Dict[str, Any]) -> str:
    """Return the object's variant: a colour name, or a rock mesh number."""
    if spec['shape'] == ROCK_SHAPE:
        return str(obj.get('variant', 0))
    variant = str(obj.get('variant', next(iter(spec['colours']))))
    if variant not in spec['colours']:
        raise ObjectError(f'object {obj["id"]}: unknown colour {variant!r} for class '
                          f'{obj["class"]} (known: {", ".join(spec["colours"])})')
    return variant


def keep_out_polygons(worlds_dir: str, cfg: Dict[str, Any],
                      margin_m: float) -> List[List[Tuple[float, float]]]:
    """Return the footprints (grown by margin_m) of the embankments in zones.yaml."""
    zones = validate_zones(read_yaml(os.path.join(worlds_dir, cfg['zones_file'])))
    return [embankment_polygon(z['embankment'], margin_m) for z in zones if 'embankment' in z]


def load_site(worlds_dir: str, cfg: Dict[str, Any]) -> Site:
    """Read the terrain, spawn point, scattered rocks and embankment of the configured world."""
    terrain_dir = os.path.join(worlds_dir, 'models', cfg['terrain_model'])
    terrain = load_terrain(terrain_dir)
    offset = parse_offset(read_files(terrain_dir)[terrain.world_file].decode('utf-8'))
    catalogue = read_yaml(os.path.join(worlds_dir, 'config', 'worlds', f'{cfg["world"]}.yaml'))
    spawn = (float(catalogue['spawn']['x']), float(catalogue['spawn']['y']))
    rocks_dir = os.path.join(worlds_dir, 'models', cfg['rocks_model'])
    with open(os.path.join(rocks_dir, 'model.sdf'), encoding='utf-8') as handle:
        rocks = [(x, y) for x, y, _ in rock_poses(handle.read())]
    return Site(terrain, offset, spawn, rocks,
                keep_out_polygons(worlds_dir, cfg, float(cfg['rules']['embankment_clear_m'])))


def generate_objects(worlds_dir: str, spec: Dict[str, Any],
                     cfg: Dict[str, Any]) -> List[Dict[str, Any]]:
    """Generate a seeded layout (spec: layout_objects.yaml) that fits the configured world."""
    check_classes(cfg['classes'])
    site = load_site(worlds_dir, cfg)
    return generate_layout(spec, cfg['classes'], terrain_bounds(site.terrain, site.offset),
                           site.spawn, site.rocks, site.keep_out, Rules(**cfg['rules']))


def load_layout(worlds_dir: str, cfg: Dict[str, Any],
                objects: Optional[List[Dict[str, Any]]] = None) -> Layout:
    """
    Place every object on the terrain: the given ones, or by default those of the hazards file.

    cfg is the build_objects configuration (file names, class table, rules). Raises ObjectError,
    TerrainError, OSError or yaml.YAMLError on unreadable or invalid input.
    """
    classes = cfg['classes']
    check_classes(classes)
    data = (read_yaml(os.path.join(worlds_dir, cfg['hazards_file'])) if objects is None
            else {'objects': objects})
    objects = validate_objects(data, {name: spec['hazard'] for name, spec in classes.items()})
    site = load_site(worlds_dir, cfg)
    rocks_dir = os.path.join(worlds_dir, 'models', cfg['rocks_model'])
    class_meshes = build_meshes(classes)
    placed = []
    for obj in objects:
        spec = classes[obj['class']]
        obj['variant'] = variant_of(obj, spec)
        scale = mesh_scale(obj, spec)
        if spec['shape'] == ROCK_SHAPE:
            path = os.path.join(rocks_dir, 'meshes', f'rock_{obj["variant"]}.obj')
            with open(path, encoding='utf-8') as handle:
                mesh = meshes.parse_obj(handle.read())
        else:
            parts = class_meshes[obj['class']].values()
            mesh = meshes.Mesh(np.vstack([m.vertices for m in parts]), np.zeros((0, 2)),
                               np.zeros((0, 3), dtype=int))
        height = float(np.ptp(mesh.vertices[:, 2])) * scale
        placed.append(place(obj, site.terrain, site.offset, height, cfg['normal_step_m']))
    rules = Rules(**cfg['rules'])
    errors = placement_errors(objects, site.terrain, site.offset, site.spawn, site.rocks, rules,
                              site.keep_out)
    world_path = os.path.join(worlds_dir, 'worlds', f'{cfg["world"]}.sdf')
    return Layout(objects, placed, errors, class_meshes, world_path, site)


def objects_block(layout: Layout, cfg: Dict[str, Any]) -> str:
    """Return the world text of every placed object."""
    parts = []
    for obj, placed in zip(layout.objects, layout.placed):
        spec = cfg['classes'][obj['class']]
        if spec['shape'] == ROCK_SHAPE:
            base = f"model://{cfg['rocks_model']}/"
            uri = f'{base}meshes/rock_{placed.variant}.obj'
            material = texture_material(base + 'materials/textures/rock_diffuse.jpg',
                                        base + 'materials/textures/rock_normal.jpg')
            scale = float(spec['size']['size_m']) * obj['scale']
            parts.append(object_sdf(placed, uri, scale, [('visual', uri, material, 0.0)]))
            continue
        base = f"model://{cfg['objects_model']}/meshes/"
        visuals = []
        for part in layout.class_meshes[obj['class']]:
            colour = part_colour(spec['colours'][placed.variant], part)
            see_through = 1.0 - colour[3] if len(colour) > 3 else 0.0
            visuals.append((part or 'visual', base + mesh_file(obj['class'], part),
                            plain_material(colour, cfg['roughness']), see_through))
        collision = visuals[0][1]
        parts.append(object_sdf(placed, collision, obj['scale'], visuals))
    return ''.join(parts)


def world_objects(world_xml: str) -> Dict[str, Tuple[float, ...]]:
    """Return {model name: pose (x, y, z, roll, pitch, yaw)} of the models in the objects block."""
    start, end = world_xml.find(OBJECTS_BEGIN), world_xml.find(OBJECTS_END)
    if start < 0 or end < start:
        raise ObjectError('the world file has no hrq:objects block')
    root = ET.fromstring(f'<block>{world_xml[start + len(OBJECTS_BEGIN):end]}</block>')
    result = {}
    for model in root.findall('model'):
        pose = model.find('pose')
        values = tuple(float(v) for v in (pose.text.split() if pose is not None else []))
        result[model.get('name')] = (values + (0.0,) * 6)[:6]
    return result
