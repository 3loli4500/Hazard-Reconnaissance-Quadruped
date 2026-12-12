"""
Label objects in a simulated camera image from their mesh, pose and the depth image (BR-12).

The object's surface points are projected into the image and compared with the depth there: a
point counts as visible only where the depth camera sees it at that distance. The box covers the
visible points, so parts that are buried or hidden behind something don't count. No ROS, no
Gazebo. Frames: camera x forward, y left, z up; image u right, v down, px.
"""

from dataclasses import dataclass
from enum import Enum
import math
from typing import Optional, Tuple

import numpy as np
from scipy import ndimage

Box = Tuple[float, float, float, float]     # left, top, right, bottom (px)


@dataclass
class Camera:
    """Pinhole camera without distortion."""

    width: int
    height: int
    horizontal_fov: float                   # rad

    @property
    def focal_px(self) -> float:
        """Focal length, px (square pixels)."""
        return self.width / 2.0 / math.tan(self.horizontal_fov / 2.0)

    def project(self, points: np.ndarray) -> np.ndarray:
        """Return (u, v, distance along the view axis) of points (n, 3) in the camera frame."""
        depth = points[:, 0]
        safe = np.where(depth > 1e-6, depth, np.nan)
        return np.stack([self.width / 2.0 - self.focal_px * points[:, 1] / safe,
                         self.height / 2.0 - self.focal_px * points[:, 2] / safe, depth], axis=1)


class Verdict(Enum):
    """What to do with one object in one image."""

    LABEL = 'label'             # visible and large enough: write its box
    ABSENT = 'absent'           # out of view, hidden, or too small or far to matter: no box
    AMBIGUOUS = 'ambiguous'     # visible, but too small or too hidden to label fairly


@dataclass
class LabelRules:
    """When a visible object gets a label."""

    min_size_px: float          # longer box side: labelled from this size
    ignore_below_px: float      # longer box side: smaller than this counts as not visible
    matters_within_m: float     # farther unclear objects are ABSENT, not AMBIGUOUS
    min_visible_share: float    # visible pixels / pixels of the whole unhidden object
    depth_tolerance_m: float    # a point this far behind the depth image still counts as visible
    depth_tolerance_share: float  # plus this share of the distance


@dataclass
class Label:
    """The verdict for one object, with its box when it is visible."""

    verdict: Verdict
    box: Optional[Box] = None
    visible_share: float = 0.0
    distance_m: float = 0.0


def surface_points(vertices: np.ndarray, faces: np.ndarray, count: int,
                   rng: np.random.Generator) -> np.ndarray:
    """Return the mesh vertices plus count points spread evenly over its surface, (n, 3)."""
    corners = vertices[faces]
    area = np.linalg.norm(np.cross(corners[:, 1] - corners[:, 0],
                                   corners[:, 2] - corners[:, 0]), axis=1)
    picked = corners[rng.choice(len(faces), count, p=area / area.sum())]
    a, b = rng.random(count), rng.random(count)
    flip = a + b > 1.0
    a[flip], b[flip] = 1.0 - a[flip], 1.0 - b[flip]
    inside = (picked[:, 0] + a[:, None] * (picked[:, 1] - picked[:, 0])
              + b[:, None] * (picked[:, 2] - picked[:, 0]))
    return np.vstack([vertices, inside])


def _pixels(u: np.ndarray, v: np.ndarray) -> int:
    """Count the different pixels hit by the points."""
    return len(np.unique(np.stack([np.floor(u), np.floor(v)]), axis=1).T)


def label_object(points_world: np.ndarray, position: np.ndarray, rotation: np.ndarray,
                 camera: Camera, depth: np.ndarray, rules: LabelRules) -> Label:
    """
    Decide whether an object seen from a camera pose gets a box, and which.

    points_world are surface points (n, 3). rotation turns camera-frame vectors into the world.
    depth is the depth image, m along the view axis; not finite means nothing was hit.
    """
    uvd = camera.project((points_world - position) @ rotation)
    ahead = uvd[uvd[:, 2] > 1e-6]
    inside = ahead[(ahead[:, 0] >= 0) & (ahead[:, 0] < camera.width)
                   & (ahead[:, 1] >= 0) & (ahead[:, 1] < camera.height)]
    if not len(inside):
        return Label(Verdict.ABSENT)
    u, v, distance = inside.T
    seen = depth[v.astype(int), u.astype(int)]
    tolerance = rules.depth_tolerance_m + rules.depth_tolerance_share * distance
    # Hidden and buried points lie behind what the camera sees. Points a little in front are on the
    # object's edge, where the pixel's centre already shows the ground behind it.
    visible = np.isfinite(seen) & (distance <= np.where(np.isfinite(seen), seen, 0.0) + tolerance)
    if not visible.any():
        return Label(Verdict.ABSENT)
    u, v = u[visible], v[visible]
    # A pixel belongs to the object when its centre is covered, so round to pixel centres.
    left, top = round(float(u.min())), round(float(v.min()))
    box = (left, top, max(round(float(u.max())), left + 1), max(round(float(v.max())), top + 1))
    share = _pixels(u, v) / _pixels(ahead[:, 0], ahead[:, 1])
    label = Label(Verdict.LABEL, box, share, float(np.median(distance[visible])))
    size = max(box[2] - box[0], box[3] - box[1])
    if size < rules.ignore_below_px:
        label.verdict = Verdict.ABSENT
    elif size < rules.min_size_px or share < rules.min_visible_share:
        near = label.distance_m <= rules.matters_within_m
        label.verdict = Verdict.AMBIGUOUS if near else Verdict.ABSENT
    return label


def yolo_line(class_id: int, box: Box, camera: Camera) -> str:
    """Return one YOLO label line: class, then box centre and size as shares of the image."""
    left, top, right, bottom = box
    return (f'{class_id} {(left + right) / 2 / camera.width:.6f} '
            f'{(top + bottom) / 2 / camera.height:.6f} '
            f'{(right - left) / camera.width:.6f} {(bottom - top) / camera.height:.6f}')


def parse_yolo_line(line: str, camera: Camera) -> Tuple[int, Box]:
    """Return (class id, box in px) of one YOLO label line."""
    cls, x, y, w, h = line.split()
    cx, cy = float(x) * camera.width, float(y) * camera.height
    half_w, half_h = float(w) * camera.width / 2, float(h) * camera.height / 2
    return int(cls), (cx - half_w, cy - half_h, cx + half_w, cy + half_h)


def box_iou(a: Box, b: Box) -> float:
    """Return the overlap of two boxes: shared area / total area (0 to 1)."""
    width = min(a[2], b[2]) - max(a[0], b[0])
    height = min(a[3], b[3]) - max(a[1], b[1])
    if width <= 0 or height <= 0:
        return 0.0
    shared = width * height
    return shared / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - shared)


def difference_box(with_objects: np.ndarray, without: np.ndarray, near: Box, margin_px: int,
                   min_change_m: float, min_change_share: float) -> Optional[Box]:
    """
    Return the box of the pixels near a label that an object brings closer in the depth image.

    Compares the same view with and without the objects, so it needs no label geometry: an
    independent check of label_object. The change must exceed min_change_m plus a share of the
    distance, because far ground differs a little between two runs. Only connected areas that
    touch the label count, not other objects behind it. None when nothing changed.
    """
    left, top = max(int(near[0]) - margin_px, 0), max(int(near[1]) - margin_px, 0)
    right, bottom = int(near[2]) + margin_px, int(near[3]) + margin_px
    a, b = with_objects[top:bottom, left:right], without[top:bottom, left:right]
    hit = np.isfinite(a)
    object_m = np.where(hit, a, 0.0)
    ground_m = np.where(np.isfinite(b), b, np.inf)
    areas, _ = ndimage.label(hit & (ground_m - object_m
                                    > min_change_m + min_change_share * object_m))
    in_label = areas[int(near[1]) - top:int(near[3]) - top,
                     int(near[0]) - left:int(near[2]) - left]
    touching = np.unique(in_label[in_label > 0])
    rows, cols = np.nonzero(np.isin(areas, touching))
    if not len(touching):
        return None
    return (left + int(cols.min()), top + int(rows.min()), left + int(cols.max()) + 1,
            top + int(rows.max()) + 1)
