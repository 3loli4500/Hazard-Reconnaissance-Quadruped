"""
Score detections against the true hazards, per class and distance (BR-12). No ROS.

A hazard is found when a box of its class overlaps it by at least a given share (IoU). Each box
and each hazard is used once, best score first.
"""

from collections import defaultdict
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

from hrq_tools.labelling import Box, box_iou, Camera
import numpy as np


@dataclass
class Truth:
    """A labelled hazard in one image."""

    cls: str
    box: Box
    distance_m: float


@dataclass
class Found:
    """A box of the detector in one image."""

    cls: str
    score: float
    box: Box


@dataclass
class Frame:
    """One image: what is there and what the detector says."""

    name: str
    truths: List[Truth]
    found: List[Found]


@dataclass
class Score:
    """Counts over a set of images at one confidence threshold."""

    hits: List[Truth] = field(default_factory=list)
    wrong_class: List[Tuple[Truth, str]] = field(default_factory=list)   # seen, but misnamed
    missed: List[Truth] = field(default_factory=list)
    extra: List[Tuple[str, Found]] = field(default_factory=list)         # boxes on no hazard
    repeated: int = 0                                                    # more boxes on a hazard


def _best(box: Box, truths: Sequence[Truth], used: Sequence[bool], min_iou: float,
          cls: Optional[str]) -> Optional[int]:
    """Return the index of the unused truth that the box overlaps most, or None."""
    best, best_iou = None, min_iou
    for i, truth in enumerate(truths):
        if used[i] or (cls is not None and truth.cls != cls):
            continue
        iou = box_iou(box, truth.box)
        if iou >= best_iou:
            best, best_iou = i, iou
    return best


def score_frames(frames: Sequence[Frame], threshold: float, min_iou: float,
                 any_class: bool = False) -> Score:
    """
    Match every box at or above the threshold with the hazards.

    any_class ignores the class names, to score a model that doesn't know our classes.
    """
    result = Score()
    for frame in frames:
        boxes = sorted((f for f in frame.found if f.score >= threshold), key=lambda f: -f.score)
        used, left = [False] * len(frame.truths), []
        for box in boxes:
            i = _best(box.box, frame.truths, used, min_iou, None if any_class else box.cls)
            if i is None:
                left.append(box)
            else:
                used[i] = True
                result.hits.append(frame.truths[i])
        named = [None] * len(frame.truths)
        for box in left:
            i = _best(box.box, frame.truths, [False] * len(frame.truths), min_iou, None)
            if i is None:
                result.extra.append((frame.name, box))
            elif used[i] or named[i] is not None:
                result.repeated += 1
            else:
                named[i] = box.cls
        for truth, hit, name in zip(frame.truths, used, named):
            if not hit and name is not None:
                result.wrong_class.append((truth, name))
            elif not hit:
                result.missed.append(truth)
    return result


def in_range(truth: Truth, ranges_m: Dict[str, float]) -> bool:
    """Return whether a hazard is within its class's working range."""
    return truth.distance_m <= float(ranges_m.get(truth.cls, ranges_m['default']))


def detection_rate(score: Score, cls: Optional[str] = None, near_m: float = 0.0,
                   far_m: float = float('inf')) -> Tuple[int, int]:
    """Return (found, present) for a class (None = all) with near_m < distance <= far_m."""
    def count(truths) -> int:
        return sum(1 for t in truths
                   if (cls is None or t.cls == cls) and near_m < t.distance_m <= far_m)
    hits = count(score.hits)
    return hits, hits + count(score.missed) + count(t for t, _ in score.wrong_class)


def f1(score: Score, ranges_m: Dict[str, float]) -> float:
    """Return the balance of found hazards (within working range) and false alarms, 0 to 1."""
    hits = sum(in_range(t, ranges_m) for t in score.hits)
    lost = sum(in_range(t, ranges_m) for t in score.missed)
    lost += sum(in_range(t, ranges_m) for t, _ in score.wrong_class)
    wrong = len(score.extra) + len(score.wrong_class)
    total = 2 * hits + lost + wrong
    return 2 * hits / total if total else 0.0


def average_precision(frames: Sequence[Frame], cls: Optional[str], min_iou: float = 0.5) -> float:
    """
    Return the standard average precision (area under precision over recall) of a class.

    None means every class together, names ignored.
    """
    boxes = sorted(((f.score, i, f) for i, frame in enumerate(frames) for f in frame.found
                    if cls is None or f.cls == cls), key=lambda item: -item[0])
    truths = [[t for t in frame.truths if cls is None or t.cls == cls] for frame in frames]
    total = sum(len(t) for t in truths)
    if not total:
        return 0.0
    used: Dict[int, List[bool]] = defaultdict(list)
    right = np.zeros(len(boxes))
    for k, (_, i, box) in enumerate(boxes):
        if not used[i]:
            used[i] = [False] * len(truths[i])
        match = _best(box.box, truths[i], used[i], min_iou, None)
        if match is not None:
            used[i][match] = True
            right[k] = 1.0
    recall = np.cumsum(right) / total
    precision = np.cumsum(right) / np.arange(1, len(boxes) + 1)
    if not len(boxes):
        return 0.0
    best_after = np.maximum.accumulate(precision[::-1])[::-1]
    return float(np.sum(np.diff(recall, prepend=0.0) * best_after))


@dataclass
class Outline:
    """Where an object is in an image, whether or not it is visible or labelled."""

    kind: str
    is_hazard: bool
    box: Box


def outline(points_camera: np.ndarray, camera: Camera) -> Optional[Box]:
    """Return the image box around an object's points (camera frame), or None if out of view."""
    uvd = camera.project(points_camera)
    uvd = uvd[uvd[:, 2] > 0.05]
    if not len(uvd):
        return None
    left, top = max(uvd[:, 0].min(), 0.0), max(uvd[:, 1].min(), 0.0)
    right, bottom = min(uvd[:, 0].max(), camera.width), min(uvd[:, 1].max(), camera.height)
    return (left, top, right, bottom) if right > left and bottom > top else None


def what_is_there(box: Box, outlines: Sequence[Outline], min_iou: float) -> Optional[Outline]:
    """Return the object a box lies on (largest overlap), or None for plain ground or sky."""
    best = max(outlines, key=lambda o: box_iou(box, o.box), default=None)
    return best if best is not None and box_iou(box, best.box) >= min_iou else None


def drop_unlabelled(frame: Frame, outlines: Sequence[Outline], min_iou: float) -> Frame:
    """
    Return the frame without boxes on hazards that have no label (too far, too small).

    Such a box is right, but there is no label to match, so it counts neither for nor against.
    """
    def on_label(box: Box) -> bool:
        return any(box_iou(box, t.box) >= min_iou for t in frame.truths)

    def on_unlabelled(box: Box) -> bool:
        thing = what_is_there(box, outlines, min_iou)
        return thing is not None and thing.is_hazard
    kept = [f for f in frame.found if on_label(f.box) or not on_unlabelled(f.box)]
    return Frame(frame.name, frame.truths, kept)
