"""Tests for hrq_tools.scoring: matching, rates per distance, and average precision."""

import math

from hrq_tools.labelling import Camera
from hrq_tools.scoring import (average_precision, detection_rate, drop_unlabelled, f1, Found,
                               Frame, Outline, outline, score_frames, Truth, what_is_there)
import numpy as np
import pytest

NEAR = Truth('at_mine', (100, 100, 140, 120), 2.0)
FAR = Truth('ap_mine', (300, 50, 312, 56), 9.0)


def _frame(*found, truths=(NEAR, FAR)):
    return Frame('img', list(truths), list(found))


def test_hit_miss_and_false_alarm():
    frame = _frame(Found('at_mine', 0.9, (101, 100, 141, 121)),
                   Found('uxo_shell', 0.8, (500, 300, 540, 320)))
    score = score_frames([frame], 0.4, 0.3)
    assert score.hits == [NEAR]
    assert score.missed == [FAR]
    assert [box.cls for _, box in score.extra] == ['uxo_shell']
    assert score.repeated == 0 and score.wrong_class == []


def test_threshold_removes_weak_boxes():
    frame = _frame(Found('at_mine', 0.3, NEAR.box))
    assert score_frames([frame], 0.4, 0.3).hits == []
    assert score_frames([frame], 0.3, 0.3).hits == [NEAR]


def test_wrong_class_is_neither_a_hit_nor_a_false_alarm():
    score = score_frames([_frame(Found('uxo_shell', 0.9, NEAR.box))], 0.4, 0.3)
    assert score.hits == [] and score.extra == []
    assert score.wrong_class == [(NEAR, 'uxo_shell')]
    assert score.missed == [FAR]
    assert score_frames([_frame(Found('dog', 0.9, NEAR.box))], 0.4, 0.3, any_class=True
                        ).hits == [NEAR]


def test_second_box_on_a_hazard_is_counted_as_repeated():
    frame = _frame(Found('at_mine', 0.9, NEAR.box), Found('at_mine', 0.8, (102, 101, 142, 121)),
                   Found('uxo_shell', 0.7, NEAR.box))
    score = score_frames([frame], 0.4, 0.3)
    assert score.hits == [NEAR]
    assert score.repeated == 2
    assert score.extra == []


def test_overlap_must_be_large_enough():
    off = Found('at_mine', 0.9, (130, 100, 170, 120))           # IoU 10 / 70
    score = score_frames([_frame(off)], 0.4, 0.3)
    assert score.hits == [] and len(score.extra) == 1


def test_detection_rate_by_class_and_distance():
    frames = [_frame(Found('at_mine', 0.9, NEAR.box)), _frame(Found('ap_mine', 0.9, FAR.box))]
    score = score_frames(frames, 0.4, 0.3)
    assert detection_rate(score) == (2, 4)
    assert detection_rate(score, 'at_mine') == (1, 2)
    assert detection_rate(score, None, 0.0, 3.0) == (1, 2)
    assert detection_rate(score, 'at_mine', 3.0) == (0, 0)


def test_f1_counts_only_hazards_in_range_and_every_false_alarm():
    ranges = {'default': 8.0}
    perfect = score_frames([_frame(Found('at_mine', 0.9, NEAR.box))], 0.4, 0.3)
    assert f1(perfect, ranges) == 1.0                            # FAR is out of range
    noisy = score_frames([_frame(Found('at_mine', 0.9, NEAR.box),
                                 Found('at_mine', 0.9, (0, 0, 9, 9)))], 0.4, 0.3)
    assert f1(noisy, ranges) == pytest.approx(2 / 3)


def test_average_precision():
    hit, wrong = Found('at_mine', 0.9, NEAR.box), Found('at_mine', 0.95, (0, 0, 9, 9))
    assert average_precision([_frame(hit)], 'at_mine') == 1.0
    assert average_precision([_frame(hit, wrong)], 'at_mine') == pytest.approx(0.5)
    assert average_precision([_frame(hit)], None) == pytest.approx(0.5)   # FAR never found
    assert average_precision([_frame()], 'at_mine') == 0.0


def test_outline_of_an_object():
    camera = Camera(640, 480, math.pi / 2)
    points = np.array([[2.0, -0.2, -0.1], [2.0, 0.2, 0.1], [-1.0, 0.0, 0.0]])
    assert outline(points, camera) == pytest.approx((288, 224, 352, 256))
    assert outline(points - [5.0, 0.0, 0.0], camera) is None                  # behind
    assert outline(points + [0.0, 9.0, 0.0], camera) is None                  # out of view


def test_box_on_a_hazard_without_label_is_ignored():
    outlines = [Outline('uxo_shell', True, (500, 60, 508, 63)),
                Outline('rock', False, (10, 200, 60, 230))]
    frame = _frame(Found('at_mine', 0.9, NEAR.box), Found('uxo_shell', 0.8, (500, 60, 508, 64)),
                   Found('at_mine', 0.7, (12, 200, 60, 230)), Found('at_mine', 0.6, (1, 1, 5, 5)))
    kept = drop_unlabelled(frame, outlines, 0.1)
    assert [f.score for f in kept.found] == [0.9, 0.7, 0.6]
    assert what_is_there(kept.found[1].box, outlines, 0.1).kind == 'rock'
    assert what_is_there(kept.found[2].box, outlines, 0.1) is None
