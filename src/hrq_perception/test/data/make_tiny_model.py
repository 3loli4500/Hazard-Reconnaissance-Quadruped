#!/usr/bin/env python3
"""
Write tiny.onnx: a stand-in for a YOLO export, small enough to commit and to check by hand.

Input [1, 3, 32, 32]. Output [1, 6, 2]: two anchors with fixed boxes (centre 16, 16, size 8 x 8)
and two classes whose scores are the mean of the red and of the blue input plane (halved for the
second anchor). So a red image must give class "red" with score 1. Needs the `onnx` package; run
it in the offline training environment.
"""

import pathlib

import numpy as np
import onnx
from onnx import helper, numpy_helper, TensorProto

BOXES = np.array([[[16, 16], [16, 16], [8, 8], [8, 8]]], dtype=np.float32)
ANCHOR_WEIGHT = np.array([[[1.0, 0.5]]], dtype=np.float32)


def main() -> None:
    """Build, check and save the model next to this file."""
    nodes = [
        helper.make_node('ReduceMean', ['images', 'plane_axes'], ['means'], keepdims=0),
        helper.make_node('Gather', ['means', 'red_blue'], ['scores'], axis=1),
        helper.make_node('Unsqueeze', ['scores', 'last_axis'], ['scores_column']),
        helper.make_node('Mul', ['scores_column', 'anchor_weight'], ['class_scores']),
        helper.make_node('Concat', ['boxes', 'class_scores'], ['output0'], axis=1),
    ]
    constants = {'plane_axes': np.array([2, 3], dtype=np.int64),
                 'red_blue': np.array([0, 2], dtype=np.int64),
                 'last_axis': np.array([2], dtype=np.int64),
                 'anchor_weight': ANCHOR_WEIGHT, 'boxes': BOXES}
    graph = helper.make_graph(
        nodes, 'tiny',
        [helper.make_tensor_value_info('images', TensorProto.FLOAT, [1, 3, 32, 32])],
        [helper.make_tensor_value_info('output0', TensorProto.FLOAT, [1, 6, 2])],
        [numpy_helper.from_array(value, name) for name, value in constants.items()])
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid('', 18)], ir_version=9)
    helper.set_model_props(model, {'names': "{0: 'red', 1: 'blue'}"})
    onnx.checker.check_model(model)
    onnx.save(model, pathlib.Path(__file__).with_name('tiny.onnx'))


if __name__ == '__main__':
    main()
