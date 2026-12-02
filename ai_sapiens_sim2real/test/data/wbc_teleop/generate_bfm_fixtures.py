#!/usr/bin/env python3
"""
Regenerate the Cyclo-BFM test model (shape-only stubs, no weights).

  generate_bfm_fixtures.py <Cyclo-BFM export dir>

Writes bfm/ next to this script: the export's sim2real.yaml and human_skeleton.json,
and two tiny ONNX graphs with the export's names and shapes:
  human_encoder.onnx  observations[1, 2434] -> bfm_latent32[1, 32] (first 32 inputs)
  decoder.onnx        bfm_latent32[1, 32], proprio_history[1, 10, 75] -> actions[1, 23]
                      (0.1 x the first 23 latent values + 0 x the history sum)
"""

from pathlib import Path
import shutil
import sys

import numpy as np
import onnx
from onnx import helper, TensorProto

HERE = Path(__file__).resolve().parent
src = Path(sys.argv[1])
out = HERE / 'bfm'
out.mkdir(exist_ok=True)
for name in ('sim2real.yaml', 'human_skeleton.json'):
    shutil.copyfile(src / name, out / name)


def const(name, values, dtype=TensorProto.INT64):
    return helper.make_node('Constant', [], [name], value=helper.make_tensor(
        name + '_v', dtype, [len(values)], values))


encoder = helper.make_graph(
    [const('s', [0]), const('e', [32]), const('a', [1]),
     helper.make_node('Slice', ['observations', 's', 'e', 'a'], ['bfm_latent32'])],
    'bfm_encoder_stub',
    [helper.make_tensor_value_info('observations', TensorProto.FLOAT, [1, 2434])],
    [helper.make_tensor_value_info('bfm_latent32', TensorProto.FLOAT, [1, 32])])
decoder = helper.make_graph(
    [const('s', [0]), const('e', [23]), const('a', [1]),
     helper.make_node('Slice', ['bfm_latent32', 's', 'e', 'a'], ['z23']),
     const('k', [0.1], TensorProto.FLOAT), const('zero', [0.0], TensorProto.FLOAT),
     helper.make_node('Mul', ['z23', 'k'], ['scaled']),
     helper.make_node('ReduceSum', ['proprio_history'], ['sum'], keepdims=0),
     helper.make_node('Mul', ['sum', 'zero'], ['nothing']),
     helper.make_node('Add', ['scaled', 'nothing'], ['actions'])],
    'bfm_decoder_stub',
    [helper.make_tensor_value_info('bfm_latent32', TensorProto.FLOAT, [1, 32]),
     helper.make_tensor_value_info('proprio_history', TensorProto.FLOAT, [1, 10, 75])],
    [helper.make_tensor_value_info('actions', TensorProto.FLOAT, [1, 23])])
for graph, name in ((encoder, 'human_encoder'), (decoder, 'decoder')):
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid('', 17)])
    model.ir_version = 8
    onnx.checker.check_model(model)
    onnx.save(model, out / f'{name}.onnx')
print('wrote', out, np.__version__)
