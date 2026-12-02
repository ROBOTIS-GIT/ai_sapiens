#!/usr/bin/env python3
"""
Regenerate the wbc_teleop test fixtures from the GR00T K1 native core.

  generate_fixtures.py <ai_sapiens_groot_wbc any2any checkout> <SONIC model dir (Any2Any export)>

Writes, next to this script:
  sonic_core_parity.json  inputs and the native core's outputs (history, encoders,
                          heading alignment, action decode) on seeded random data
  model/                  the SONIC training_contract.json plus two tiny ONNX
                          models with the SONIC shapes (encoder: first 64 inputs,
                          decoder: first 23 inputs), so runtime tests need no weights
"""

import ctypes
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

import numpy as np
import onnx
from onnx import helper, TensorProto

HERE = Path(__file__).resolve().parent
checkout, model_dir = Path(sys.argv[1]), Path(sys.argv[2])
core_src = checkout / 'deployment/source_snapshot/data/k1_wbc_orin_bundle/native/core.cpp'
build = Path(tempfile.mkdtemp())
lib_path = build / 'libk1core.so'
subprocess.run(
    ['g++', '-O2', '-shared', '-fPIC', '-std=c++17', str(core_src), '-o', str(lib_path)],
    check=True)
lib = ctypes.CDLL(str(lib_path))
FP = np.ctypeslib.ndpointer(np.float32, flags='C_CONTIGUOUS')
IP = np.ctypeslib.ndpointer(np.int32, flags='C_CONTIGUOUS')
DP = np.ctypeslib.ndpointer(np.float64, flags='C_CONTIGUOUS')
lib.k1_history_create.restype = ctypes.c_void_p
lib.k1_history_create.argtypes = [FP, IP]
lib.k1_history_append.argtypes = [ctypes.c_void_p, FP, FP, FP, FP, FP]
lib.k1_history_action.argtypes = [ctypes.c_void_p, FP, ctypes.c_int]
lib.k1_smpl_encoder.argtypes = [FP, FP, FP, FP, ctypes.c_int, FP]
lib.k1_idle_encoder.argtypes = [FP, IP, FP, FP]
lib.k1_smpl_align_encoder.argtypes = [FP, FP, FP, FP, ctypes.c_int, ctypes.c_int, FP, FP, FP, DP]
lib.k1_decode_action.argtypes = [FP, FP, FP, IP, ctypes.c_double, ctypes.c_double, FP, FP]
lib.k1_core_error.restype = ctypes.c_char_p


def ok(code):
    if code:
        raise RuntimeError(lib.k1_core_error().decode())


contract = json.loads((model_dir / 'training_contract.json').read_text())
joints = contract['joints_hardware_order']
nominal = np.array([j['default_q_rad'] for j in joints], np.float32)
scale = np.array([j['action_scale_rad'] for j in joints], np.float32)
to_isaac = np.array(contract['k1_to_isaac_index'], np.int32)
to_k1 = np.array(contract['isaac_to_k1_index'], np.int32)
selector = int(next(k for k, v in contract['encoder_selector'].items() if v == 'smpl'))

rng = np.random.default_rng(7)


def unit_quat(yaw, tilt=0.1):
    q = np.array([np.cos(yaw / 2), tilt * rng.normal(), tilt * rng.normal(), np.sin(yaw / 2)])
    return (q / np.linalg.norm(q)).astype(np.float32)


fixture = {'selector': selector, 'history': [], 'action_clip': contract['action_clip']}
h = lib.k1_history_create(nominal, to_isaac)
for step in range(4):
    q = (nominal + 0.2 * rng.normal(size=23)).astype(np.float32)
    v = rng.normal(size=23).astype(np.float32)
    gyro = rng.normal(size=3).astype(np.float32)
    quat = unit_quat(0.3 * step)
    out = np.zeros(750, np.float32)
    ok(lib.k1_history_append(h, q, v, gyro, quat, out))
    action = rng.normal(size=23).astype(np.float32)
    ok(lib.k1_history_action(h, action, 1))
    fixture['history'].append({'q': q.tolist(), 'v': v.tolist(), 'gyro': gyro.tolist(),
                               'quat': quat.tolist(), 'output': out.tolist(),
                               'action': action.tolist()})

ref_joints = rng.normal(scale=0.3, size=720).astype(np.float32)
roots = np.concatenate([unit_quat(1.2 + 0.01 * t, 0.05) for t in range(10)]).astype(np.float32)
wrists = rng.normal(scale=0.2, size=20).astype(np.float32)
robot = unit_quat(-0.4, 0.05)
enc = np.zeros(1591, np.float32)
ok(lib.k1_smpl_encoder(ref_joints, roots, wrists, robot, selector, enc))
idle = np.zeros(1591, np.float32)
ok(lib.k1_idle_encoder(nominal, to_isaac, robot, idle))
offset, aligned, align_enc, yaw = (np.zeros(4, np.float32), np.zeros(40, np.float32),
                                   np.zeros(1591, np.float32), np.zeros(4, np.float64))
ok(lib.k1_smpl_align_encoder(ref_joints, roots, wrists, robot, selector, 1, offset, aligned,
                             align_enc, yaw))
robot2 = unit_quat(0.2, 0.05)
aligned2, align_enc2 = np.zeros(40, np.float32), np.zeros(1591, np.float32)
ok(lib.k1_smpl_align_encoder(ref_joints, roots, wrists, robot2, selector, 0, offset, aligned2,
                             align_enc2, yaw))
raw = (5 * rng.normal(size=23)).astype(np.float32)
raw[3] = 40.0  # beyond the clip
action, target = np.zeros(23, np.float32), np.zeros(23, np.float32)
ok(lib.k1_decode_action(raw, nominal, scale, to_k1, float(contract['action_clip']), 0.6,
                        action, target))
fixture.update({
    'smpl': {'joints': ref_joints.tolist(), 'roots': roots.tolist(), 'wrists': wrists.tolist(),
             'robot': robot.tolist(), 'encoder': enc.tolist(), 'idle_encoder': idle.tolist()},
    'align': {'robot_first': robot.tolist(), 'encoder_first': align_enc.tolist(),
              'robot_second': robot2.tolist(), 'encoder_second': align_enc2.tolist()},
    'decode': {'raw': raw.tolist(), 'ramp': 0.6, 'action': action.tolist(),
               'target': target.tolist()},
})
(HERE / 'sonic_core_parity.json').write_text(json.dumps(fixture))


def slice_model(path, inputs, outputs, input_name):
    graph = helper.make_graph(
        [helper.make_node('Slice', [input_name, 'starts', 'ends', 'axes'], ['out'])],
        'sonic_shape_stub',
        [helper.make_tensor_value_info(input_name, TensorProto.FLOAT, [1, inputs])],
        [helper.make_tensor_value_info('out', TensorProto.FLOAT, [1, outputs])],
        [helper.make_tensor('starts', TensorProto.INT64, [1], [0]),
         helper.make_tensor('ends', TensorProto.INT64, [1], [outputs]),
         helper.make_tensor('axes', TensorProto.INT64, [1], [1])])
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid('', 13)])
    model.ir_version = 8
    onnx.checker.check_model(model)
    onnx.save(model, str(path))


stub = HERE / 'model'
stub.mkdir(exist_ok=True)
shutil.copyfile(model_dir / 'training_contract.json', stub / 'training_contract.json')
slice_model(stub / 'model_step_1_encoder.onnx', 1591, 64, 'obs_dict')
slice_model(stub / 'model_step_1_decoder.onnx', 814, 23, 'obs_dict')
c = json.loads((stub / 'training_contract.json').read_text())
c['fine_tuning_step'] = 1
(stub / 'training_contract.json').write_text(json.dumps(c, indent=1))
print('wrote', HERE / 'sonic_core_parity.json', 'and', stub)
