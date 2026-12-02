#!/usr/bin/env python3
"""
Regenerate the MorphMimic wbc_teleop test fixtures from the MorphMimic native core.

  PYTHONPATH=<morph_mimic checkout>/deployment
  generate_morph_fixtures.py <morph_mimic checkout> <native release dir>

Writes, next to this script:
  morph_core_parity.json  inputs and expected outputs of the policy engine step
                          (packed policy input and joint target) on seeded random
                          data, from the native core (deploy/native/core_test_api.cpp)
                          and the deployment's turn_human / human_stand
  morph/                  the release's model_constants.h, the k1.json fields the
                          runtime reads, a tiny human_packed.onnx (3821 -> first 29
                          inputs) and a manifest.json with their checksums
"""

import ctypes
import hashlib
import json
import math
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

from deploy.sim2sim.human import human_stand, turn_human
import numpy as np
import onnx
from onnx import helper, numpy_helper, TensorProto

HERE = Path(__file__).resolve().parent
checkout, release = Path(sys.argv[1]), Path(sys.argv[2])
native = checkout / 'deployment/deploy/native'
build = Path(tempfile.mkdtemp())
lib_path = build / 'libmorph_core.so'
subprocess.run(
    ['g++', '-O2', '-shared', '-fPIC', '-std=c++17', '-I', str(release), '-I', str(native),
     str(native / 'core_test_api.cpp'), '-o', str(lib_path)],
    check=True)
lib = ctypes.CDLL(str(lib_path))
FP = np.ctypeslib.ndpointer(np.float32, flags='C_CONTIGUOUS')
DP = np.ctypeslib.ndpointer(np.float64, flags='C_CONTIGUOUS')
lib.morph_create.restype = ctypes.c_void_p
lib.morph_reset.argtypes = [ctypes.c_void_p]
lib.morph_prepare.argtypes = [ctypes.c_void_p, FP, FP, FP, FP, DP, FP]
lib.morph_action.argtypes = [ctypes.c_void_p, FP, FP, ctypes.c_int]
lib.morph_idle.argtypes = [ctypes.c_void_p, FP, FP, ctypes.c_double, FP]
lib.morph_error.restype = ctypes.c_char_p


def ok(code):
    if code:
        raise RuntimeError(lib.morph_error().decode())


def quat_mul(a, b):
    return np.array([
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]])


def yaw(q):
    return math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))


UNDO = np.array([0.5, -0.5, -0.5, -0.5])
doc = json.loads((release / 'k1.json').read_text())
robot = doc['robot']
nominal = np.array(robot['default_joint_pos'], np.float32)
rng = np.random.default_rng(204)


def robot_quat(heading):
    q = np.array([math.cos(heading / 2), 0.05 * rng.normal(), 0.05 * rng.normal(),
                  math.sin(heading / 2)])
    return (q / np.linalg.norm(q)).astype(np.float32)


def operator_window(heading, origin):
    window = np.repeat(human_stand()[None], 10, axis=0)
    window = turn_human(window, heading, np.asarray(origin))
    window[:, 0::7] += np.arange(10)[:, None] * 0.01  # walking forward
    return window.astype(np.float32)


# PolicyEngine::step (build_context/native/policy_engine.h) around the native core.
core = lib.morph_create()
steps = []
mode = -1
turn = origin_x = origin_y = 0.0
plan = [(0, 0.3, 0.02), (0, 0.32, 0.04), (1, 0.35, 0.5), (1, 0.6, 1.0), (0, 0.7, 1.0),
        (1, 0.9, 1.0)]
for index, (step_mode, heading, ramp) in enumerate(plan):
    q = (nominal + 0.1 * rng.normal(size=23)).astype(np.float32)
    v = (0.3 * rng.normal(size=23)).astype(np.float32)
    gyro = (0.1 * rng.normal(size=3)).astype(np.float32)
    quat = robot_quat(heading)
    window = operator_window(float(rng.normal()), [0.4 * rng.normal(), 0.4 * rng.normal()])
    raw = (0.8 * rng.normal(size=29)).astype(np.float32)
    raw[index] = 25.0  # beyond the clip
    orientation = quat.astype(np.float64)
    orientation /= np.linalg.norm(orientation)
    if step_mode != mode:
        if step_mode:
            human = quat_mul(window[0, 3:7].astype(np.float64), UNDO)
            turn = yaw(orientation) - yaw(human)
            origin_x, origin_y = float(window[0, 0]), float(window[0, 1])
        else:
            turn, origin_x, origin_y = yaw(orientation), 0.0, 0.0
        mode = step_mode
    source = window.astype(np.float64) if step_mode else np.repeat(human_stand()[None], 10, 0)
    turned = np.ascontiguousarray(turn_human(source, turn, np.array([origin_x, origin_y])),
                                  np.float64)
    packed = np.zeros(3821, np.float32)
    ok(lib.morph_prepare(core, q, v, quat, gyro, turned.ravel(), packed))
    idle = np.zeros(670, np.float32)
    ok(lib.morph_idle(core, q, quat, turn, idle))
    packed[3150:3820] = idle
    packed[3820] = float(step_mode)
    action = (np.clip(raw, -20.0, 20.0) * np.float32(ramp)).astype(np.float32)
    target = np.zeros(23, np.float32)
    ok(lib.morph_action(core, action, target, 1))
    steps.append({
        'mode': step_mode, 'ramp': ramp, 'q': q, 'v': v, 'gyro': gyro, 'quat': quat,
        'window': window.ravel() if step_mode else [], 'raw': raw, 'packed': packed,
        'target': target})


def rounded(value):
    if isinstance(value, np.ndarray):
        return [float(f'{x:.9g}') for x in value.ravel()]
    if isinstance(value, list):
        return value
    return value


fixture = {'steps': [{k: rounded(v) for k, v in s.items()} for s in steps]}
(HERE / 'morph_core_parity.json').write_text(json.dumps(fixture))

# A release folder with the real constants and a weight-free policy.
out = HERE / 'morph'
shutil.rmtree(out, ignore_errors=True)
out.mkdir()
shutil.copy(release / 'model_constants.h', out / 'model_constants.h')
keep = ('native_joint_names', 'imu_body', 'default_joint_pos', 'action_scale', 'translator',
        'pd', 'position_limits')
(out / 'k1.json').write_text(json.dumps({
    'robot': {k: robot[k] for k in keep},
    'human_adaptation': {'epoch': doc['human_adaptation']['epoch']}}, indent=1))
graph = helper.make_graph(
    [helper.make_node('Slice', ['packed', 'start', 'end', 'axis'], ['action_teleop'])], 'stub',
    [helper.make_tensor_value_info('packed', TensorProto.FLOAT, [1, 3821])],
    [helper.make_tensor_value_info('action_teleop', TensorProto.FLOAT, [1, 29])],
    [numpy_helper.from_array(np.array([v], np.int64), n)
     for n, v in (('start', 0), ('end', 29), ('axis', 1))])
model = helper.make_model(graph, opset_imports=[helper.make_opsetid('', 13)])
model.ir_version = 8
onnx.save(model, out / 'human_packed.onnx')
manifest = json.loads((release / 'manifest.json').read_text())
manifest['files'] = {
    name: hashlib.sha256((out / name).read_bytes()).hexdigest()
    for name in ('human_packed.onnx', 'model_constants.h', 'k1.json')}
(out / 'manifest.json').write_text(json.dumps(manifest, indent=2))
print('wrote', HERE / 'morph_core_parity.json', 'and', out)
