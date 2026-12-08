// Copyright 2026 ROBOTIS CO., LTD.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// The math follows the GR00T K1 native core (ai_sapiens_groot_wbc,
// k1_wbc_orin_bundle/native/core.cpp) term for term; test_wbc_teleop.cpp
// checks it against that core on recorded inputs.

#include "ai_sapiens_sim2real/policy/wbc_teleop/sonic_core.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <regex>
#include <stdexcept>
#include <string>

namespace ai_sapiens_sim2real::wbc_teleop
{
namespace
{

void require_finite(const float * values, size_t count, const char * what)
{
  for (size_t i = 0; i < count; ++i) {
    if (!std::isfinite(values[i])) {
      throw std::invalid_argument(std::string("non-finite ") + what);
    }
  }
}

Quat normalized(Quat q)
{
  double n = 0.0;
  for (double x : q) {
    n += x * x;
  }
  n = std::sqrt(n);
  if (!std::isfinite(n) || n < 1e-8) {
    throw std::invalid_argument("invalid quaternion norm");
  }
  for (double & x : q) {
    x /= n;
  }
  return q;
}

Quat quaternion(const float * p)
{
  require_finite(p, 4, "quaternion");
  return normalized({p[0], p[1], p[2], p[3]});
}

Quat multiply(const Quat & a, const Quat & b)
{
  return {a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
    a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
    a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]};
}

std::array<double, 9> matrix(Quat q)
{
  q = normalized(q);
  const double w = q[0], x = q[1], y = q[2], z = q[3];
  return {1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
    2 * (y * x + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
    2 * (z * x - w * y), 2 * (z * y + w * x), 1 - 2 * (x * x + y * y)};
}

double heading(const Quat & q)
{
  const auto r = matrix(q);
  if (std::hypot(r[0], r[3]) < 1e-6) {
    throw std::invalid_argument("heading is undefined: root forward axis is vertical");
  }
  return std::atan2(r[3], r[0]);
}

double wrap(double angle) {return std::atan2(std::sin(angle), std::cos(angle));}

void require_permutation(const IndexArray & map, const char * what)
{
  std::array<bool, kSonicJoints> seen{};
  for (auto i : map) {
    if (i < 0 || i >= static_cast<int32_t>(kSonicJoints) || seen[i]) {
      throw std::invalid_argument(std::string("invalid joint permutation ") + what);
    }
    seen[i] = true;
  }
}

template<typename T>
void read_array(const YAML::Node & node, const char * key, std::array<T, kSonicJoints> & out)
{
  if (!node[key] || !node[key].IsSequence() || node[key].size() != kSonicJoints) {
    throw std::runtime_error(std::string("training_contract.json: ") + key +
          " must list 23 values");
  }
  for (size_t i = 0; i < kSonicJoints; ++i) {
    out[i] = node[key][i].as<T>();
  }
}

void require_equal(const YAML::Node & node, const char * key, const std::string & expected)
{
  if (!node[key] || node[key].as<std::string>() != expected) {
    throw std::runtime_error(
            std::string("training_contract.json: unsupported ") + key + " (expected " + expected +
            ")");
  }
}

void require_dims(const YAML::Node & dims, const char * name, int input, int output)
{
  const auto d = dims[name];
  if (!d || d["input"][1].as<int>() != input || d["output"][1].as<int>() != output) {
    throw std::runtime_error(
            std::string("training_contract.json: ") + name + " dimensions differ from the runtime");
  }
}

}  // namespace

SonicContract load_sonic_contract(const std::filesystem::path & model_dir)
{
  const auto path = model_dir / "training_contract.json";
  if (!std::filesystem::is_regular_file(path)) {
    throw std::runtime_error("missing " + path.string());
  }
  const YAML::Node doc = YAML::LoadFile(path.string());  // JSON is YAML
  SonicContract c;

  const auto joints = doc["joints_hardware_order"];
  if (!joints || !joints.IsSequence() || joints.size() != kSonicJoints) {
    throw std::runtime_error("training_contract.json: joints_hardware_order must list 23 joints");
  }
  for (size_t i = 0; i < kSonicJoints; ++i) {
    const auto j = joints[i];
    c.joint_names.push_back(j["name"].as<std::string>());
    c.nominal[i] = j["default_q_rad"].as<float>();
    c.kp[i] = j["kp"].as<float>();
    c.kd[i] = j["kd"].as<float>();
    c.action_scale[i] = j["action_scale_rad"].as<float>();
    c.effort_limit[i] = j["effort_limit_sim_nm"].as<float>();
    c.position_lower[i] = j["position_lower_rad"].as<float>();
    c.position_upper[i] = j["position_upper_rad"].as<float>();
  }
  read_array(doc, "isaac_to_k1_index", c.isaac_to_k1);
  read_array(doc, "k1_to_isaac_index", c.k1_to_isaac);
  require_permutation(c.isaac_to_k1, "isaac_to_k1_index");
  require_permutation(c.k1_to_isaac, "k1_to_isaac_index");

  // The runtime implements exactly the layout the WBC server accepts.
  if (doc["policy_rate_hz"].as<int>() != 50 || doc["history_length"].as<int>() != 10) {
    throw std::runtime_error("training_contract.json: policy rate must be 50 Hz, history 10");
  }
  require_equal(doc, "history_initialization", "repeat_first_observation");
  const auto order = doc["proprioception_order"];
  const std::vector<std::string> expected_order{
    "base_ang_vel", "joint_pos_rel", "joint_vel_rel", "last_action", "gravity_dir"};
  if (!order || order.as<std::vector<std::string>>() != expected_order) {
    throw std::runtime_error("training_contract.json: proprioception layout differs");
  }
  c.action_clip = doc["action_clip"].as<float>();
  if (!(c.action_clip > 0.0f)) {
    throw std::runtime_error("training_contract.json: action_clip must be positive");
  }
  require_dims(doc["model_dimensions"], "encoder", kSonicEncoderInput, kSonicToken);
  require_dims(doc["model_dimensions"], "decoder", kSonicDecoderInput, kSonicJoints);

  int smpl = -1;
  bool robot_is_zero = false;
  for (const auto & item : doc["encoder_selector"]) {
    const int index = std::stoi(item.first.as<std::string>());
    const auto branch = item.second.as<std::string>();
    if (branch == "smpl") {smpl = index;}
    if (branch == "robot" && index == 0) {robot_is_zero = true;}
  }
  if (smpl < 0 || smpl > 2 || !robot_is_zero) {
    throw std::runtime_error("training_contract.json: needs SMPL selector 0..2 and robot at 0");
  }
  c.smpl_selector = smpl;

  // Exactly one checkpoint: model_step_<N>_{encoder,decoder}.onnx.
  const std::regex decoder_name(R"(model_step_(\d+)_decoder\.onnx)");
  for (const auto & entry : std::filesystem::directory_iterator(model_dir)) {
    std::smatch m;
    const auto name = entry.path().filename().string();
    if (std::regex_match(name, m, decoder_name)) {
      if (c.checkpoint_step != 0) {
        throw std::runtime_error(model_dir.string() + " holds more than one checkpoint");
      }
      c.checkpoint_step = std::stoi(m[1]);
    }
  }
  if (c.checkpoint_step == 0) {
    throw std::runtime_error(model_dir.string() + " has no model_step_<N>_decoder.onnx");
  }
  const auto step = std::to_string(c.checkpoint_step);
  c.encoder_path = model_dir / ("model_step_" + step + "_encoder.onnx");
  c.decoder_path = model_dir / ("model_step_" + step + "_decoder.onnx");
  if (!std::filesystem::is_regular_file(c.encoder_path)) {
    throw std::runtime_error("missing " + c.encoder_path.string());
  }
  // Tokens are meaningful only to the checkpoint that produced them.
  const auto source = doc["source_checkpoint_sha256"];
  const std::string sha = source && source.IsScalar() ? source.as<std::string>() : "";
  c.checkpoint_id = (sha.size() >= 16 ? sha.substr(0, 16) : std::string("unknown")) + "@" + step;
  return c;
}

SonicHistory::SonicHistory(const SonicContract & contract)
: nominal_(contract.nominal), map_(contract.k1_to_isaac) {}

void SonicHistory::reset()
{
  initialized_ = false;
  cursor_ = 0;
  last_.fill(0.0f);
}

void SonicHistory::append(
  const float * q, const float * v, const float * gyro, const Quat & orientation, float * output)
{
  require_finite(q, kSonicJoints, "joint position");
  require_finite(v, kSonicJoints, "joint velocity");
  require_finite(gyro, 3, "angular velocity");
  const auto r = matrix(normalized(orientation));
  std::array<float, kSonicFrame> f{};
  std::copy_n(gyro, 3, f.begin());
  for (size_t i = 0; i < kSonicJoints; ++i) {
    f[3 + i] = q[map_[i]] - nominal_[map_[i]];
    f[26 + i] = v[map_[i]];
    f[49 + i] = last_[i];
  }
  for (size_t i = 0; i < 3; ++i) {
    f[72 + i] = static_cast<float>(-r[6 + i]);
  }
  require_finite(f.data(), kSonicFrame, "history frame");  // never advance on bad input
  if (!initialized_) {
    frames_.fill(f);
    initialized_ = true;
    cursor_ = 0;
  } else {
    frames_[cursor_] = f;
    cursor_ = (cursor_ + 1) % kSonicHistoryFrames;
  }
  constexpr size_t start[] = {0, 3, 26, 49, 72}, length[] = {3, 23, 23, 23, 3};
  size_t dst = 0;
  for (size_t term = 0; term < 5; ++term) {
    for (size_t t = 0; t < kSonicHistoryFrames; ++t) {
      const auto & frame = frames_[(cursor_ + t) % kSonicHistoryFrames];
      std::copy_n(frame.begin() + start[term], length[term], output + dst);
      dst += length[term];
    }
  }
}

void SonicHistory::set_last_action(const float * action, bool enabled)
{
  require_finite(action, kSonicJoints, "action");
  if (enabled) {
    std::copy_n(action, kSonicJoints, last_.begin());
    return;
  }
  last_.fill(0.0f);
  for (auto & f : frames_) {
    std::fill(f.begin() + 49, f.begin() + 72, 0.0f);
  }
}

void build_smpl_encoder_input(
  const float * joints, const float * roots, const float * wrists, const Quat & orientation,
  int selector, float * output)
{
  require_finite(joints, kSmplJointValues, "SMPL joints");
  require_finite(roots, kSmplRootValues, "SMPL roots");
  require_finite(wrists, kSmplWristValues, "SMPL wrists");
  if (selector < 0 || selector > 2) {
    throw std::invalid_argument("invalid encoder selector");
  }
  auto inverse = normalized(orientation);
  for (size_t i = 1; i < 4; ++i) {
    inverse[i] *= -1.0;
  }
  // 1591 = selector + one-hot + every encoder's fields; SMPL occupies the last 800.
  std::fill_n(output, kSonicEncoderInput, 0.0f);
  output[0] = static_cast<float>(selector);
  output[1 + selector] = 1.0f;
  std::copy_n(joints, kSmplJointValues, output + 791);
  for (size_t t = 0; t < kSonicHistoryFrames; ++t) {
    const Quat root{roots[4 * t], roots[4 * t + 1], roots[4 * t + 2], roots[4 * t + 3]};
    const auto r = matrix(multiply(inverse, root));
    for (size_t row = 0; row < 3; ++row) {
      for (size_t col = 0; col < 2; ++col) {
        output[1511 + t * 6 + row * 2 + col] = static_cast<float>(r[row * 3 + col]);
      }
    }
  }
  std::copy_n(wrists, kSmplWristValues, output + 1571);
}

void build_robot_encoder_input(
  const SonicContract & contract, const float * joints, const float * velocities,
  const float * roots, const Quat & orientation, float * output)
{
  require_finite(joints, kSonicHistoryFrames * kSonicJoints, "motion joints");
  require_finite(velocities, kSonicHistoryFrames * kSonicJoints, "motion joint velocities");
  require_finite(roots, kSmplRootValues, "motion roots");
  auto inverse = normalized(orientation);
  for (size_t i = 1; i < 4; ++i) {
    inverse[i] *= -1.0;
  }
  // Selector 0: joint positions at 4, velocities at 234, root rotations at 470.
  std::fill_n(output, kSonicEncoderInput, 0.0f);
  output[1] = 1.0f;
  for (size_t t = 0; t < kSonicHistoryFrames; ++t) {
    for (size_t j = 0; j < kSonicJoints; ++j) {
      const size_t source = t * kSonicJoints + static_cast<size_t>(contract.k1_to_isaac[j]);
      output[4 + t * 23 + j] = joints[source];
      output[234 + t * 23 + j] = velocities[source];
    }
    const Quat root{roots[4 * t], roots[4 * t + 1], roots[4 * t + 2], roots[4 * t + 3]};
    const auto r = matrix(multiply(inverse, root));
    for (size_t row = 0; row < 3; ++row) {
      for (size_t col = 0; col < 2; ++col) {
        output[470 + t * 6 + row * 2 + col] = static_cast<float>(r[row * 3 + col]);
      }
    }
  }
}

void build_idle_encoder_input(
  const SonicContract & contract, const Quat & orientation, float * output)
{
  const auto r = matrix(normalized(orientation));
  const double yaw = std::atan2(r[3], r[0]);
  // Match the reference's float32 upright rotation before its float64 product.
  const float cosine = static_cast<float>(std::cos(yaw));
  const float sine = static_cast<float>(std::sin(yaw));
  std::fill_n(output, kSonicEncoderInput, 0.0f);
  output[1] = 1.0f;
  for (size_t t = 0; t < kSonicHistoryFrames; ++t) {
    for (size_t j = 0; j < kSonicJoints; ++j) {
      output[4 + t * 23 + j] = contract.nominal[contract.k1_to_isaac[j]];
    }
    for (size_t row = 0; row < 3; ++row) {
      output[470 + t * 6 + row * 2] = static_cast<float>(r[row] * cosine + r[3 + row] * sine);
      output[470 + t * 6 + row * 2 + 1] = static_cast<float>(-r[row] * sine + r[3 + row] * cosine);
    }
  }
}

void SonicHeadingAlignment::align(
  const float * joints, const float * roots, const float * wrists, const Quat & orientation,
  int selector, float * aligned_roots, float * output)
{
  const auto robot = normalized(orientation);
  align_roots(roots, robot, aligned_roots);
  build_smpl_encoder_input(joints, aligned_roots, wrists, robot, selector, output);
}

void SonicHeadingAlignment::align_roots(
  const float * roots, const Quat & robot, float * aligned_roots)
{
  Quat offset = offset_;
  if (!has_offset_) {
    const double delta = wrap(heading(robot) - heading(quaternion(roots)));
    offset = {std::cos(delta / 2), 0.0, 0.0, std::sin(delta / 2)};
    // The reference keeps the offset as float32 and re-normalizes it on later steps.
    for (size_t i = 0; i < 4; ++i) {
      offset_[i] = static_cast<float>(offset[i]);
    }
    offset_ = normalized(offset_);
    has_offset_ = true;
  }
  for (size_t t = 0; t < kSonicHistoryFrames; ++t) {
    const Quat root{roots[4 * t], roots[4 * t + 1], roots[4 * t + 2], roots[4 * t + 3]};
    const auto aligned = normalized(multiply(offset, normalized(root)));
    for (size_t i = 0; i < 4; ++i) {
      aligned_roots[4 * t + i] = static_cast<float>(aligned[i]);
    }
  }
}

void decode_sonic_action(
  const SonicContract & contract, const float * raw, double ramp, float * action, float * target)
{
  require_finite(raw, kSonicJoints, "raw action");
  if (!std::isfinite(ramp)) {
    throw std::invalid_argument("invalid ramp");
  }
  const float gain = static_cast<float>(std::clamp(ramp, 0.0, 1.0));
  const float limit = contract.action_clip;
  for (size_t i = 0; i < kSonicJoints; ++i) {
    action[i] = std::clamp(raw[i], -limit, limit) * gain;
  }
  for (size_t i = 0; i < kSonicJoints; ++i) {
    target[i] = contract.nominal[i] + contract.action_scale[i] * action[contract.isaac_to_k1[i]];
  }
  require_finite(target, kSonicJoints, "joint target");
}

}  // namespace ai_sapiens_sim2real::wbc_teleop
