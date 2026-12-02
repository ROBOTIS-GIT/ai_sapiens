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

// The observation follows the hc sim2real Cyclo WBC human observation
// (src/policy/cyclo_wbc/human_observation.cpp, preview schema), the decode its
// action pipeline (target = default + scale * action).

#include "ai_sapiens_sim2real/policy/wbc_teleop/bfm_core.hpp"

#include <yaml-cpp/yaml.h>

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace ai_sapiens_sim2real::wbc_teleop
{
namespace
{

const char * const kK1Joints[kTeleopJoints] = {
  "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint", "left_knee_joint",
  "left_ankle_pitch_joint", "left_ankle_roll_joint", "right_hip_pitch_joint",
  "right_hip_roll_joint", "right_hip_yaw_joint", "right_knee_joint", "right_ankle_pitch_joint",
  "right_ankle_roll_joint", "waist_yaw_joint", "left_shoulder_pitch_joint",
  "left_shoulder_roll_joint", "left_shoulder_yaw_joint", "left_elbow_joint",
  "left_wrist_roll_joint", "right_shoulder_pitch_joint", "right_shoulder_roll_joint",
  "right_shoulder_yaw_joint", "right_elbow_joint", "right_wrist_roll_joint"};

[[noreturn]] void fail(const std::filesystem::path & file, const std::string & what)
{
  throw std::runtime_error(file.string() + ": " + what);
}

double finite(const YAML::Node & node, const std::filesystem::path & file, const std::string & what)
{
  const double v = node.as<double>();
  if (!std::isfinite(v)) {
    fail(file, what + " is not finite");
  }
  return v;
}

}  // namespace

BfmContract load_bfm_contract(const std::filesystem::path & model_dir)
{
  BfmContract c;
  const auto yaml_path = model_dir / "sim2real.yaml";
  const auto skeleton_path = model_dir / "human_skeleton.json";
  c.encoder_path = model_dir / "human_encoder.onnx";
  c.decoder_path = model_dir / "decoder.onnx";
  for (const auto & p : {yaml_path, skeleton_path, c.encoder_path, c.decoder_path}) {
    if (!std::filesystem::is_regular_file(p)) {
      fail(p, "missing (a Cyclo-BFM export: sim2real.yaml, human_skeleton.json, "
        "human_encoder.onnx, decoder.onnx)");
    }
  }

  const YAML::Node doc = YAML::LoadFile(yaml_path.string());
  if (std::abs(doc["step_dt"].as<double>() - 0.02) > 1e-9) {
    fail(yaml_path, "step_dt must be 0.02 (50 Hz)");
  }
  const auto names = doc["policy_joints"];
  if (!names || names.size() != kTeleopJoints) {
    fail(yaml_path, "policy_joints must list the 23 K1 joints");
  }
  const auto action = doc["actions"]["joint_pos"];
  const auto scale = action["scale"];
  if (!scale || scale.size() != kTeleopJoints) {
    fail(yaml_path, "actions.joint_pos.scale must list 23 values");
  }
  if (action["clip"] && !action["clip"].IsNull()) {
    fail(yaml_path, "actions.joint_pos.clip is not supported (the export has none)");
  }
  if (action["offset"] && action["offset"].as<std::string>("") != "default_position") {
    fail(yaml_path, "actions.joint_pos.offset must be default_position");
  }
  const auto schema = doc["observations"]["cyclo_wbc_human"]["schema"].as<std::string>("");
  if (schema != "cyclo.wbc.smpl24.preview.v2") {
    fail(yaml_path, "observation schema must be cyclo.wbc.smpl24.preview.v2, got '" + schema + "'");
  }
  for (size_t i = 0; i < kTeleopJoints; ++i) {
    const auto name = names[i].as<std::string>();
    if (name != kK1Joints[i]) {
      fail(yaml_path, "policy_joints[" + std::to_string(i) + "] is " + name + ", expected " +
        kK1Joints[i] + " (K1 order)");
    }
    const auto p = doc["joint_properties"][name];
    if (!p) {
      fail(yaml_path, "joint_properties lacks " + name);
    }
    c.joints.joint_names.push_back(name);
    c.nominal[i] = finite(p["default_position"], yaml_path, name + ".default_position");
    c.joints.kp[i] = static_cast<float>(finite(p["stiffness"], yaml_path, name + ".stiffness"));
    c.joints.kd[i] = static_cast<float>(finite(p["damping"], yaml_path, name + ".damping"));
    const auto limit = p["position_limit"];
    if (!limit || limit.size() != 2) {
      fail(yaml_path, name + ".position_limit must be [lower, upper]");
    }
    c.joints.position_lower[i] = static_cast<float>(finite(limit[0], yaml_path, name + " limit"));
    c.joints.position_upper[i] = static_cast<float>(finite(limit[1], yaml_path, name + " limit"));
    // The export has no effort limits; the effort check stays off for this model.
    c.joints.effort_limit[i] = 1.0e6f;
    c.scale[i] = finite(scale[i], yaml_path, "scale");
    if (name == "waist_yaw_joint") {
      c.waist = i;
    }
  }

  const YAML::Node skeleton = YAML::LoadFile(skeleton_path.string());  // JSON is YAML
  const auto pos = skeleton["stand"]["pos"];
  const auto quat = skeleton["stand"]["quat"];
  if (!pos || !quat || pos.size() != 24 || quat.size() != 24) {
    fail(skeleton_path, "stand.pos / stand.quat must list 24 joints");
  }
  for (size_t j = 0; j < 24; ++j) {
    double norm = 0.0;
    for (size_t k = 0; k < 3; ++k) {
      c.stand[j * 7 + k] = static_cast<float>(finite(pos[j][k], skeleton_path, "stand.pos"));
    }
    for (size_t k = 0; k < 4; ++k) {  // scalar first (WXYZ)
      const double v = finite(quat[j][k], skeleton_path, "stand.quat");
      c.stand[j * 7 + 3 + k] = static_cast<float>(v);
      norm += v * v;
    }
    if (std::abs(norm - 1.0) > 0.02) {
      fail(skeleton_path, "stand.quat[" + std::to_string(j) + "] is not a unit quaternion");
    }
  }
  return c;
}

BfmCore::BfmCore(const BfmContract & contract)
: c_(contract) {}

void BfmCore::reset()
{
  history_.fill(0.0f);
  last_.fill(0.0f);
  filled_ = false;
  alignment_.reset();
}

void BfmCore::build_input(
  const RobotState & robot, const float * window, size_t held, float * input)
{
  const Eigen::Quaternionf quat(
    static_cast<float>(robot.orientation[0]), static_cast<float>(robot.orientation[1]),
    static_cast<float>(robot.orientation[2]), static_cast<float>(robot.orientation[3]));
  if (!quat.coeffs().allFinite() || std::abs(quat.squaredNorm() - 1.0f) > 0.02f) {
    throw std::invalid_argument("invalid base orientation");
  }
  const Eigen::Matrix3f rotation = quat.normalized().toRotationMatrix();

  // One robot frame (oldest first in the history; the first repeats ten times).
  std::array<float, kBfmFrame> frame{};
  for (size_t j = 0; j < kTeleopJoints; ++j) {
    frame[j] = robot.q[j] - static_cast<float>(c_.nominal[j]);
    frame[kTeleopJoints + j] = robot.v[j];
    frame[2 * kTeleopJoints + 6 + j] = last_[j];
  }
  for (size_t k = 0; k < 3; ++k) {
    frame[2 * kTeleopJoints + k] = robot.gyro[k];
    frame[2 * kTeleopJoints + 3 + k] = -rotation(2, static_cast<Eigen::Index>(k));
  }
  if (!std::all_of(frame.begin(), frame.end(), [](float v) {return std::isfinite(v);})) {
    throw std::invalid_argument("nonfinite robot frame");
  }
  if (!filled_) {
    for (size_t f = 0; f < kBfmHistoryFrames; ++f) {
      std::copy(frame.begin(), frame.end(), history_.begin() + f * kBfmFrame);
    }
    filled_ = true;
  } else {
    std::copy(history_.begin() + kBfmFrame, history_.end(), history_.begin());
    std::copy(frame.begin(), frame.end(), history_.end() - kBfmFrame);
  }
  std::copy(history_.begin(), history_.end(), input);

  // The human window: aged by `held` frames (the newest repeats), or the stand.
  float * human = input + kBfmHistory;
  const size_t shift = std::min<size_t>(held, kBfmHistoryFrames - 1);
  for (size_t k = 0; k < kBfmHistoryFrames; ++k) {
    const float * src = window != nullptr ?
      window + kBfmHumanFrame * std::min(k + shift, kBfmHistoryFrames - 1) : c_.stand.data();
    std::copy(src, src + kBfmHumanFrame, human + k * kBfmHumanFrame);
  }
  for (size_t i = 0; i < kBfmWindow; ++i) {
    if (!std::isfinite(human[i])) {
      throw std::invalid_argument("nonfinite human window");
    }
  }

  // Heading alignment per epoch: robot-forward is SMPL +Z in the Rz(90) Rx(90) rest.
  if (!alignment_) {
    const float * r = human + 3;
    const Eigen::Matrix3f pelvis =
      Eigen::Quaternionf(r[0], r[1], r[2], r[3]).normalized().toRotationMatrix();
    alignment_ = std::atan2(pelvis(1, 2), pelvis(0, 2)) - std::atan2(rotation(1, 0),
        rotation(0, 0));
  }
  const Eigen::Quaternionf torso =
    Eigen::AngleAxisf(static_cast<float>(*alignment_), Eigen::Vector3f::UnitZ()) *
    quat.normalized() * Eigen::AngleAxisf(robot.q[c_.waist], Eigen::Vector3f::UnitZ());
  input[kBfmTorsoOffset + 0] = torso.w();
  input[kBfmTorsoOffset + 1] = torso.x();
  input[kBfmTorsoOffset + 2] = torso.y();
  input[kBfmTorsoOffset + 3] = torso.z();
}

void BfmCore::decode(const float * raw, double ramp, float * target)
{
  const float gain = static_cast<float>(std::clamp(ramp, 0.0, 1.0));
  for (size_t j = 0; j < kTeleopJoints; ++j) {
    if (!std::isfinite(raw[j])) {
      throw std::invalid_argument("nonfinite action");
    }
    last_[j] = raw[j] * gain;  // the applied normalized action feeds the next history frame
    target[j] = static_cast<float>(c_.nominal[j] + c_.scale[j] * last_[j]);
  }
}

}  // namespace ai_sapiens_sim2real::wbc_teleop
