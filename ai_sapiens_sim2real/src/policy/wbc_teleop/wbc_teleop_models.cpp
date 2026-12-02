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

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include "ai_sapiens_sim2real/config/wbc_teleop_behavior.hpp"
#include "ai_sapiens_sim2real/policy/onnx_inference.hpp"
#include "ai_sapiens_sim2real/policy/wbc_teleop/bfm_core.hpp"
#include "ai_sapiens_sim2real/policy/wbc_teleop/morph_core.hpp"
#include "ai_sapiens_sim2real/policy/wbc_teleop/sonic_core.hpp"
#include "ai_sapiens_sim2real/policy/wbc_teleop/wbc_teleop_model.hpp"

namespace ai_sapiens_sim2real::wbc_teleop
{
namespace
{

std::string single_input(const OnnxInference & model, int64_t size, const std::string & path)
{
  if (model.get_input_names().size() != 1 || model.get_input_sizes().front() != size) {
    throw std::runtime_error(path + ": expected one input of " + std::to_string(size) + " values");
  }
  return model.get_input_names().front();
}

/**
 * GR00T SONIC encoder/decoder (Any2Any).
 *   IDLE: G1 idle encoder. POSE: SMPL encoder on the reference, heading fixed
 *   per POSE epoch. Decoder on the token and the 750-value history.
 */
class SonicModel : public WbcTeleopModel
{
public:
  explicit SonicModel(const WbcTeleopBehavior & behavior)
  : contract_(load_sonic_contract(behavior.model_dir)), history_(contract_)
  {
    joints_.joint_names = contract_.joint_names;
    joints_.kp = contract_.kp;
    joints_.kd = contract_.kd;
    joints_.effort_limit = contract_.effort_limit;
    joints_.position_lower = contract_.position_lower;
    joints_.position_upper = contract_.position_upper;
    description_ = "sonic step " + std::to_string(contract_.checkpoint_step) + " (" +
      behavior.model_dir.string() + ")";

    encoder_ = std::make_unique<OnnxInference>(contract_.encoder_path.string());
    decoder_ = std::make_unique<OnnxInference>(contract_.decoder_path.string());
    encoder_input_name_ = single_input(*encoder_, kSonicEncoderInput,
        contract_.encoder_path.string());
    decoder_input_name_ = single_input(*decoder_, kSonicDecoderInput,
        contract_.decoder_path.string());
    encoder_obs_[encoder_input_name_].resize(kSonicEncoderInput);
    decoder_obs_[decoder_input_name_].resize(kSonicDecoderInput);
    // Warm both sessions up at load time (not on the RT thread): the first run of
    // a large model allocates and initializes for tens of milliseconds.
    build_idle_encoder_input(
      contract_, {1.0, 0.0, 0.0, 0.0}, encoder_obs_.at(encoder_input_name_).data());
    for (int i = 0; i < 3; ++i) {
      static_cast<void>(encoder_->run(encoder_obs_));
      static_cast<void>(decoder_->run(decoder_obs_));
    }
  }

  const JointContract & joints() const override {return joints_;}
  size_t reference_values() const override {return reference_values_for_model("sonic");}
  std::string description() const override {return description_;}
  const float * latent() const override {return token_.data();}
  std::string checkpoint() const override {return contract_.checkpoint_id;}

  void reset() override
  {
    history_.reset();
    heading_.reset();
    last_mode_ = ReferenceMode::None;
  }

  void step(
    const RobotState & robot, ReferenceMode mode, const float * reference, double ramp,
    JointArray & target) override
  {
    history_.append(robot.q.data(), robot.v.data(), robot.gyro.data(), robot.orientation,
      proprioception_.data());
    auto & encoder_input = encoder_obs_.at(encoder_input_name_);
    if (mode == ReferenceMode::Latent) {
      // An external token (a VLA) takes the encoder's place, as in the upstream
      // latent protocol: the decoder still closes the loop on the robot history.
      std::copy(reference, reference + kSonicToken, token_.begin());
    } else {
      if (mode == ReferenceMode::Pose) {
        if (last_mode_ != ReferenceMode::Pose) {
          heading_.reset();  // a new POSE epoch re-centres the operator's heading
        }
        heading_.align(
          reference, reference + kSmplJointValues, reference + kSmplJointValues + kSmplRootValues,
          robot.orientation, contract_.smpl_selector, aligned_roots_.data(), encoder_input.data());
      } else {
        build_idle_encoder_input(contract_, robot.orientation, encoder_input.data());
      }
      const auto token = encoder_->run(encoder_obs_);
      if (token.size() != kSonicToken) {
        throw std::runtime_error("SONIC encoder returned a wrong token size");
      }
      std::copy(token.begin(), token.end(), token_.begin());
    }
    last_mode_ = mode;

    auto & decoder_input = decoder_obs_.at(decoder_input_name_);
    std::copy(token_.begin(), token_.end(), decoder_input.begin());
    std::copy(proprioception_.begin(), proprioception_.end(),
      decoder_input.begin() + kSonicToken);
    const auto raw = decoder_->run(decoder_obs_);
    decode_sonic_action(contract_, raw.data(), ramp, action_.data(), target.data());
    history_.set_last_action(action_.data(), true);
  }

private:
  SonicContract contract_;
  JointContract joints_;
  std::string description_;
  std::unique_ptr<OnnxInference> encoder_, decoder_;
  std::string encoder_input_name_, decoder_input_name_;
  std::unordered_map<std::string, std::vector<float>> encoder_obs_, decoder_obs_;
  std::array<float, kSonicToken> token_{};
  SonicHistory history_;
  SonicHeadingAlignment heading_;
  std::array<float, kSonicProprioception> proprioception_{};
  std::array<float, kSmplRootValues> aligned_roots_{};
  JointArray action_{};
  ReferenceMode last_mode_{ReferenceMode::None};
};

/**
 * MorphMimic packed policy (one ONNX, 3821 -> 29).
 *   IDLE: Motion branch on the nominal stand. POSE: Human branch on the
 *   operator window turned onto the robot, heading and origin fixed per epoch.
 */
class MorphModel : public WbcTeleopModel
{
public:
  explicit MorphModel(const WbcTeleopBehavior & behavior)
  : contract_(load_morph_contract(behavior.model_dir)), core_(contract_)
  {
    description_ = "morph epoch " + std::to_string(contract_.epoch) + " (" +
      behavior.model_dir.string() + ")";
    session_ = std::make_unique<OnnxInference>(contract_.model_path.string());
    input_name_ = single_input(*session_, kMorphPackedInput, contract_.model_path.string());
    if (session_->get_output_size() != static_cast<int64_t>(kMorphActions)) {
      throw std::runtime_error(contract_.model_path.string() + ": expected 29 actions");
    }
    obs_[input_name_].resize(kMorphPackedInput);
    // Warm-up on the nominal stand, off the RT thread.
    RobotState stand;
    for (size_t i = 0; i < kTeleopJoints; ++i) {
      stand.q[i] = static_cast<float>(contract_.nominal[i]);
    }
    for (int i = 0; i < 3; ++i) {
      core_.build_input(stand, ReferenceMode::Idle, nullptr, obs_.at(input_name_).data());
      static_cast<void>(session_->run(obs_));
    }
    core_.reset();
  }

  const JointContract & joints() const override {return contract_.joints;}
  size_t reference_values() const override {return reference_values_for_model("morph");}
  std::string description() const override {return description_;}
  // The guard keeps the live policy in the loop through a mode blend.
  ModeTransition mode_transition() const override {return ModeTransition::InitialOffset;}

  void reset() override {core_.reset();}

  void step(
    const RobotState & robot, ReferenceMode mode, const float * reference, double ramp,
    JointArray & target) override
  {
    if (mode == ReferenceMode::Latent) {
      throw std::runtime_error("MorphMimic has no exposed latent (LATENT needs a SONIC model)");
    }
    core_.build_input(robot, mode, reference, obs_.at(input_name_).data());
    const auto raw = session_->run(obs_);
    if (raw.size() != kMorphActions) {
      throw std::runtime_error("MorphMimic policy returned a wrong action size");
    }
    core_.decode(raw.data(), ramp, target.data());
  }

private:
  MorphContract contract_;
  MorphCore core_;
  std::string description_;
  std::unique_ptr<OnnxInference> session_;
  std::string input_name_;
  std::unordered_map<std::string, std::vector<float>> obs_;
};

/**
 * Cyclo-BFM human policy, the export split in two: human encoder (observations ->
 * z[32]) and decoder (z, proprio history -> 23 normalized actions).
 *   IDLE: the skeleton's stand pose as the window. POSE: the operator's window
 *   (relay bfm_reference), aged by its arrival; heading aligned per epoch.
 */
class BfmModel : public WbcTeleopModel
{
public:
  explicit BfmModel(const WbcTeleopBehavior & behavior)
  : contract_(load_bfm_contract(behavior.model_dir)), core_(contract_)
  {
    description_ = "cyclo-bfm (" + behavior.model_dir.string() + ")";
    encoder_ = std::make_unique<OnnxInference>(contract_.encoder_path.string());
    decoder_ = std::make_unique<OnnxInference>(contract_.decoder_path.string());
    encoder_input_ = single_input(*encoder_, kBfmInput, contract_.encoder_path.string());
    if (encoder_->get_output_size() != static_cast<int64_t>(kBfmLatent)) {
      throw std::runtime_error(contract_.encoder_path.string() + ": expected a 32-value latent");
    }
    const auto & names = decoder_->get_input_names();
    const auto & sizes = decoder_->get_input_sizes();
    for (size_t i = 0; i < names.size(); ++i) {
      if (sizes[i] == static_cast<int64_t>(kBfmLatent)) {
        latent_input_ = names[i];
      } else if (sizes[i] == static_cast<int64_t>(kBfmHistory)) {
        history_input_ = names[i];
      }
    }
    if (names.size() != 2 || latent_input_.empty() || history_input_.empty() ||
      decoder_->get_output_size() != static_cast<int64_t>(kTeleopJoints))
    {
      throw std::runtime_error(contract_.decoder_path.string() +
              ": expected inputs z[32] and proprio_history[10, 75], 23 actions");
    }
    encoder_obs_[encoder_input_].resize(kBfmInput);
    decoder_obs_[latent_input_].resize(kBfmLatent);
    decoder_obs_[history_input_].resize(kBfmHistory);
    // Warm-up on the nominal stand, off the RT thread.
    RobotState stand;
    for (size_t i = 0; i < kTeleopJoints; ++i) {
      stand.q[i] = static_cast<float>(contract_.nominal[i]);
    }
    JointArray target{};
    for (int i = 0; i < 3; ++i) {
      step(stand, ReferenceMode::Idle, nullptr, 1.0, target);
    }
    core_.reset();
  }

  const JointContract & joints() const override {return contract_.joints;}
  size_t reference_values() const override {return reference_values_for_model("bfm");}
  std::string description() const override {return description_;}
  ModeTransition mode_transition() const override {return ModeTransition::InitialOffset;}

  void reset() override
  {
    core_.reset();
    last_mode_ = ReferenceMode::None;
  }
  void set_reference_age(double seconds) override
  {
    // One 20 ms frame per 20 ms of age (rounded), at most nine: the window ends at the
    // newest capture the relay saw, so a late reference is shifted onto its last frame.
    held_ = seconds > 0.0 ? static_cast<size_t>(std::floor((seconds * 1000.0 + 10.0) / 20.0)) : 0U;
  }

  void step(
    const RobotState & robot, ReferenceMode mode, const float * reference, double ramp,
    JointArray & target) override
  {
    if (mode == ReferenceMode::Latent) {
      throw std::runtime_error(
            "Cyclo-BFM takes no external latent yet (LATENT needs a SONIC model)");
    }
    if (mode != last_mode_) {
      core_.new_epoch();
      last_mode_ = mode;
    }
    const bool pose = mode == ReferenceMode::Pose;
    core_.build_input(robot, pose ? reference : nullptr, pose ? held_ : 0U,
      encoder_obs_.at(encoder_input_).data());
    const auto z = encoder_->run(encoder_obs_);
    if (z.size() != kBfmLatent) {
      throw std::runtime_error("Cyclo-BFM encoder returned a wrong latent size");
    }
    std::copy(z.begin(), z.end(), decoder_obs_.at(latent_input_).begin());
    std::copy(core_.history(), core_.history() + kBfmHistory,
      decoder_obs_.at(history_input_).begin());
    const auto raw = decoder_->run(decoder_obs_);
    if (raw.size() != kTeleopJoints) {
      throw std::runtime_error("Cyclo-BFM decoder returned a wrong action size");
    }
    core_.decode(raw.data(), ramp, target.data());
  }

private:
  BfmContract contract_;
  BfmCore core_;
  std::string description_;
  std::unique_ptr<OnnxInference> encoder_, decoder_;
  std::string encoder_input_, latent_input_, history_input_;
  std::unordered_map<std::string, std::vector<float>> encoder_obs_, decoder_obs_;
  ReferenceMode last_mode_{ReferenceMode::None};
  size_t held_{0};
};

}  // namespace

const char * reference_mode_name(ReferenceMode mode)
{
  switch (mode) {
    case ReferenceMode::None: return "NONE";
    case ReferenceMode::Idle: return "IDLE";
    case ReferenceMode::Pose: return "POSE";
    case ReferenceMode::Latent: return "LATENT";
  }
  return "UNKNOWN";
}

size_t reference_values_for_model(const std::string & model)
{
  if (model == "sonic") {
    return kSmplJointValues + kSmplRootValues + kSmplWristValues;  // smpl_reference
  }
  if (model == "morph") {
    return kMorphWindow;  // human_reference
  }
  if (model == "bfm") {
    return kBfmWindow;  // bfm_reference
  }
  throw std::runtime_error("unsupported wbc_teleop model '" + model + "' (sonic, morph, bfm)");
}

std::unique_ptr<WbcTeleopModel> make_wbc_teleop_model(const WbcTeleopBehavior & behavior)
{
  if (behavior.model == "sonic") {
    return std::make_unique<SonicModel>(behavior);
  }
  if (behavior.model == "morph") {
    return std::make_unique<MorphModel>(behavior);
  }
  if (behavior.model == "bfm") {
    return std::make_unique<BfmModel>(behavior);
  }
  throw std::runtime_error("state_behaviors." + behavior.name + ": unsupported model '" +
          behavior.model + "'");
}

}  // namespace ai_sapiens_sim2real::wbc_teleop
