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
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include "ai_sapiens_sim2real/config/wbc_teleop_behavior.hpp"
#include "ai_sapiens_sim2real/policy/onnx_inference.hpp"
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
 * GEAR-SONIC encoder/decoder.
 *   IDLE: robot-branch idle encoder. POSE: SMPL encoder on the reference, heading fixed
 *   per POSE epoch. MOTION: robot encoder on a generated robot motion, heading fixed
 *   per MOTION epoch. Decoder on the token and the 750-value history.
 */
// model_step_56000_encoder.onnx of the pruned_v1 export (SHA-256).
constexpr char kMatMulMaskEncoder[] =
  "0253d60ad13e9e19fe8ce47ab9256cdb1bf1b1e2011231b6568ef3a8bbbaf971";

class SonicModel : public WbcTeleopModel
{
public:
  SonicModel(const WbcTeleopBehavior & behavior, const InferenceOptions & inference)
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

    // TensorRT 11.4.1 builds an engine for the first pruned encoder and then crashes the
    // process in createExecutionContext (K1 Orin, 2026-12-09; its 1590x1590 wrist-mask
    // MatMul). No fallback can catch a SIGSEGV, so that file stays on CPU. The export with
    // the mask as a Mul (same outputs) follows the options, as the decoder does.
    InferenceOptions encoder_options = inference;
    if (inference.device != "cpu" && file_sha256(contract_.encoder_path) == kMatMulMaskEncoder) {
      std::cerr << "[SonicModel] " << contract_.encoder_path.filename().string()
                << " is the MatMul-mask export, which crashes TensorRT; encoder on CPU"
                << std::endl;
      encoder_options.device = "cpu";
    }
    encoder_ = std::make_unique<OnnxInference>(
      contract_.encoder_path.string(), encoder_options);
    decoder_ = std::make_unique<OnnxInference>(contract_.decoder_path.string(), inference);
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
  // The wake-up is shared, but a session that fell back to CPU does not ask for it.
  void prepare() override
  {
    encoder_->prepare();
    decoder_->prepare();
  }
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
      } else if (mode == ReferenceMode::Motion) {
        if (last_mode_ != ReferenceMode::Motion) {
          heading_.reset();  // a new motion starts at the robot's heading
        }
        const float * joints = reference + kSmplRootValues;
        heading_.align_roots(reference, robot.orientation, aligned_roots_.data());
        build_robot_encoder_input(
          contract_, joints, joints + kSonicHistoryFrames * kSonicJoints, aligned_roots_.data(),
          robot.orientation, encoder_input.data());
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
 * MorphMimic packed policy (3821 -> 29).
 *   IDLE: Motion branch on the nominal stand. POSE: Human branch on the
 *   operator window turned onto the robot, heading and origin fixed per epoch;
 *   split at its latent (human_encoder.onnx, k1_decoder.onnx) when both are installed.
 */
class MorphModel : public WbcTeleopModel
{
public:
  MorphModel(const WbcTeleopBehavior & behavior, const InferenceOptions & inference)
  : contract_(load_morph_contract(behavior.model_dir)), core_(contract_)
  {
    description_ = "morph epoch " + std::to_string(contract_.epoch) + " (" +
      behavior.model_dir.string() + ")";
    session_ = std::make_unique<OnnxInference>(contract_.model_path.string(), inference);
    input_name_ = single_input(*session_, kMorphPackedInput, contract_.model_path.string());
    if (session_->get_output_size() != static_cast<int64_t>(kMorphActions)) {
      throw std::runtime_error(contract_.model_path.string() + ": expected 29 actions");
    }
    obs_[input_name_].resize(kMorphPackedInput);
    load_split(behavior.model_dir, inference);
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
  void prepare() override
  {
    session_->prepare();
    if (encoder_) {
      encoder_->prepare();
    }
  }
  std::string description() const override {return description_;}
  // The guard keeps the live policy in the loop through a mode blend.
  ModeTransition mode_transition() const override {return ModeTransition::InitialOffset;}

  void reset() override {core_.reset();}

  void set_reference_age(double seconds) override
  {
    // As Cyclo-BFM: the window ends at the newest frame, so a late one is shifted onto it.
    held_ = morph_late_frames(seconds);
  }

  void step(
    const RobotState & robot, ReferenceMode mode, const float * reference, double ramp,
    JointArray & target) override
  {
    if (mode == ReferenceMode::Latent || mode == ReferenceMode::Motion) {
      throw std::runtime_error("MorphMimic has no exposed latent (LATENT needs a SONIC model)");
    }
    if (mode == ReferenceMode::Pose && reference != nullptr && held_ > 0) {
      shift_morph_window(reference, held_, aged_.data());
      reference = aged_.data();
    }
    core_.build_input(robot, mode, reference, obs_.at(input_name_).data());
    std::vector<float> raw;
    latent_valid_ = false;
    if (mode == ReferenceMode::Pose && encoder_) {
      raw = run_split(*encoder_, *decoder_, obs_.at(input_name_).data());
    } else {
      raw = session_->run(obs_);
    }
    if (raw.size() != kMorphActions) {
      throw std::runtime_error("MorphMimic policy returned a wrong action size");
    }
    core_.decode(raw.data(), ramp, target.data());
  }

  const float * latent() const override {return encoder_ ? token_.data() : nullptr;}
  size_t latent_size() const override {return kMorphLatent;}
  bool latent_valid() const override {return latent_valid_;}
  std::string checkpoint() const override {return checkpoint_;}

private:
  static constexpr size_t kMorphLatent = 32;

  // The Human branch split at its tanh (human_encoder.onnx: packed -> tanh_1[32];
  // k1_decoder.onnx: tanh_1, obs_history[930] -> action_human[29]), next to the frozen
  // release. POSE runs it (about 40 % less than the packed graph, which also runs the
  // Motion branch) and exposes the token; IDLE keeps the packed graph. Checked against
  // the packed graph at load.
  void load_split(const std::filesystem::path & dir, const InferenceOptions & inference)
  {
    const auto enc = dir / "human_encoder.onnx", dec = dir / "k1_decoder.onnx";
    if (!std::filesystem::exists(enc) || !std::filesystem::exists(dec)) {
      return;
    }
    encoder_ = std::make_unique<OnnxInference>(enc.string(), inference);
    decoder_ = std::make_unique<OnnxInference>(dec.string(), inference);
    enc_input_ = single_input(*encoder_, kMorphPackedInput, enc.string());
    const auto names = decoder_->get_input_names();
    const auto sizes = decoder_->get_input_sizes();
    for (size_t i = 0; i < names.size(); ++i) {
      if (sizes[i] == static_cast<int64_t>(kMorphLatent)) {
        latent_input_ = names[i];
      } else if (sizes[i] == static_cast<int64_t>(kMorphHistory)) {
        history_input_ = names[i];
      }
    }
    if (latent_input_.empty() || history_input_.empty() ||
      encoder_->get_output_size() != static_cast<int64_t>(kMorphLatent) ||
      decoder_->get_output_size() != static_cast<int64_t>(kMorphActions))
    {
      throw std::runtime_error(dir.string() + ": split graphs must be packed -> 32 and "
              "(32, 930) -> 29");
    }
    enc_obs_[enc_input_].resize(kMorphPackedInput);
    dec_obs_[latent_input_].resize(kMorphLatent);
    dec_obs_[history_input_].resize(kMorphHistory);
    checkpoint_ = contract_.model_sha256.substr(0, 16) + "@epoch" +
      std::to_string(contract_.epoch);
    // Parity with the frozen packed graph on a POSE step of the stand.
    RobotState stand;
    for (size_t i = 0; i < kTeleopJoints; ++i) {
      stand.q[i] = static_cast<float>(contract_.nominal[i]);
    }
    std::vector<float> window(kMorphWindow);
    for (size_t f = 0; f < kMorphHistoryFrames; ++f) {
      std::transform(contract_.stand.begin(), contract_.stand.end(),
        window.begin() + f * kMorphHumanFrame, [](double v) {return static_cast<float>(v);});
    }
    core_.reset();
    core_.build_input(stand, ReferenceMode::Pose, window.data(), obs_.at(input_name_).data());
    // A check of the files, so on CPU: TensorRT builds each graph on its own and rounds
    // differently by more than the tolerance. What the active device adds is reported.
    InferenceOptions cpu = inference;
    cpu.device = "cpu";
    OnnxInference cpu_packed(contract_.model_path.string(), cpu);
    OnnxInference cpu_encoder(enc.string(), cpu), cpu_decoder(dec.string(), cpu);
    const float * input = obs_.at(input_name_).data();
    const auto packed = cpu_packed.run(obs_);
    const auto split = run_split(cpu_encoder, cpu_decoder, input);
    const auto live = run_split(*encoder_, *decoder_, input);
    float device_error = 0.0f;
    for (size_t j = 0; j < kMorphActions; ++j) {
      if (!(std::abs(packed[j] - split[j]) <= 1e-4f)) {
        throw std::runtime_error(dir.string() + ": split graphs differ from human_packed.onnx");
      }
      device_error = std::max(device_error, std::abs(packed[j] - live[j]));
    }
    std::cout << "[MorphModel] split on the active device differs from the CPU packed graph "
              << "by at most " << device_error << " (raw action)" << std::endl;
    if (!(device_error <= 0.1f)) {
      throw std::runtime_error(dir.string() +
              ": the split on the active inference device does not reproduce human_packed.onnx");
    }
    core_.reset();
    latent_valid_ = false;
  }

  std::vector<float> run_split(
    OnnxInference & encoder, OnnxInference & decoder,
    const float * packed)
  {
    std::copy_n(packed, kMorphPackedInput, enc_obs_.at(enc_input_).begin());
    const auto z = encoder.run(enc_obs_);
    if (z.size() != kMorphLatent) {
      throw std::runtime_error("MorphMimic encoder returned a wrong latent size");
    }
    std::copy(z.begin(), z.end(), token_.begin());
    std::copy(z.begin(), z.end(), dec_obs_.at(latent_input_).begin());
    std::copy_n(packed, kMorphHistory, dec_obs_.at(history_input_).begin());
    latent_valid_ = true;
    return decoder.run(dec_obs_);
  }

  std::unique_ptr<OnnxInference> encoder_, decoder_;
  std::string enc_input_, latent_input_, history_input_, checkpoint_;
  std::unordered_map<std::string, std::vector<float>> enc_obs_, dec_obs_;
  std::array<float, wbc_teleop::kLatentValues> token_{};
  bool latent_valid_{false};
  size_t held_{0};
  std::array<float, kMorphWindow> aged_{};
  MorphContract contract_;
  MorphCore core_;
  std::string description_;
  std::unique_ptr<OnnxInference> session_;
  std::string input_name_;
  std::unordered_map<std::string, std::vector<float>> obs_;
};

}  // namespace

const char * reference_mode_name(ReferenceMode mode)
{
  switch (mode) {
    case ReferenceMode::None: return "NONE";
    case ReferenceMode::Idle: return "IDLE";
    case ReferenceMode::Pose: return "POSE";
    case ReferenceMode::Latent: return "LATENT";
    case ReferenceMode::Motion: return "MOTION";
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
  throw std::runtime_error("unsupported wbc_teleop model '" + model + "' (sonic, morph)");
}

std::unique_ptr<WbcTeleopModel> make_wbc_teleop_model(
  const WbcTeleopBehavior & behavior, const InferenceOptions & inference)
{
  if (behavior.model == "sonic") {
    return std::make_unique<SonicModel>(behavior, inference);
  }
  if (behavior.model == "morph") {
    return std::make_unique<MorphModel>(behavior, inference);
  }
  throw std::runtime_error("state_behaviors." + behavior.name + ": unsupported model '" +
          behavior.model + "'");
}

}  // namespace ai_sapiens_sim2real::wbc_teleop
