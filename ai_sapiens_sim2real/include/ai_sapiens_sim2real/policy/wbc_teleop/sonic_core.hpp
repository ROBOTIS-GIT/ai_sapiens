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

#ifndef AI_SAPIENS_SIM2REAL__POLICY__WBC_TELEOP__SONIC_CORE_HPP_
#define AI_SAPIENS_SIM2REAL__POLICY__WBC_TELEOP__SONIC_CORE_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

#include "ai_sapiens_sim2real/policy/wbc_teleop/wbc_teleop_model.hpp"

namespace ai_sapiens_sim2real::wbc_teleop
{

// Fixed shapes of the GEAR-SONIC encoder/decoder family.
constexpr size_t kSonicJoints = kTeleopJoints;
constexpr size_t kSonicHistoryFrames = 10;
// One history frame: gyro 3, joint pos 23, joint vel 23, action 23, gravity 3.
constexpr size_t kSonicFrame = 75;
constexpr size_t kSonicProprioception = 750;  // term-major, 10 frames per term
constexpr size_t kSonicEncoderInput = 1591;
constexpr size_t kSonicToken = 64;
constexpr size_t kSonicDecoderInput = kSonicToken + kSonicProprioception;
constexpr size_t kSmplJointValues = 720;      // 10 frames x 24 joints x 3
constexpr size_t kSmplRootValues = 40;        // 10 frames x wxyz
constexpr size_t kSmplWristValues = 20;       // 10 frames x 2

static_assert(kSmplJointValues + kSmplRootValues + kSmplWristValues <= kMaxReferenceValues);
static_assert(kSonicToken == kLatentValues);

/**
 * @brief A SONIC export's deployment contract (its training_contract.json).
 *
 * The same file the GR00T WBC server validates at start-up: joint order and
 * nominal pose, actuator gains, action scale and limits, Isaac/K1 index maps,
 * encoder selectors and the model files of exactly one checkpoint.
 */
struct SonicContract
{
  std::vector<std::string> joint_names;  // K1 hardware order
  JointArray nominal{}, action_scale{}, kp{}, kd{}, effort_limit{};
  JointArray position_lower{}, position_upper{};
  IndexArray isaac_to_k1{}, k1_to_isaac{};
  int smpl_selector{2};
  float action_clip{20.0f};
  int checkpoint_step{0};
  // Latent space identity: <source_checkpoint_sha256 first 16 hex>@<checkpoint_step>.
  std::string checkpoint_id;
  std::filesystem::path encoder_path, decoder_path;
};

// Reads and validates <model_dir>/training_contract.json; throws on any mismatch.
SonicContract load_sonic_contract(const std::filesystem::path & model_dir);

/**
 * @brief 10-frame proprioception history (repeat-first-observation start).
 *
 * Port of the GR00T K1 native core (k1_history_*): frames hold base angular
 * velocity, joint position relative to nominal, joint velocity, the last
 * applied action and the gravity direction, in Isaac order, and are emitted
 * term-major. Fixed storage: no allocation after construction.
 */
class SonicHistory
{
public:
  explicit SonicHistory(const SonicContract & contract);

  void reset();
  // q, v: K1 order. gyro: body frame. Writes kSonicProprioception floats.
  void append(
    const float * q, const float * v, const float * gyro, const Quat & orientation,
    float * output);
  // The action the robot was commanded with (Isaac order); zero while disabled.
  void set_last_action(const float * action, bool enabled);

private:
  JointArray nominal_{};
  IndexArray map_{};
  JointArray last_{};
  std::array<std::array<float, kSonicFrame>, kSonicHistoryFrames> frames_{};
  size_t cursor_{0};
  bool initialized_{false};
};

// Encoder input of the SMPL branch: reference window rotated into the robot frame.
void build_smpl_encoder_input(
  const float * joints, const float * roots, const float * wrists, const Quat & orientation,
  int selector, float * output);

// Encoder input of the robot branch on a robot motion window: joint positions and
// velocities (10 frames x 23, K1 order) and root quaternions (10 x wxyz).
void build_robot_encoder_input(
  const SonicContract & contract, const float * joints, const float * velocities,
  const float * roots, const Quat & orientation, float * output);

// Encoder input of the robot branch holding the nominal stand at the current heading (IDLE).
void build_idle_encoder_input(
  const SonicContract & contract, const Quat & orientation, float * output);

/**
 * @brief Yaw offset between the operator and the robot, fixed per POSE epoch.
 *
 * Port of k1_smpl_align_encoder: on the first POSE step the operator's root
 * heading is turned onto the robot's; later steps reuse that offset, so the
 * operator turning in place turns the robot.
 */
class SonicHeadingAlignment
{
public:
  void reset() {has_offset_ = false;}
  // Turns the window's roots (10 x wxyz) by the epoch's offset.
  void align_roots(const float * roots, const Quat & robot, float * aligned_roots);
  // Writes the aligned roots and the SMPL encoder input.
  void align(
    const float * joints, const float * roots, const float * wrists, const Quat & orientation,
    int selector, float * aligned_roots, float * output);

private:
  Quat offset_{1.0, 0.0, 0.0, 0.0};
  bool has_offset_{false};
};

// Clip and ramp the raw action (Isaac order) and map it to K1 joint targets.
void decode_sonic_action(
  const SonicContract & contract, const float * raw, double ramp, float * action,
  float * target);

}  // namespace ai_sapiens_sim2real::wbc_teleop

#endif  // AI_SAPIENS_SIM2REAL__POLICY__WBC_TELEOP__SONIC_CORE_HPP_
