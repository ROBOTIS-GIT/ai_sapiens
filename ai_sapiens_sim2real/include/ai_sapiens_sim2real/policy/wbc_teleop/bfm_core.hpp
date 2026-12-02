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

#ifndef AI_SAPIENS_SIM2REAL__POLICY__WBC_TELEOP__BFM_CORE_HPP_
#define AI_SAPIENS_SIM2REAL__POLICY__WBC_TELEOP__BFM_CORE_HPP_

#include <array>
#include <filesystem>
#include <optional>

#include "ai_sapiens_sim2real/policy/wbc_teleop/wbc_teleop_model.hpp"

namespace ai_sapiens_sim2real::wbc_teleop
{

// Cyclo-BFM human policy (cyclo_bfm feature-cyclo-wbc, schema cyclo.wbc.smpl24.preview.v2).
constexpr size_t kBfmFrame = 75;            // q - default 23, qdot 23, gyro 3, gravity 3, action 23
constexpr size_t kBfmHistoryFrames = 10;
constexpr size_t kBfmHistory = 750;         // frame-major, oldest first
constexpr size_t kBfmHumanFrame = 168;      // 24 x (world XYZ, global WXYZ)
constexpr size_t kBfmWindow = 1680;         // 10 frames, 50 Hz, newest last
constexpr size_t kBfmTorsoOffset = kBfmHistory + kBfmWindow;
constexpr size_t kBfmInput = kBfmTorsoOffset + 4;  // 2434
constexpr size_t kBfmLatent = 32;
static_assert(kBfmWindow <= kMaxReferenceValues);

/**
 * @brief A Cyclo-BFM human-policy export.
 *
 * The folder holds sim2real.yaml (joint order, defaults, gains, limits, action scale),
 * human_skeleton.json (the uniform training skeleton and its stand pose), and the
 * packed graph split into human_encoder.onnx (observations[2434] -> z[32]) and
 * decoder.onnx (z, proprio_history[10, 75] -> actions[23]).
 */
struct BfmContract
{
  JointContract joints;
  std::array<double, kTeleopJoints> nominal{}, scale{};
  std::array<float, kBfmHumanFrame> stand{};  // IDLE: the skeleton's stand pose (WXYZ)
  size_t waist{0};                             // waist yaw joint in K1 order
  std::filesystem::path encoder_path, decoder_path;
};

BfmContract load_bfm_contract(const std::filesystem::path & model_dir);

/**
 * @brief Cyclo-BFM observation and action math.
 *
 * Port of the hc sim2real CycloHumanObservation (preview schema): ten 75-value robot
 * frames, the human window aged by the reference's age (one 20 ms frame per 20 ms,
 * at most 9), and the robot torso turned by the heading difference between the
 * window's first pelvis and the robot at the start of an epoch, then rotated by the
 * waist yaw. IDLE repeats the skeleton's stand pose. Fixed storage.
 */
class BfmCore
{
public:
  explicit BfmCore(const BfmContract & contract);

  void reset();
  // A new IDLE/POSE epoch: the heading alignment is taken again.
  void new_epoch() {alignment_.reset();}
  // Writes kBfmInput floats. window: kBfmWindow values (POSE), nullptr: the stand (IDLE).
  // held: frames the window is behind (reference age).
  void build_input(const RobotState & robot, const float * window, size_t held, float * input);
  const float * history() const {return history_.data();}
  // Ramps the normalized action, keeps it as the last action, writes K1 targets.
  void decode(const float * raw, double ramp, float * target);

private:
  const BfmContract & c_;
  std::array<float, kBfmHistory> history_{};
  std::array<float, kTeleopJoints> last_{};
  bool filled_{false};
  std::optional<double> alignment_;
};

}  // namespace ai_sapiens_sim2real::wbc_teleop

#endif  // AI_SAPIENS_SIM2REAL__POLICY__WBC_TELEOP__BFM_CORE_HPP_
