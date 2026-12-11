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

#ifndef AI_SAPIENS_SIM2REAL__POLICY__WBC_TELEOP__MORPH_CORE_HPP_
#define AI_SAPIENS_SIM2REAL__POLICY__WBC_TELEOP__MORPH_CORE_HPP_

#include <array>
#include <cstddef>
#include <filesystem>
#include <string>
#include <vector>

#include "ai_sapiens_sim2real/policy/wbc_teleop/wbc_teleop_model.hpp"

namespace ai_sapiens_sim2real::wbc_teleop
{

// Fixed shapes of the MorphMimic K1 packed policy (manifest.json packed_input).
constexpr size_t kMorphActions = 29;          // canonical action order
constexpr size_t kMorphHistoryFrames = 10;
constexpr size_t kMorphFrame = 93;            // joint pos 29, joint vel 29, gyro 3, gravity 3, action 29
constexpr size_t kMorphHistory = 930;         // frame-major
constexpr size_t kMorphHumanJoints = 24;
constexpr size_t kMorphHumanFrame = 168;      // 24 x (position, quaternion wxyz)
constexpr size_t kMorphWindow = 1680;         // 10 frames
constexpr size_t kMorphGoalHuman = 2160;      // 10 x 24 x (position, rot6)
constexpr size_t kMorphHeading = 60;          // 10 x rot6
constexpr size_t kMorphGoalMotion = 670;      // 10 x 67 (IDLE: nominal-stand Motion goal)
constexpr size_t kMorphHumanOffset = kMorphHistory;
constexpr size_t kMorphHeadingOffset = kMorphHumanOffset + kMorphGoalHuman;
constexpr size_t kMorphMotionOffset = kMorphHeadingOffset + kMorphHeading;
constexpr size_t kMorphUseHumanOffset = kMorphMotionOffset + kMorphGoalMotion;
constexpr size_t kMorphPackedInput = kMorphUseHumanOffset + 1;  // 3821
static_assert(kMorphWindow <= kMaxReferenceValues);

// Frames a window captured `seconds` ago is late by: one 20 ms frame per 20 ms
// of capture age (rounded), at most nine.
size_t morph_late_frames(double seconds);
// `window` moved `frames` towards its newest frame, which fills the end.
void shift_morph_window(const float * window, size_t frames, float * shifted);

/**
 * @brief A MorphMimic native release (deploy/native/prepare.py output).
 *
 * The folder the MorphMimic WBC deploys as is: manifest.json (packed input
 * layout and file checksums), k1.json (robot contract), model_constants.h
 * (the constants frozen with this checkpoint) and human_packed.onnx. Every
 * file the runtime uses must match its manifest checksum.
 */
struct MorphContract
{
  JointContract joints;
  std::array<double, kTeleopJoints> nominal{}, scale{};
  std::array<int, kMorphActions> perm{};      // canonical action -> K1 joint, -1: unused
  std::array<double, kMorphActions> sign{};
  std::array<double, kMorphHumanFrame> stand{};  // neutral human stand frame (IDLE window)
  std::array<double, kMorphActions> idle_q{};
  std::array<double, 3> idle_anchor_pos{};
  Quat idle_anchor_quat{1.0, 0.0, 0.0, 0.0};
  // Torso forward kinematics (anchor body relative to the IMU body).
  std::vector<int> parents;
  std::vector<double> rest;                    // 4 per body (wxyz)
  std::vector<std::array<double, 6>> fk_joints;  // body, joint index, axis xyz, reference
  int imu{0}, anchor{0};
  float action_clip{20.0f};
  int epoch{0};
  // manifest.json pico_chest_pitch_deg (radians here): PICO's chest frame sits this far behind
  // the training data's (SOMA's chest bone leans ahead of the trunk); 0 when absent.
  double chest_pitch{0.0};
  std::filesystem::path model_path;
  std::string model_sha256;  // human_packed.onnx, as manifest.json freezes it
};

// Reads and validates a MorphMimic release folder; throws on any mismatch.
MorphContract load_morph_contract(const std::filesystem::path & model_dir);
// Turns one window frame's chest (SMPL slot 9) forward by `radians` about the hip axis; the
// slots below it move as the relay's forward kinematics would have placed them.
void pitch_chest(double * frame, double radians);
// Lower-case hex SHA-256 of a file.
std::string file_sha256(const std::filesystem::path & path);

/**
 * @brief MorphMimic observation and action math.
 *
 * Port of the MorphMimic native engine (morph::Core and k1::PolicyEngine::step):
 * frame-major proprioception history, the operator window turned onto the
 * robot (heading and origin fixed per IDLE/POSE epoch), the torso-relative
 * human and heading goals, the nominal-stand Motion goal for IDLE, and the
 * canonical-29 action decode. Fixed storage: no allocation after construction.
 */
class MorphCore
{
public:
  explicit MorphCore(const MorphContract & contract);

  void reset();
  // Writes kMorphPackedInput floats. window: kMorphWindow values in POSE, unused in IDLE.
  void build_input(
    const RobotState & robot, ReferenceMode mode, const float * window, float * packed);
  // Clips and ramps the raw action, keeps it as the last action, writes K1 targets.
  void decode(const float * raw, double ramp, float * target);

private:
  Quat torso(const float * q, const Quat & root);

  const MorphContract & c_;
  std::array<float, kMorphHistory> history_{};
  std::array<float, kMorphActions> last_{}, action_{};
  std::array<double, kMorphWindow> window_{};
  std::vector<Quat> relative_;
  bool filled_{false};
  int mode_{-1};
  double turn_{0.0}, origin_x_{0.0}, origin_y_{0.0};
};

}  // namespace ai_sapiens_sim2real::wbc_teleop

#endif  // AI_SAPIENS_SIM2REAL__POLICY__WBC_TELEOP__MORPH_CORE_HPP_
