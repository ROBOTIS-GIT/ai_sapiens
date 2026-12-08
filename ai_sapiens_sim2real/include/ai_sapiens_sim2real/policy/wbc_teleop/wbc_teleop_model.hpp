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

#ifndef AI_SAPIENS_SIM2REAL__POLICY__WBC_TELEOP__WBC_TELEOP_MODEL_HPP_
#define AI_SAPIENS_SIM2REAL__POLICY__WBC_TELEOP__WBC_TELEOP_MODEL_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace ai_sapiens_sim2real
{
struct InferenceOptions;
struct WbcTeleopBehavior;
}

namespace ai_sapiens_sim2real::wbc_teleop
{

constexpr size_t kTeleopJoints = 23;  // K1 hardware order
// A device relay reference: 9 metadata values, then the model's window.
constexpr size_t kReferenceHeader = 9;
constexpr size_t kMaxReferenceValues = 1680;  // largest window (MorphMimic)
// External motion tokens (GR00T SONIC latent, ai_sapiens_interfaces/WbcLatentCommand).
constexpr size_t kLatentValues = 64;
constexpr size_t kMaxLatentFrames = 64;  // one chunk (the upstream VLA horizon is 40)
// A generated robot motion's window (MOTION): the current frame and nine more, 0.1 s
// apart: root quaternions (w, x, y, z), joint positions, joint velocities (K1 order).
constexpr size_t kMotionWindowFrames = 10;
constexpr size_t kMotionFrameStride = 5;  // 0.1 s of 50 Hz frames
constexpr size_t kMotionWindowValues = kMotionWindowFrames * (4 + 2 * kTeleopJoints);

using JointArray = std::array<float, kTeleopJoints>;
using IndexArray = std::array<int32_t, kTeleopJoints>;
using Quat = std::array<double, 4>;  // w, x, y, z

// IDLE: the robot holds the model's neutral stand. POSE: the operator drives it.
// LATENT: an external motion token (a VLA) drives the decoder directly.
// MOTION: a generated robot motion (Motion Mamba) drives the robot encoder.
enum class ReferenceMode {None, Idle, Pose, Latent, Motion};

const char * reference_mode_name(ReferenceMode mode);

// Stable 64-bit key of a checkpoint identity (FNV-1a), so the RT thread compares
// numbers instead of strings.
inline uint64_t checkpoint_key(const std::string & checkpoint)
{
  uint64_t hash = 14695981039346656037ULL;
  for (const char c : checkpoint) {
    hash = (hash ^ static_cast<unsigned char>(c)) * 1099511628211ULL;
  }
  return hash;
}

// How an IDLE <-> POSE switch reaches the new target, as the model's WBC does it.
enum class ModeTransition
{
  Crossfade,      // frozen previous target -> live target (GR00T k1_wbc_server)
  InitialOffset,  // live target + the switch-time difference, decaying (MorphMimic guard)
};

// The measured robot, in the model's joint order (K1 hardware order).
struct RobotState
{
  JointArray q{}, v{};
  std::array<float, 3> gyro{};  // body frame
  Quat orientation{1.0, 0.0, 0.0, 0.0};
};

// The joints a model drives and the limits its targets are checked against.
struct JointContract
{
  std::vector<std::string> joint_names;  // K1 hardware order
  JointArray kp{}, kd{}, effort_limit{}, position_lower{}, position_upper{};
};

/**
 * @brief The model-specific half of a wbc_teleop state.
 *
 * WbcTeleopRuntime owns everything common to the teleoperation policies (the
 * operator session, IDLE/POSE selection, crossfade, slew, joint range, effort
 * and tilt checks); a model turns the robot state and the operator's reference
 * into joint targets, one synchronous 50 Hz step at a time.
 */
class WbcTeleopModel
{
public:
  virtual ~WbcTeleopModel() = default;

  virtual const JointContract & joints() const = 0;
  // Reference window values after the metadata (reference_values_for_model).
  virtual size_t reference_values() const = 0;
  virtual std::string description() const = 0;
  virtual ModeTransition mode_transition() const {return ModeTransition::Crossfade;}
  // The model's latent space: the token (kLatentValues) its decoder ran on in the
  // last step, and the checkpoint identity that gives the token its meaning.
  // Models without an exposed latent (MorphMimic: one packed graph) return
  // nullptr and an empty string; they cannot run in LATENT.
  virtual const float * latent() const {return nullptr;}
  // Values per token (SONIC 64, MorphMimic 32) and whether the last step made one.
  virtual size_t latent_size() const {return kLatentValues;}
  virtual bool latent_valid() const {return true;}
  virtual std::string checkpoint() const {return {};}

  // Called on state entry: histories restart from the next observation.
  virtual void reset() = 0;
  // Age of the POSE reference about to be stepped (seconds since it arrived), for
  // models that age their window (Cyclo-BFM); called before each step.
  virtual void set_reference_age(double /*seconds*/) {}
  // Realtime-safe hint that step() follows within one control period, so a GPU
  // backend can wake the device ahead of it.
  virtual void prepare() {}
  // One policy step. reference: the newest POSE window in POSE, the token
  // (kLatentValues) in LATENT, the motion window (kMotionWindowValues) in MOTION,
  // unread in IDLE.
  // ramp: action gain in [0, 1]. Throws std::exception on invalid input.
  virtual void step(
    const RobotState & robot, ReferenceMode mode, const float * reference, double ramp,
    JointArray & target) = 0;
};

// Window size the relay sends for a model family; throws on an unknown model.
size_t reference_values_for_model(const std::string & model);

// Loads the behavior's model (contract checks, ONNX sessions, warm-up).
std::unique_ptr<WbcTeleopModel> make_wbc_teleop_model(
  const WbcTeleopBehavior & behavior, const InferenceOptions & inference);

}  // namespace ai_sapiens_sim2real::wbc_teleop

#endif  // AI_SAPIENS_SIM2REAL__POLICY__WBC_TELEOP__WBC_TELEOP_MODEL_HPP_
