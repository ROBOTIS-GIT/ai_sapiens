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

// Author: Kiwoong Park

#ifndef AI_SAPIENS_SIM2REAL__POLICY__POLICY_ENTRY_VALIDATOR_HPP_
#define AI_SAPIENS_SIM2REAL__POLICY__POLICY_ENTRY_VALIDATOR_HPP_

#include <Eigen/Geometry>

#include <cmath>
#include <limits>
#include <string>
#include <unordered_map>
#include <utility>
#include "ai_sapiens_sim2real/config/root_sections/state_behaviors_config.hpp"
#include "ai_sapiens_sim2real/policy/teleop_source_input.hpp"
#include "ai_sapiens_sim2real/policy/mimic/mimic_entry_guard.hpp"

namespace ai_sapiens_sim2real
{
class RootConfig;

enum class EntryRejection
{
  None,
  TransitionNotAllowed,
  MissingReference,
  ImuUnusable,
  InvalidOrientation,
  TiltMismatch,
  TeleopSourceStale,
  TeleopSourceNotTracking,
  TeleopSourceNotCalibrated,
  TeleopSourceNotIdle,
  TeleopSourceNotPose,
  TeleopModelUnavailable,
  TeleopRobotMoving
};

// The robot's motion when a state is requested (ModeController).
struct EntryMotion
{
  float fastest_joint_speed{0.0f};  // rad/s
  float angular_speed{0.0f};        // base, rad/s
  float command{0.0f};              // largest normalized operator velocity command
};

// wbc_teleop entry limits (WbcTeleopBehavior entry_max_*).
struct EntryMotionLimits
{
  float joint_speed{0.0f};
  float angular_speed{0.0f};
  float command{0.0f};
};

struct PolicyEntryResult
{
  EntryRejection reason{EntryRejection::None};
  float tilt_error_deg{std::numeric_limits<float>::quiet_NaN()};
  float tilt_limit_deg{kMimicEntryTiltLimitDeg};
  EntryMotion motion{};
  EntryMotionLimits motion_limits{};
  bool allowed() const {return reason == EntryRejection::None;}
};

inline const char * entry_rejection_name(EntryRejection reason)
{
  switch (reason) {
    case EntryRejection::None: return "none";
    case EntryRejection::TransitionNotAllowed: return "transition_not_allowed";
    case EntryRejection::MissingReference: return "missing_reference";
    case EntryRejection::ImuUnusable: return "imu_unusable";
    case EntryRejection::InvalidOrientation: return "invalid_orientation";
    case EntryRejection::TiltMismatch: return "tilt_mismatch";
    case EntryRejection::TeleopSourceStale: return "teleop_source_stale";
    case EntryRejection::TeleopSourceNotTracking: return "teleop_source_not_tracking";
    case EntryRejection::TeleopSourceNotCalibrated: return "teleop_source_not_calibrated";
    case EntryRejection::TeleopSourceNotIdle: return "teleop_source_not_idle";
    case EntryRejection::TeleopSourceNotPose: return "teleop_source_not_pose";
    case EntryRejection::TeleopModelUnavailable: return "teleop_model_unavailable";
    case EntryRejection::TeleopRobotMoving: return "teleop_robot_moving";
  }
  return "unknown";
}

// Owns immutable entry metadata, not playback. Evaluation does no I/O/logging.
class PolicyEntryValidator
{
public:
  using References = std::unordered_map<std::string, Eigen::Quaternionf>;
  // Operator device gating each teleoperated behavior, by behavior name.
  using TeleopGates = std::unordered_map<std::string, const TeleopSourceInput *>;
  using MotionLimits = std::unordered_map<std::string, EntryMotionLimits>;
  explicit PolicyEntryValidator(References references, MotionLimits motion_limits = {})
  : references_(std::move(references)), motion_limits_(std::move(motion_limits)) {}
  static PolicyEntryValidator from_config(const RootConfig & config);
  PolicyEntryResult evaluate(
    const StateBehavior & behavior, const Eigen::Quaternionf & orientation,
    bool is_imu_usable, const TeleopGates & teleop_gates = {},
    const EntryMotion & motion = {}) const
  {
    if (behavior.kind == BehaviorKind::Policy && !is_imu_usable) {
      return {EntryRejection::ImuUnusable};
    }

    // The operator's device is checked first: its rejection names what the
    // operator has to do (put on / calibrate the headset, stand in IDLE).
    if (const auto gate = teleop_gates.find(behavior.policy_name);
      gate != teleop_gates.end() && gate->second != nullptr)
    {
      if (const auto rejection = evaluate_teleop_source(*gate->second, behavior.wbc_teleop);
        rejection != EntryRejection::None)
      {
        return {rejection};
      }
    }

    // A teleoperation policy starts from the measured posture (entry transition,
    // action ramp); there is no reference motion whose tilt must match. Only
    // loaded policies are gated, so a missing gate means a missing model.
    if (behavior.wbc_teleop || behavior.operator_gated) {
      if (teleop_gates.count(behavior.policy_name) == 0U) {
        return {EntryRejection::TeleopModelUnavailable};
      }
      // A teleoperation policy starts from a standing robot: entered mid-stride, the
      // stand cannot absorb the momentum (GEAR-SONIC fell from a full-speed walk).
      PolicyEntryResult result;
      result.motion = motion;
      if (const auto limits = motion_limits_.find(behavior.policy_name);
        limits != motion_limits_.end())
      {
        result.motion_limits = limits->second;
        if (motion.fastest_joint_speed > limits->second.joint_speed ||
          motion.angular_speed > limits->second.angular_speed ||
          motion.command > limits->second.command)
        {
          result.reason = EntryRejection::TeleopRobotMoving;
        }
      }
      return result;
    }

    if (!behavior.mimic) {
      return {};
    }

    const auto reference = references_.find(behavior.policy_name);
    if (reference == references_.end()) {
      return {EntryRejection::MissingReference};
    }

    const auto check = check_mimic_entry_tilt(reference->second, orientation);
    if (!std::isfinite(check.tilt_error_deg)) {
      return {EntryRejection::InvalidOrientation};
    }

    return {check.allowed ? EntryRejection::None : EntryRejection::TiltMismatch,
      check.tilt_error_deg};
  }

private:
  // A sim2real teleoperation policy may also resume in POSE (back from Velocity
  // with the operator still driving): it starts a new POSE epoch from the
  // robot's current heading, and the operator stands in the IDLE pose.
  static EntryRejection evaluate_teleop_source(const TeleopSourceInput & teleop, bool allow_pose)
  {
    if (!teleop.is_status_fresh) {
      return EntryRejection::TeleopSourceStale;
    }
    if (!teleop.is_tracking) {
      return EntryRejection::TeleopSourceNotTracking;
    }
    if (!teleop.is_calibrated) {
      return EntryRejection::TeleopSourceNotCalibrated;
    }
    if (teleop.pose_switch) {
      // The operator's POSE is the switch: until then the request waits (A+X).
      return teleop.mode == TeleopSourceMode::Pose ?
             EntryRejection::None : EntryRejection::TeleopSourceNotPose;
    }
    if (teleop.mode != TeleopSourceMode::Idle &&
      !(allow_pose && teleop.mode == TeleopSourceMode::Pose))
    {
      return EntryRejection::TeleopSourceNotIdle;
    }
    return EntryRejection::None;
  }

  References references_;
  MotionLimits motion_limits_;
};
}  // namespace ai_sapiens_sim2real
#endif  // AI_SAPIENS_SIM2REAL__POLICY__POLICY_ENTRY_VALIDATOR_HPP_
