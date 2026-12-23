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
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include "ai_sapiens_sim2real/config/root_sections/state_behaviors_config.hpp"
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
  TiltMismatch
};

struct PolicyEntryResult
{
  EntryRejection reason{EntryRejection::None};
  float tilt_error_deg{std::numeric_limits<float>::quiet_NaN()};
  float tilt_limit_deg{kMimicEntryTiltLimitDeg};
  // Both names borrow storage from the configured behavior.
  std::string_view policy_name{};  // Copied by ModeController only on successful entry.
  std::string_view closest_candidate{};  // Diagnostic only on tilt mismatch.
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
  }
  return "unknown";
}

// Owns immutable entry metadata, not playback. Evaluation does no I/O/logging.
class PolicyEntryValidator
{
public:
  using References = std::unordered_map<std::string, Eigen::Quaternionf>;
  explicit PolicyEntryValidator(References references)
  : references_(std::move(references)) {}
  static PolicyEntryValidator from_config(const RootConfig & config);
  PolicyEntryResult evaluate(
    const StateBehavior & behavior, const Eigen::Quaternionf & orientation,
    bool is_imu_usable) const
  {
    if (behavior.kind == BehaviorKind::Policy && !is_imu_usable) {
      return {EntryRejection::ImuUnusable};
    }

    if (behavior.selects_by_orientation()) {
      return select_closest_mimic(behavior.orientation_candidates, orientation);
    }
    if (behavior.is_concrete_mimic()) {
      return evaluate_mimic(behavior.policy_name, orientation);
    }
    return allow_entry(behavior.policy_name);
  }

private:
  static PolicyEntryResult allow_entry(
    std::string_view name, float tilt_error_deg = std::numeric_limits<float>::quiet_NaN())
  {
    return {EntryRejection::None, tilt_error_deg, kMimicEntryTiltLimitDeg, name};
  }

  PolicyEntryResult select_closest_mimic(
    const std::vector<std::string> & candidates, const Eigen::Quaternionf & orientation) const
  {
    // Keep YAML order on ties and report the closest error if no candidate matches.
    PolicyEntryResult best{EntryRejection::TiltMismatch, std::numeric_limits<float>::infinity()};
    for (const auto & name : candidates) {
      const auto result = evaluate_mimic(name, orientation);
      if (!result.allowed() && result.reason != EntryRejection::TiltMismatch) {
        return result;
      }
      if (result.tilt_error_deg < best.tilt_error_deg) {
        best = result;
      }
    }
    return best;
  }

  PolicyEntryResult evaluate_mimic(
    const std::string & name, const Eigen::Quaternionf & orientation) const
  {
    const auto reference = references_.find(name);
    if (reference == references_.end()) {
      return {EntryRejection::MissingReference};
    }

    const auto check = check_mimic_entry_tilt(reference->second, orientation);
    if (!std::isfinite(check.tilt_error_deg)) {
      return {EntryRejection::InvalidOrientation};
    }

    if (!check.allowed) {
      PolicyEntryResult rejected{EntryRejection::TiltMismatch, check.tilt_error_deg};
      rejected.closest_candidate = name;
      return rejected;
    }
    return allow_entry(name, check.tilt_error_deg);
  }

  References references_;
};
}  // namespace ai_sapiens_sim2real
#endif  // AI_SAPIENS_SIM2REAL__POLICY__POLICY_ENTRY_VALIDATOR_HPP_
