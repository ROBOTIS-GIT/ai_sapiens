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

#ifndef AI_SAPIENS_SIM2REAL__POLICY__TELEOP_SOURCE_INPUT_HPP_
#define AI_SAPIENS_SIM2REAL__POLICY__TELEOP_SOURCE_INPUT_HPP_

#include <cstdint>
#include <string>
#include <unordered_map>

namespace ai_sapiens_sim2real
{

// Session mode reported by an operator device relay (TeleopSourceStatus.mode).
enum class TeleopSourceMode
{
  Unknown,
  Off,   // no session: start-up or the operator's emergency stop
  Idle,  // calibrated; the device reference is its neutral stand
  Pose,  // the operator's body drives the reference
};

inline TeleopSourceMode parse_teleop_source_mode(const std::string & mode)
{
  if (mode == "OFF") {return TeleopSourceMode::Off;}
  if (mode == "IDLE") {return TeleopSourceMode::Idle;}
  if (mode == "POSE") {return TeleopSourceMode::Pose;}
  return TeleopSourceMode::Unknown;
}

// Latest health of one operator device (e.g. the shared PICO relay). Written
// only by its TeleopSourceInputHandle on the RT thread; read by the entry
// validator (ModeController) and WbcTeleopRuntime.
struct TeleopSourceInput
{
  // Everything below is only meaningful while is_status_fresh.
  bool is_status_fresh{false};
  TeleopSourceMode mode{TeleopSourceMode::Unknown};
  // Body samples arrive and change (connected and not frozen).
  bool is_tracking{false};
  bool is_calibrated{false};
  uint32_t calibration_id{0};
  // Configuration (TeleopSourceConfig::pose_switch), set before the RT loop starts.
  bool pose_switch{false};
};

// Why an operator session ended (a literal), or nullptr while it is fine: the
// status went stale, the operator stopped (OFF) or recalibrated since the entry,
// or left POSE under pose_switch.
inline const char * teleop_session_loss(
  const TeleopSourceInput & source, uint32_t entry_calibration_id)
{
  if (!source.is_status_fresh) {
    return "teleop_source_stale";
  }
  if (source.mode == TeleopSourceMode::Off || !source.is_calibrated) {
    return "teleop_source_stopped";
  }
  if (source.calibration_id != entry_calibration_id) {
    return "teleop_source_recalibrated";
  }
  if (source.pose_switch && source.mode == TeleopSourceMode::Idle) {
    return "operator_idle";
  }
  return nullptr;
}

// One slot per configured teleop source, keyed by name. Created before the RT
// loop starts and never modified afterwards.
using TeleopSourceInputs = std::unordered_map<std::string, TeleopSourceInput>;

}  // namespace ai_sapiens_sim2real

#endif  // AI_SAPIENS_SIM2REAL__POLICY__TELEOP_SOURCE_INPUT_HPP_
