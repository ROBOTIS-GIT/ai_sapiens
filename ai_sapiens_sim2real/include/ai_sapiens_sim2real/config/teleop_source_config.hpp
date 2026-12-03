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

#ifndef AI_SAPIENS_SIM2REAL__CONFIG__TELEOP_SOURCE_CONFIG_HPP_
#define AI_SAPIENS_SIM2REAL__CONFIG__TELEOP_SOURCE_CONFIG_HPP_

#include <string>

namespace ai_sapiens_sim2real
{

// An operator device shared by wbc_teleop behaviors (root `teleop_sources`).
// Its relay reports the operator's session on status_topic (TeleopSourceStatus).
struct TeleopSourceConfig
{
  std::string name;
  std::string status_topic;
  double status_timeout{0.3};
  // true: the operator's POSE is the switch into teleoperation. The RC only selects
  // the model; the robot stays in the previous state until POSE and returns to
  // on_loss when the operator leaves POSE. false: the states keep their own stand
  // while the operator is in IDLE.
  bool pose_switch{false};
};

}  // namespace ai_sapiens_sim2real

#endif  // AI_SAPIENS_SIM2REAL__CONFIG__TELEOP_SOURCE_CONFIG_HPP_
