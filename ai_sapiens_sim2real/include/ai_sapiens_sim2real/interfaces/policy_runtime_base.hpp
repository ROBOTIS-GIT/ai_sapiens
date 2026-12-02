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

#ifndef AI_SAPIENS_SIM2REAL__INTERFACES__POLICY_RUNTIME_BASE_HPP_
#define AI_SAPIENS_SIM2REAL__INTERFACES__POLICY_RUNTIME_BASE_HPP_

#include <cstddef>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "ai_sapiens_sim2real/joint_command.hpp"

namespace ai_sapiens_sim2real
{

/**
 * @brief The act-stage surface of a policy-kind state.
 *
 * PolicyController drives every policy-kind state through this interface:
 * ONNX policies (PolicyRuntime and its mimic variants) and whole-body
 * teleoperation policies (WbcTeleopRuntime). A runtime produces a validated target in its
 * own joint order; the controller owns the command transition and delivery.
 */
class PolicyRuntimeBase
{
public:
  virtual ~PolicyRuntimeBase() = default;

  virtual void reset() = 0;
  virtual void enter() = 0;
  virtual PolicyUpdateResult update(const rclcpp::Duration & period) = 0;
  // Non-RT: drains diagnostics recorded by update().
  virtual void flush_diagnostics() = 0;
  virtual void set_active_behavior(const std::string & state, const std::string & behavior) = 0;

  virtual const JointCommand & target_command() const = 0;
  // Robot-order index of each target joint.
  virtual const std::vector<size_t> & controlled_joints() const = 0;
};

}  // namespace ai_sapiens_sim2real

#endif  // AI_SAPIENS_SIM2REAL__INTERFACES__POLICY_RUNTIME_BASE_HPP_
