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

#ifndef AI_SAPIENS_SIM2REAL__POLICY__OPERATOR_SESSION_RUNTIME_HPP_
#define AI_SAPIENS_SIM2REAL__POLICY__OPERATOR_SESSION_RUNTIME_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <functional>
#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "ai_sapiens_sim2real/interfaces/policy_runtime_base.hpp"
#include "ai_sapiens_interfaces/msg/wbc_latent.hpp"
#include "ai_sapiens_sim2real/policy/cyclo_wbc/split_inference.hpp"
#include "ai_sapiens_sim2real/policy/policy_runtime.hpp"
#include "ai_sapiens_sim2real/policy/teleop_source_input.hpp"
#include "ai_sapiens_sim2real/shared_control_data.hpp"

namespace ai_sapiens_sim2real
{

/**
 * @brief An ONNX policy driven by an operator device (teleop_source), e.g. Cyclo-BFM.
 *
 * Wraps a PolicyRuntime with the operator session rules of the WBC teleop states:
 * the device status must stay fresh, calibrated and on the calibration of the
 * entry (A+B+X+Y emergency stop or recalibration ends the state), and the policy's
 * live input must stay available (CycloHumanObservation: three seconds). Either
 * loss requests on_loss (Velocity) once and holds the last target meanwhile. So
 * does an exception of the policy step (the input expiring between the check and
 * the step, a model fault): nothing is thrown into the RT loop.
 *
 * Entry and the operator's IDLE <-> POSE use the WBC teleop states' initial_offset:
 * the live policy target plus the difference it had to the previous posture (the
 * measured one at entry, the last target at a switch), decaying linearly to zero
 * over startup_seconds / mode_transition_seconds of policy steps. The shaped
 * target stays inside the policy's joint position limits.
 */
class OperatorSessionRuntime final : public PolicyRuntimeBase
{
public:
  OperatorSessionRuntime(
    rclcpp::Node::SharedPtr node, std::string name, std::string on_loss,
    const TeleopSourceInput * source, SharedControlData * data,
    PolicyRuntimeBase * inner, std::function<bool()> inputs_available,
    std::vector<PositionLimit> position_limits, double startup_seconds = 3.0,
    double mode_transition_seconds = 2.0);

  // Publish each step's z32 of the policy split at its latent (Cyclo-BFM; the caller
  // installs split->run as the policy's inference) on `topic` as WbcLatent: the RT
  // step copies 32 values, the 20 ms timer publishes.
  void enable_latent(std::unique_ptr<CycloSplitInference> split, const std::string & topic);

  // Report the policy input's largest capture age every five seconds while active
  // (as the WBC teleop states' "POSE reference age max"); `take_max_ms` runs non-RT.
  void set_input_age(std::function<float()> take_max_ms)
  {
    take_input_age_ms_ = std::move(take_max_ms);
  }

  void reset() override {inner_->reset();}
  void enter() override;
  PolicyUpdateResult update(const rclcpp::Duration & period) override;
  void flush_diagnostics() override;
  void set_active_behavior(const std::string & state, const std::string & behavior) override
  {
    inner_->set_active_behavior(state, behavior);
  }
  const JointCommand & target_command() const override {return target_;}
  const std::vector<size_t> & controlled_joints() const override
  {
    return inner_->controlled_joints();
  }

private:
  const char * session_loss() const;
  PolicyUpdateResult request_loss(const char * reason);

  rclcpp::Node::SharedPtr node_;
  std::string name_;
  std::string on_loss_;
  const TeleopSourceInput * source_;
  ModeRequests * requests_;
  PolicyRuntimeBase * inner_;
  std::function<bool()> inputs_available_;
  std::vector<PositionLimit> position_limits_;  // policy joint order
  uint32_t entry_calibration_id_{0};
  bool requested_{false};
  std::atomic<const char *> pending_loss_{nullptr};

  // initial_offset (entry, IDLE <-> POSE)
  void start_offset(const std::vector<float> & from, double seconds);
  JointCommand target_;
  std::vector<float> entry_posture_, offset_;
  size_t offset_steps_{0}, offset_total_{0};
  size_t startup_steps_, transition_steps_;
  bool first_target_{true};
  bool was_pose_{false};
  double step_dt_{0.02};
  SharedControlData * data_;

  std::function<float()> take_input_age_ms_;
  std::atomic<int> steps_since_flush_{0};
  int steps_since_log_{0};
  std::chrono::steady_clock::time_point last_age_log_{};

  struct LatentRow
  {
    int64_t stamp_ns{0};
    bool pose{false};
    std::array<float, CycloSplitInference::kLatent> token{};
  };
  static constexpr size_t kRing = 128;
  std::unique_ptr<CycloSplitInference> split_;
  rclcpp::Publisher<ai_sapiens_interfaces::msg::WbcLatent>::SharedPtr latent_publisher_;
  ai_sapiens_interfaces::msg::WbcLatent latent_msg_;
  std::array<LatentRow, kRing> rows_{};
  std::atomic<size_t> written_{0};
  size_t published_{0};
};

}  // namespace ai_sapiens_sim2real

#endif  // AI_SAPIENS_SIM2REAL__POLICY__OPERATOR_SESSION_RUNTIME_HPP_
