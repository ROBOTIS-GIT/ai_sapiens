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

#include "ai_sapiens_sim2real/policy/operator_session_runtime.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <string>
#include <utility>

namespace ai_sapiens_sim2real
{

OperatorSessionRuntime::OperatorSessionRuntime(
  rclcpp::Node::SharedPtr node, std::string name, std::string on_loss,
  const TeleopSourceInput * source, SharedControlData * data, PolicyRuntimeBase * inner,
  std::function<bool()> inputs_available, std::vector<PositionLimit> position_limits,
  double startup_seconds, double mode_transition_seconds, double step_dt)
: node_(std::move(node)), name_(std::move(name)), on_loss_(std::move(on_loss)),
  source_(source), requests_(&data->requests), inner_(inner),
  inputs_available_(std::move(inputs_available)), position_limits_(std::move(position_limits)),
  offset_(inner->controlled_joints().size()),
  startup_steps_(static_cast<size_t>(std::round(startup_seconds / step_dt))),
  transition_steps_(static_cast<size_t>(std::round(mode_transition_seconds / step_dt))),
  data_(data)
{
  const size_t n = inner_->controlled_joints().size();
  target_.resize(n);
  entry_posture_.resize(n);
}

void OperatorSessionRuntime::enable_latent(
  std::unique_ptr<CycloSplitInference> split, const std::string & topic)
{
  split_ = std::move(split);
  latent_ = std::make_unique<LatentPublisher>(
    *node_, topic, name_, split_->checkpoint(), CycloSplitInference::kLatent);
}

void OperatorSessionRuntime::enter()
{
  requested_ = false;
  entry_calibration_id_ = source_->calibration_id;
  inner_->enter();
  const auto & joints = inner_->controlled_joints();
  for (size_t i = 0; i < joints.size(); ++i) {
    entry_posture_[i] = data_->sensors.joint_pos[joints[i]];
  }
  target_ = inner_->target_command();
  first_target_ = true;
  was_pose_ = source_->mode == TeleopSourceMode::Pose;
  offset_.clear();
}

const char * OperatorSessionRuntime::session_loss() const
{
  if (const char * loss = teleop_session_loss(*source_, entry_calibration_id_)) {
    return loss;
  }
  if (inputs_available_ && !inputs_available_()) {
    return "policy_input_unavailable";
  }
  return nullptr;
}

PolicyUpdateResult OperatorSessionRuntime::update(const rclcpp::Duration & period)
{
  if (requested_) {
    return PolicyUpdateResult::TargetUnavailable;
  }
  if (const char * loss = session_loss()) {
    return request_loss(loss);
  }
  PolicyUpdateResult result;
  try {
    result = inner_->update(period);
  } catch (const std::exception &) {
    // E.g. the live input expired between the check above and the policy step:
    // the same loss, never an abort of the RT loop.
    return request_loss("policy_fault");
  }
  if (result == PolicyUpdateResult::TargetUnavailable) {
    // The policy failed or rejected its action: leave on the first one, before its
    // own budget of consecutive failures damps the robot.
    return request_loss("policy_fault");
  }
  if (result == PolicyUpdateResult::TargetReady) {
    steps_since_flush_.fetch_add(1, std::memory_order_relaxed);
    const bool pose = source_->mode == TeleopSourceMode::Pose;
    if (first_target_) {
      offset_.start(entry_posture_.data(), startup_steps_);        // from the measured posture
      first_target_ = false;
    } else if (pose != was_pose_) {
      offset_.start(target_.position.data(), transition_steps_);  // from the last target
    }
    was_pose_ = pose;
    target_ = inner_->target_command();
    if (offset_.active()) {
      offset_.apply(target_.position.data());
      for (size_t i = 0; i < target_.position.size(); ++i) {
        // The inner runtime checked its target before the offset: stay in its limits.
        if (i < position_limits_.size() && position_limits_[i]) {
          target_.position[i] = std::clamp(
            target_.position[i], position_limits_[i]->first, position_limits_[i]->second);
        }
      }
    }
  }
  if (latent_ && result == PolicyUpdateResult::TargetReady) {
    latent_->record(
      split_->latent().data(), source_->mode == TeleopSourceMode::Pose ? "POSE" : "IDLE");
  }
  return result;
}

PolicyUpdateResult OperatorSessionRuntime::request_loss(const char * reason)
{
  requests_->state_name = on_loss_;
  requested_ = true;
  pending_loss_.store(reason, std::memory_order_release);
  return PolicyUpdateResult::TargetUnavailable;
}

void OperatorSessionRuntime::flush_diagnostics()
{
  inner_->flush_diagnostics();
  if (latent_) {
    latent_->publish();
  }
  steps_since_log_ += steps_since_flush_.exchange(0, std::memory_order_acq_rel);
  const auto now = std::chrono::steady_clock::now();
  if (take_input_age_ms_ && steps_since_log_ > 0 && now - last_age_log_ > std::chrono::seconds(5)) {
    last_age_log_ = now;
    steps_since_log_ = 0;
    RCLCPP_INFO(node_->get_logger(), "[OperatorSessionRuntime] %s input age max %.0f ms",
      name_.c_str(), static_cast<double>(take_input_age_ms_()));
  }
  if (const char * loss = pending_loss_.exchange(nullptr, std::memory_order_acq_rel)) {
    RCLCPP_WARN(node_->get_logger(), "[OperatorSessionRuntime] %s ended: reason=%s -> %s",
      name_.c_str(), loss, on_loss_.c_str());
  }
}

}  // namespace ai_sapiens_sim2real
