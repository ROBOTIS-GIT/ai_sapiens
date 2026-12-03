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
#include <string>
#include <utility>

namespace ai_sapiens_sim2real
{

OperatorSessionRuntime::OperatorSessionRuntime(
  rclcpp::Node::SharedPtr node, std::string name, std::string on_loss,
  const TeleopSourceInput * source, SharedControlData * data, PolicyRuntime * inner,
  double startup_seconds, double mode_transition_seconds)
: node_(std::move(node)), name_(std::move(name)), on_loss_(std::move(on_loss)),
  source_(source), requests_(&data->requests), inner_(inner),
  startup_steps_(static_cast<size_t>(std::round(startup_seconds / 0.02))),
  transition_steps_(static_cast<size_t>(std::round(mode_transition_seconds / 0.02))),
  data_(data)
{
  const size_t n = inner_->controlled_joints().size();
  target_.resize(n);
  entry_posture_.resize(n);
  offset_.resize(n);
}

void OperatorSessionRuntime::start_offset(const std::vector<float> & from, double /*unused*/)
{
  for (size_t i = 0; i < offset_.size(); ++i) {
    offset_[i] = from[i] - inner_->target_command().position[i];
  }
  offset_steps_ = 0;
}

void OperatorSessionRuntime::enable_latent(
  std::unique_ptr<CycloSplitInference> split, const std::string & topic)
{
  split_ = std::move(split);
  auto * raw = split_.get();
  inner_->set_inference([raw](auto & obs) {return raw->run(obs);});
  latent_publisher_ = node_->create_publisher<ai_sapiens_interfaces::msg::WbcLatent>(
    topic, rclcpp::QoS(50));
  latent_msg_.state = name_;
  latent_msg_.checkpoint = split_->checkpoint();
  latent_msg_.token.resize(CycloSplitInference::kLatent);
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
  offset_steps_ = offset_total_ = 0;
}

const char * OperatorSessionRuntime::session_loss() const
{
  if (!source_->is_status_fresh) {
    return "teleop_source_stale";
  }
  if (source_->mode == TeleopSourceMode::Off || !source_->is_calibrated) {
    return "teleop_source_stopped";
  }
  if (source_->calibration_id != entry_calibration_id_) {
    return "teleop_source_recalibrated";
  }
  if (!inner_->inputs_available()) {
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
    requests_->state_name = on_loss_;
    requested_ = true;
    pending_loss_.store(loss, std::memory_order_release);
    return PolicyUpdateResult::TargetUnavailable;
  }
  const auto result = inner_->update(period);
  if (result == PolicyUpdateResult::TargetReady) {
    const bool pose = source_->mode == TeleopSourceMode::Pose;
    if (first_target_) {
      start_offset(entry_posture_, 0.0);      // entry: from the measured posture
      offset_total_ = startup_steps_;
      first_target_ = false;
    } else if (pose != was_pose_) {
      start_offset(target_.position, 0.0);    // IDLE <-> POSE: from the last target
      offset_total_ = transition_steps_;
    }
    was_pose_ = pose;
    target_ = inner_->target_command();
    if (offset_steps_ < offset_total_) {
      const float alpha = static_cast<float>(++offset_steps_) /
        static_cast<float>(offset_total_);
      for (size_t i = 0; i < offset_.size(); ++i) {
        target_.position[i] += (1.0f - alpha) * offset_[i];
      }
    }
  }
  if (latent_publisher_ && result == PolicyUpdateResult::TargetReady) {
    const size_t k = written_.load(std::memory_order_relaxed);
    auto & row = rows_[k % kRing];
    row.stamp_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
    row.pose = source_->mode == TeleopSourceMode::Pose;
    row.token = split_->latent();
    written_.store(k + 1, std::memory_order_release);
  }
  return result;
}

void OperatorSessionRuntime::flush_diagnostics()
{
  inner_->flush_diagnostics();
  if (latent_publisher_) {
    const size_t written = written_.load(std::memory_order_acquire);
    if (written - published_ > kRing) {
      published_ = written - kRing;
    }
    for (; published_ < written; ++published_) {
      const auto & row = rows_[published_ % kRing];
      latent_msg_.header.stamp = rclcpp::Time(row.stamp_ns, RCL_SYSTEM_TIME);
      latent_msg_.sequence = static_cast<uint32_t>(published_ + 1);
      latent_msg_.mode = row.pose ? "POSE" : "IDLE";
      std::copy(row.token.begin(), row.token.end(), latent_msg_.token.begin());
      latent_publisher_->publish(latent_msg_);
    }
  }
  if (const char * loss = pending_loss_.exchange(nullptr, std::memory_order_acq_rel)) {
    RCLCPP_WARN(node_->get_logger(), "[OperatorSessionRuntime] %s ended: reason=%s -> %s",
      name_.c_str(), loss, on_loss_.c_str());
  }
}

}  // namespace ai_sapiens_sim2real
