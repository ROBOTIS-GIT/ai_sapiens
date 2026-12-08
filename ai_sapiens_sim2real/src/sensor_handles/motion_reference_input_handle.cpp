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

#include "ai_sapiens_sim2real/sensor_handles/motion_reference_input_handle.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace ai_sapiens_sim2real
{

MotionReferenceInputHandle::MotionReferenceInputHandle(
  rclcpp::Node::SharedPtr node,
  MotionReferenceInput * input,
  const std::string & topic,
  std::vector<std::string> joint_names,
  const rclcpp::SubscriptionOptions & subscription_options)
: node_(std::move(node)), input_(input), topic_(topic),
  columns_{"root_qw", "root_qx", "root_qy", "root_qz"}
{
  if (input_ == nullptr || joint_names.size() != wbc_teleop::kTeleopJoints) {
    throw std::runtime_error("MotionReferenceInputHandle requires an input slot and 23 joints");
  }
  columns_.insert(columns_.end(), joint_names.begin(), joint_names.end());
  buffer_.initRT(pending_);
  // A generator sends a whole motion's windows within seconds: keep them all.
  subscription_ = node_->create_subscription<trajectory_msgs::msg::JointTrajectory>(
    topic_, rclcpp::QoS(64),
    [this](const trajectory_msgs::msg::JointTrajectory::SharedPtr msg) {
      if (const char * error = on_trajectory(*msg)) {
        RCLCPP_WARN_THROTTLE(
          node_->get_logger(), *node_->get_clock(), 2000,
          "[MotionReferenceInputHandle] %s dropped a window: %s", topic_.c_str(), error);
      }
    }, subscription_options);
  RCLCPP_INFO(node_->get_logger(), "[MotionReferenceInputHandle] %s (50 Hz frames, <= %zu per "
    "motion)", topic_.c_str(), MotionReferenceInput::kMaxFrames);
}

const char * MotionReferenceInputHandle::on_trajectory(
  const trajectory_msgs::msg::JointTrajectory & msg)
{
  constexpr size_t width = MotionReferenceInput::kFrameValues;
  if (msg.header.frame_id.empty()) {
    return "header.frame_id (the motion id) is empty";
  }
  std::array<size_t, width> column{};
  for (size_t i = 0; i < width; ++i) {
    const auto it = std::find(msg.joint_names.begin(), msg.joint_names.end(), columns_[i]);
    if (it == msg.joint_names.end()) {
      return "joint_names lacks the root quaternion or a model joint";
    }
    column[i] = static_cast<size_t>(it - msg.joint_names.begin());
  }
  const uint64_t key = wbc_teleop::checkpoint_key(msg.header.frame_id);
  const size_t first = key == pending_.motion_key ? pending_.frames : 0U;
  if (msg.points.empty() || first + msg.points.size() > MotionReferenceInput::kMaxFrames) {
    return "a motion holds 1 to 3000 frames (60 s)";
  }
  // Check the whole window before any of it is stored.
  for (size_t k = 0; k < msg.points.size(); ++k) {
    const auto & point = msg.points[k];
    const double t = static_cast<double>(point.time_from_start.sec) +
      1e-9 * static_cast<double>(point.time_from_start.nanosec);
    if (std::abs(t * 50.0 - static_cast<double>(first + k)) > 0.01) {
      return "frames must continue the motion at 50 Hz (time_from_start from its start)";
    }
    if (point.positions.size() != msg.joint_names.size()) {
      return "positions must match joint_names";
    }
    double norm = 0.0;
    for (size_t i = 0; i < width; ++i) {
      const double value = point.positions[column[i]];
      if (!std::isfinite(value)) {
        return "non-finite position";
      }
      norm += i < 4U ? value * value : 0.0;
    }
    if (std::abs(norm - 1.0) > 0.01) {
      return "root quaternion is not unit";
    }
  }
  for (size_t k = 0; k < msg.points.size(); ++k) {
    for (size_t i = 0; i < width; ++i) {
      pending_.values[(first + k) * width + i] =
        static_cast<float>(msg.points[k].positions[column[i]]);
    }
  }
  pending_.frames = first + msg.points.size();
  pending_.motion_key = key;
  ++pending_.count;
  buffer_.writeFromNonRT(pending_);
  return nullptr;
}

void MotionReferenceInputHandle::update(const rclcpp::Time & /*time*/)
{
  const auto * latest = buffer_.readFromRT();
  if (latest->count != input_->count) {
    *input_ = *latest;  // same-sized vectors: no allocation
  }
}

}  // namespace ai_sapiens_sim2real
