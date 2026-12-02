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

#include "ai_sapiens_sim2real/sensor_handles/teleop_source_input_handle.hpp"

#include <stdexcept>
#include <utility>

namespace ai_sapiens_sim2real
{

TeleopSourceInputHandle::TeleopSourceInputHandle(
  rclcpp::Node::SharedPtr node,
  TeleopSourceInput * input,
  const TeleopSourceConfig & source,
  const rclcpp::SubscriptionOptions & subscription_options)
: node_(std::move(node)),
  input_(input),
  name_(source.name),
  status_timeout_(source.status_timeout)
{
  if (input_ == nullptr) {
    throw std::runtime_error("TeleopSourceInputHandle requires an input slot");
  }

  status_buffer_.initRT(StatusSnapshot{});
  subscription_ = node_->create_subscription<ai_sapiens_interfaces::msg::TeleopSourceStatus>(
    source.status_topic, 10,
    [this](const ai_sapiens_interfaces::msg::TeleopSourceStatus::SharedPtr msg) {
      on_status(*msg);
    }, subscription_options);

  RCLCPP_INFO(
    node_->get_logger(), "[TeleopSourceInputHandle] %s status(%s) timeout(%.3fs)",
    name_.c_str(), source.status_topic.c_str(), source.status_timeout);
}

std::string TeleopSourceInputHandle::get_name() const
{
  return "teleop_source:" + name_;
}

void TeleopSourceInputHandle::on_status(
  const ai_sapiens_interfaces::msg::TeleopSourceStatus & msg)
{
  const auto mode = parse_teleop_source_mode(msg.mode);
  if (mode == TeleopSourceMode::Unknown) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 1000,
      "[TeleopSourceInputHandle] %s reports unknown mode '%s' (expected OFF, IDLE or POSE)",
      name_.c_str(), msg.mode.c_str());
  }

  status_buffer_.writeFromNonRT(
    StatusSnapshot{msg.sequence, mode, msg.tracking_connected && !msg.tracking_frozen,
      msg.calibrated, msg.calibration_id});
  status_received_.store(true, std::memory_order_release);
}

void TeleopSourceInputHandle::update(const rclcpp::Time & /*time*/)
{
  const auto now = std::chrono::steady_clock::now();
  const auto * status = status_buffer_.readFromRT();
  const bool has_status = status_received_.load(std::memory_order_acquire);
  if (has_status && (!last_sequence_ || *last_sequence_ != status->sequence)) {
    last_sequence_ = status->sequence;
    last_advance_time_ = now;
  }

  input_->is_status_fresh =
    has_status && last_sequence_ && now - last_advance_time_ <= status_timeout_;
  input_->mode = status->mode;
  input_->is_tracking = status->is_tracking;
  input_->is_calibrated = status->is_calibrated;
  input_->calibration_id = status->calibration_id;
}

}  // namespace ai_sapiens_sim2real
