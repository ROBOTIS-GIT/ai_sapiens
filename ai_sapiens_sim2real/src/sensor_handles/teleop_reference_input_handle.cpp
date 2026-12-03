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

#include "ai_sapiens_sim2real/sensor_handles/teleop_reference_input_handle.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace ai_sapiens_sim2real
{
namespace
{
constexpr double kProtocolVersion = 1.0;
}

TeleopReferenceInputHandle::TeleopReferenceInputHandle(
  rclcpp::Node::SharedPtr node,
  TeleopReferenceInput * input,
  const std::string & topic,
  size_t window_values,
  const rclcpp::SubscriptionOptions & subscription_options)
: node_(std::move(node)), input_(input), topic_(topic), window_values_(window_values),
  size_error_("expected " + std::to_string(wbc_teleop::kReferenceHeader + window_values) +
    " values (reference v1)")
{
  if (input_ == nullptr) {
    throw std::runtime_error("TeleopReferenceInputHandle requires an input slot");
  }
  if (window_values_ == 0 || window_values_ > wbc_teleop::kMaxReferenceValues) {
    throw std::runtime_error("TeleopReferenceInputHandle: unsupported window size");
  }
  pending_.size = window_values_;
  buffer_.initRT(pending_);
  subscription_ = node_->create_subscription<std_msgs::msg::Float64MultiArray>(
    topic_, rclcpp::SystemDefaultsQoS(),
    [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
      if (const char * error = on_reference(*msg)) {
        RCLCPP_WARN_THROTTLE(
          node_->get_logger(), *node_->get_clock(), 2000,
          "[TeleopReferenceInputHandle] %s dropped a reference: %s", topic_.c_str(), error);
      }
    }, subscription_options);
  RCLCPP_INFO(node_->get_logger(), "[TeleopReferenceInputHandle] %s (%zu values)", topic_.c_str(),
    wbc_teleop::kReferenceHeader + window_values_);
}

const char * TeleopReferenceInputHandle::on_reference(const std_msgs::msg::Float64MultiArray & msg)
{
  const auto & v = msg.data;
  if (v.size() != wbc_teleop::kReferenceHeader + window_values_) {
    return size_error_.c_str();
  }
  if (!std::all_of(v.begin(), v.end(), [](double x) {return std::isfinite(x);})) {
    return "non-finite value";
  }
  if (v[0] != kProtocolVersion) {
    return "unsupported protocol version";
  }
  // A reference is only meaningful as the operator's live POSE body.
  const bool pose = v[3] == 1.0 && v[4] == 1.0 && v[5] == 0.0;
  const bool tracking = v[6] == 1.0 && v[7] == 0.0 && v[8] >= 0.0;
  if (!pose || !tracking) {
    return "not a live POSE reference";
  }
  std::transform(
    v.begin() + wbc_teleop::kReferenceHeader, v.end(), pending_.values.begin(),
    [](double x) {return static_cast<float>(x);});
  ++pending_.count;
  // Slot 8 is how old the newest operator sample already was when the relay sent
  // it (its capture age for Cyclo-BFM): the window is aged from the capture, as
  // the hc bridge's capture stamp did, not from this arrival alone.
  const double sent_age = std::clamp(v[8], 0.0, 1.0);
  pending_.received_at = std::chrono::steady_clock::now() -
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(sent_age));
  buffer_.writeFromNonRT(pending_);
  return nullptr;
}

void TeleopReferenceInputHandle::update(const rclcpp::Time & /*time*/)
{
  const auto * latest = buffer_.readFromRT();
  if (latest->count != input_->count) {
    *input_ = *latest;  // fixed-size arrays: no allocation
  }
}

}  // namespace ai_sapiens_sim2real
