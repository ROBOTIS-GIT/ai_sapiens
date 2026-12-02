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

#include "ai_sapiens_sim2real/sensor_handles/latent_command_input_handle.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace ai_sapiens_sim2real
{

LatentCommandInputHandle::LatentCommandInputHandle(
  rclcpp::Node::SharedPtr node,
  LatentCommandInput * input,
  const std::string & topic,
  const rclcpp::SubscriptionOptions & subscription_options)
: node_(std::move(node)), input_(input), topic_(topic)
{
  if (input_ == nullptr) {
    throw std::runtime_error("LatentCommandInputHandle requires an input slot");
  }
  buffer_.initRT(pending_);
  subscription_ = node_->create_subscription<ai_sapiens_interfaces::msg::WbcLatentCommand>(
    topic_, rclcpp::SystemDefaultsQoS(),
    [this](const ai_sapiens_interfaces::msg::WbcLatentCommand::SharedPtr msg) {
      if (const char * error = on_command(*msg)) {
        RCLCPP_WARN_THROTTLE(
          node_->get_logger(), *node_->get_clock(), 2000,
          "[LatentCommandInputHandle] %s dropped a chunk: %s", topic_.c_str(), error);
      }
    }, subscription_options);
  RCLCPP_INFO(node_->get_logger(), "[LatentCommandInputHandle] %s (%zu-value tokens, <= %zu "
    "frames)", topic_.c_str(), wbc_teleop::kLatentValues, wbc_teleop::kMaxLatentFrames);
}

const char * LatentCommandInputHandle::on_command(
  const ai_sapiens_interfaces::msg::WbcLatentCommand & msg)
{
  if (msg.token_dim != wbc_teleop::kLatentValues) {
    return "token_dim must be 64";
  }
  const auto & v = msg.tokens;
  if (v.empty() || v.size() % wbc_teleop::kLatentValues != 0U ||
    v.size() > pending_.tokens.size())
  {
    return "tokens must hold 1 to 64 whole tokens";
  }
  if (!std::isfinite(msg.dt) || msg.dt < 0.005f || msg.dt > 1.0f) {
    return "dt must be within [0.005, 1] s";
  }
  if (!std::all_of(v.begin(), v.end(), [](float x) {return std::isfinite(x);})) {
    return "non-finite token value";
  }
  if (msg.checkpoint.empty()) {
    return "checkpoint is empty";
  }
  std::copy(v.begin(), v.end(), pending_.tokens.begin());
  pending_.frames = v.size() / wbc_teleop::kLatentValues;
  pending_.dt = msg.dt;
  pending_.checkpoint_key = wbc_teleop::checkpoint_key(msg.checkpoint);
  ++pending_.count;
  pending_.received_at = std::chrono::steady_clock::now();
  buffer_.writeFromNonRT(pending_);
  return nullptr;
}

void LatentCommandInputHandle::update(const rclcpp::Time & /*time*/)
{
  const auto * latest = buffer_.readFromRT();
  if (latest->count != input_->count) {
    *input_ = *latest;  // fixed-size arrays: no allocation
  }
}

}  // namespace ai_sapiens_sim2real
