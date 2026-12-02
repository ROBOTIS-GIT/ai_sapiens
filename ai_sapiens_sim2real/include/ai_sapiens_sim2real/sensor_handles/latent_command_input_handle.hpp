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

#ifndef AI_SAPIENS_SIM2REAL__SENSOR_HANDLES__LATENT_COMMAND_INPUT_HANDLE_HPP_
#define AI_SAPIENS_SIM2REAL__SENSOR_HANDLES__LATENT_COMMAND_INPUT_HANDLE_HPP_

#include <string>

#include <ai_sapiens_interfaces/msg/wbc_latent_command.hpp>
#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_buffer.hpp>

#include "ai_sapiens_sim2real/interfaces/sensor_handle_base.hpp"
#include "ai_sapiens_sim2real/policy/wbc_teleop/latent_command_input.hpp"

namespace ai_sapiens_sim2real
{

/**
 * @brief External motion-token chunks for latent wbc_teleop states (VLA input).
 *
 * The callback accepts well-formed chunks (64-value tokens, 1 to 64 frames, a
 * sane dt, finite values, a named checkpoint) and buffers them; update() copies
 * the newest into the shared slot on the RT thread. Whether the checkpoint fits
 * is the state's decision: several states may share one topic.
 */
class LatentCommandInputHandle : public SensorHandleBase
{
public:
  LatentCommandInputHandle(
    rclcpp::Node::SharedPtr node,
    LatentCommandInput * input,
    const std::string & topic,
    const rclcpp::SubscriptionOptions & subscription_options = {});

  void update(const rclcpp::Time & /*time*/) override;
  std::string get_name() const override {return "latent_command:" + topic_;}
  bool is_ready() const override {return true;}

  // Callback entry point, public for unit tests. Returns why a chunk was dropped.
  const char * on_command(const ai_sapiens_interfaces::msg::WbcLatentCommand & msg);

private:
  rclcpp::Node::SharedPtr node_;
  LatentCommandInput * input_;
  std::string topic_;
  rclcpp::Subscription<ai_sapiens_interfaces::msg::WbcLatentCommand>::SharedPtr subscription_;
  LatentCommandInput pending_;
  realtime_tools::RealtimeBuffer<LatentCommandInput> buffer_;
};

}  // namespace ai_sapiens_sim2real

#endif  // AI_SAPIENS_SIM2REAL__SENSOR_HANDLES__LATENT_COMMAND_INPUT_HANDLE_HPP_
