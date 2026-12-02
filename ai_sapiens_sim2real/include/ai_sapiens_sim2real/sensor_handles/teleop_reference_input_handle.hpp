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

#ifndef AI_SAPIENS_SIM2REAL__SENSOR_HANDLES__TELEOP_REFERENCE_INPUT_HANDLE_HPP_
#define AI_SAPIENS_SIM2REAL__SENSOR_HANDLES__TELEOP_REFERENCE_INPUT_HANDLE_HPP_

#include <string>

#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "ai_sapiens_sim2real/interfaces/sensor_handle_base.hpp"
#include "ai_sapiens_sim2real/policy/wbc_teleop/teleop_reference_input.hpp"

namespace ai_sapiens_sim2real
{

/**
 * @brief Operator reference window of a device relay (reference v1).
 *
 * Layout (ai_sapiens_groot_wbc k1_wbc_policy.encode_smpl_reference, MorphMimic
 * human_relay): 9 metadata values (version, source time, sequence, stream mode,
 * active, planner, tracking connected, tracking frozen, tracking age), then the
 * model's window: smpl_reference 780 values (10 frames of 24 SMPL joint
 * positions, 10 root quaternions wxyz, 10 wrist-roll pairs), human_reference
 * 1680 values (10 frames x 24 joints x position + quaternion wxyz).
 * The callback accepts only well-formed POSE references from live tracking and
 * buffers them; update() copies the newest into the shared slot on the RT thread.
 */
class TeleopReferenceInputHandle : public SensorHandleBase
{
public:
  TeleopReferenceInputHandle(
    rclcpp::Node::SharedPtr node,
    TeleopReferenceInput * input,
    const std::string & topic,
    size_t window_values,
    const rclcpp::SubscriptionOptions & subscription_options = {});

  void update(const rclcpp::Time & /*time*/) override;
  std::string get_name() const override {return "teleop_reference:" + topic_;}
  bool is_ready() const override {return true;}

  // Callback entry point, public for unit tests. Returns why a sample was dropped.
  const char * on_reference(const std_msgs::msg::Float64MultiArray & msg);

private:
  rclcpp::Node::SharedPtr node_;
  TeleopReferenceInput * input_;
  std::string topic_;
  size_t window_values_;
  std::string size_error_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr subscription_;
  TeleopReferenceInput pending_;
  realtime_tools::RealtimeBuffer<TeleopReferenceInput> buffer_;
};

}  // namespace ai_sapiens_sim2real

#endif  // AI_SAPIENS_SIM2REAL__SENSOR_HANDLES__TELEOP_REFERENCE_INPUT_HANDLE_HPP_
