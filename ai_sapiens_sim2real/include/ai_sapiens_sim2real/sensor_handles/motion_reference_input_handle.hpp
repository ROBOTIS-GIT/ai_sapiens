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

#ifndef AI_SAPIENS_SIM2REAL__SENSOR_HANDLES__MOTION_REFERENCE_INPUT_HANDLE_HPP_
#define AI_SAPIENS_SIM2REAL__SENSOR_HANDLES__MOTION_REFERENCE_INPUT_HANDLE_HPP_

#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include "ai_sapiens_sim2real/interfaces/sensor_handle_base.hpp"
#include "ai_sapiens_sim2real/policy/wbc_teleop/motion_reference_input.hpp"

namespace ai_sapiens_sim2real
{

/**
 * @brief Generated robot motions for motion wbc_teleop states (Motion Mamba input).
 *
 * One trajectory_msgs/JointTrajectory per generated window:
 *   header.frame_id   the motion's id; a new id starts a new motion
 *   joint_names       root_qw root_qx root_qy root_qz and the model's joints, in any
 *                     order (other names, such as root_x/y/z, are ignored)
 *   points            50 Hz, time_from_start from the start of the motion; each
 *                     message continues where the previous one ended
 * The callback appends well-formed windows; update() copies the motion into the
 * shared slot on the RT thread.
 */
class MotionReferenceInputHandle : public SensorHandleBase
{
public:
  MotionReferenceInputHandle(
    rclcpp::Node::SharedPtr node,
    MotionReferenceInput * input,
    const std::string & topic,
    std::vector<std::string> joint_names,  // the model's, K1 hardware order
    const rclcpp::SubscriptionOptions & subscription_options = {});

  void update(const rclcpp::Time & /*time*/) override;
  std::string get_name() const override {return "motion_reference:" + topic_;}
  bool is_ready() const override {return true;}

  // Callback entry point, public for unit tests. Returns why a window was dropped.
  const char * on_trajectory(const trajectory_msgs::msg::JointTrajectory & msg);

private:
  rclcpp::Node::SharedPtr node_;
  MotionReferenceInput * input_;
  std::string topic_;
  std::vector<std::string> columns_;  // one stored frame: the root quaternion, the joints
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr subscription_;
  MotionReferenceInput pending_;
  realtime_tools::RealtimeBuffer<MotionReferenceInput> buffer_;
};

}  // namespace ai_sapiens_sim2real

#endif  // AI_SAPIENS_SIM2REAL__SENSOR_HANDLES__MOTION_REFERENCE_INPUT_HANDLE_HPP_
