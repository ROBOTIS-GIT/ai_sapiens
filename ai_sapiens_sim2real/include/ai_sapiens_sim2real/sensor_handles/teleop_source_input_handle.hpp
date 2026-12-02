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

#ifndef AI_SAPIENS_SIM2REAL__SENSOR_HANDLES__TELEOP_SOURCE_INPUT_HANDLE_HPP_
#define AI_SAPIENS_SIM2REAL__SENSOR_HANDLES__TELEOP_SOURCE_INPUT_HANDLE_HPP_

#include <atomic>
#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_buffer.hpp>

#include "ai_sapiens_interfaces/msg/teleop_source_status.hpp"
#include "ai_sapiens_sim2real/config/teleop_source_config.hpp"
#include "ai_sapiens_sim2real/interfaces/sensor_handle_base.hpp"
#include "ai_sapiens_sim2real/policy/teleop_source_input.hpp"

namespace ai_sapiens_sim2real
{

/**
 * @brief Session health of one operator device (TeleopSourceStatus).
 *
 * The callback (input executor) parses the mode string and buffers a plain
 * snapshot; update() (RT thread) copies it into the shared slot and derives
 * freshness from an advancing sequence, like the API heartbeat.
 * Optional: never blocks startup and is ready from construction.
 */
class TeleopSourceInputHandle : public SensorHandleBase
{
public:
  TeleopSourceInputHandle(
    rclcpp::Node::SharedPtr node,
    TeleopSourceInput * input,
    const TeleopSourceConfig & source,
    const rclcpp::SubscriptionOptions & subscription_options = {});

  void update(const rclcpp::Time & /*time*/) override;
  std::string get_name() const override;
  bool is_ready() const override {return true;}

  // Callback entry point, public for unit tests.
  void on_status(const ai_sapiens_interfaces::msg::TeleopSourceStatus & msg);

private:
  struct StatusSnapshot
  {
    uint32_t sequence{0};
    TeleopSourceMode mode{TeleopSourceMode::Unknown};
    bool is_tracking{false};
    bool is_calibrated{false};
    uint32_t calibration_id{0};
  };

  rclcpp::Node::SharedPtr node_;
  TeleopSourceInput * input_;
  std::string name_;
  std::chrono::duration<double> status_timeout_;

  rclcpp::Subscription<ai_sapiens_interfaces::msg::TeleopSourceStatus>::SharedPtr subscription_;
  realtime_tools::RealtimeBuffer<StatusSnapshot> status_buffer_;
  std::atomic<bool> status_received_{false};

  // RT-thread state.
  std::optional<uint32_t> last_sequence_;
  std::chrono::steady_clock::time_point last_advance_time_{};
};

}  // namespace ai_sapiens_sim2real

#endif  // AI_SAPIENS_SIM2REAL__SENSOR_HANDLES__TELEOP_SOURCE_INPUT_HANDLE_HPP_
