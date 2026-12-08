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
//
// Author: Woojin Wie

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <exception>
#include <limits>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "ai_sapiens_safety_controller/torque_guard.hpp"

namespace ai_sapiens_safety_controller
{
using controller_interface::CallbackReturn;
using controller_interface::InterfaceConfiguration;
using controller_interface::interface_configuration_type;
using controller_interface::return_type;

namespace
{
template<typename Interfaces>
size_t find_interface(const Interfaces & interfaces, const std::string & name)
{
  const auto found = std::find_if(interfaces.begin(), interfaces.end(), [&](const auto & iface) {
        return iface.get_name() == name;
  });
  return static_cast<size_t>(found - interfaces.begin());
}
}  // namespace

class SafetyController : public controller_interface::ControllerInterface
{
public:
  CallbackReturn on_init() override
  {
    try {
      rcl_interfaces::msg::ParameterDescriptor fixed;
      fixed.read_only = true;
      get_node()->declare_parameter<bool>("ankle_torque_guard", true, fixed);
      get_node()->declare_parameter<std::vector<std::string>>("joints", {}, fixed);
      get_node()->declare_parameter<std::vector<std::string>>("motor_gpios", {}, fixed);
      get_node()->declare_parameter<std::vector<std::string>>("fixed_motor_gpios", {}, fixed);
      get_node()->declare_parameter<std::vector<double>>("fixed_limits_nm", {}, fixed);
      get_node()->declare_parameter<std::vector<double>>("yield_limits_nm", {}, fixed);
      get_node()->declare_parameter<double>("safety_factor", 1.0, fixed);
      for (const auto * name : {"first_bin_deg", "bin_width_deg", "max_torque_nm"}) {
        get_node()->declare_parameter<double>(name, 0.0, fixed);
      }
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_node()->get_logger(), "Cannot declare safety controller parameters: %s",
          e.what());
      return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    guard_enabled_ = get_node()->get_parameter("ankle_torque_guard").as_bool();
    const auto joints = get_node()->get_parameter("joints").as_string_array();
    const auto gpios = get_node()->get_parameter("motor_gpios").as_string_array();
    const auto valid_pair = [](const auto & names) {
        return names.size() == 2 && !names[0].empty() && !names[1].empty() && names[0] != names[1];
      };
    if (!valid_pair(joints) || !valid_pair(gpios)) {
      RCLCPP_ERROR(get_node()->get_logger(), "Expected two different ankle joints and motor GPIOs");
      return CallbackReturn::ERROR;
    }
    std::copy(joints.begin(), joints.end(), joints_.begin());
    const auto fixed_gpios = get_node()->get_parameter("fixed_motor_gpios").as_string_array();
    const auto fixed_limits = get_node()->get_parameter("fixed_limits_nm").as_double_array();
    if (fixed_gpios.empty() || fixed_gpios.size() != fixed_limits.size()) {
      RCLCPP_ERROR(get_node()->get_logger(), "Expected one torque ceiling per fixed motor GPIO");
      return CallbackReturn::ERROR;
    }
    motors_ = gpios;
    for (size_t i = 0; i < fixed_gpios.size(); ++i) {
      const auto & motor = fixed_gpios[i];
      if (motor.empty() || std::find(motors_.begin(), motors_.end(), motor) != motors_.end() ||
        !std::isfinite(fixed_limits[i]) || fixed_limits[i] <= 0.0)
      {
        RCLCPP_ERROR(get_node()->get_logger(), "Invalid fixed torque limit or GPIO '%s'",
            motor.c_str());
        return CallbackReturn::ERROR;
      }
      motors_.push_back(motor);
    }
    output_.resize(motors_.size());
    next_write_warning_.assign(motors_.size(), std::chrono::steady_clock::time_point{});
    const auto bins = get_node()->get_parameter("yield_limits_nm").as_double_array();
    const double sf = get_node()->get_parameter("safety_factor").as_double();
    const auto param = [&](const char * name) {return get_node()->get_parameter(name).as_double();};
    const ProfileSettings settings{param("first_bin_deg"), param("bin_width_deg"),
      param("max_torque_nm")};
    if (!profile_.configure(bins, sf, settings)) {
      RCLCPP_ERROR(get_node()->get_logger(),
        "Invalid ankle torque curve, operating range or safety factor");
      return CallbackReturn::ERROR;
    }
    minimum_limit_ = profile_.minimum_limit();
    limits_.assign(joints_.size(), settings.max_torque_nm);
    limits_.insert(limits_.end(), fixed_limits.begin(), fixed_limits.end());
    guard_ = {};
    return CallbackReturn::SUCCESS;
  }

  InterfaceConfiguration command_interface_configuration() const override
  {
    InterfaceConfiguration config{interface_configuration_type::INDIVIDUAL, {}};
    for (const auto & motor : motors_) {
      config.names.push_back(motor + "/Goal Torque");
    }
    return config;
  }

  InterfaceConfiguration state_interface_configuration() const override
  {
    if (!guard_enabled_) {
      return {interface_configuration_type::NONE, {}};
    }
    return {interface_configuration_type::INDIVIDUAL,
      {joints_[0] + "/position", joints_[1] + "/position"}};
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    const auto commands = command_interface_configuration().names;
    const auto states = state_interface_configuration().names;
    for (size_t i = 0; i < commands.size(); ++i) {
      output_[i] = find_interface(command_interfaces_, commands[i]);
      if (output_[i] == command_interfaces_.size()) {
        RCLCPP_ERROR(get_node()->get_logger(), "Missing interface %s", commands[i].c_str());
        return CallbackReturn::ERROR;
      }
    }
    for (size_t i = 0; i < states.size(); ++i) {
      input_[i] = find_interface(state_interfaces_, states[i]);
      if (input_[i] == state_interfaces_.size()) {
        RCLCPP_ERROR(get_node()->get_logger(), "Missing interface %s", states[i].c_str());
        return CallbackReturn::ERROR;
      }
    }
    guard_ = {};
    update_ankle_limits(true);
    if (!write_limits()) {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to initialize lower-body torque limits");
      return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    // Releasing the interfaces leaves the last commanded limits in effect.
    return CallbackReturn::SUCCESS;
  }

  return_type update(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    update_ankle_limits(false);
    // Retry missed writes with the current limits on the next control cycle.
    write_limits();
    return return_type::OK;
  }

private:
  void update_ankle_limits(bool activating)
  {
    if (!guard_enabled_) {
      return;
    }
    for (size_t side = 0; side < joints_.size(); ++side) {
      const bool had_feedback = guard_[side].has_limit();
      const auto position = state_interfaces_[input_[side]].get_optional<double>();
      const auto cap = guard_[side].update(
        profile_, position.value_or(std::numeric_limits<double>::quiet_NaN()));
      limits_[side] = cap.value_or(minimum_limit_);
      if (activating && !cap) {
        RCLCPP_WARN(get_node()->get_logger(),
          "Waiting for %s/position; requesting the minimum profile limit %.2f Nm on %s",
          joints_[side].c_str(), minimum_limit_, motors_[side].c_str());
      } else if (!activating && !had_feedback && cap) {
        RCLCPP_INFO(get_node()->get_logger(),
          "Received %s/position; switching %s to its angle-dependent limit %.2f Nm",
          joints_[side].c_str(), motors_[side].c_str(), *cap);
      }
    }
  }

  bool write_limits()
  {
    bool ok = true;
    for (size_t i = 0; i < output_.size(); ++i) {
      if (!command_interfaces_[output_[i]].set_value(limits_[i])) {
        ok = false;
        const auto now = std::chrono::steady_clock::now();
        if (now >= next_write_warning_[i]) {
          RCLCPP_WARN(get_node()->get_logger(), "Could not set %s/Goal Torque to %.2f Nm",
            motors_[i].c_str(), limits_[i]);
          next_write_warning_[i] = now + std::chrono::seconds(1);
        }
      }
    }
    return ok;
  }

  bool guard_enabled_{true};
  std::array<std::string, 2> joints_;
  // The two ankle pitch outputs precede the fixed motor ceilings.
  std::vector<std::string> motors_;
  std::vector<double> limits_;
  YieldProfile profile_;
  double minimum_limit_{};
  std::array<TorqueGuard, 2> guard_;
  std::vector<size_t> output_;
  std::vector<std::chrono::steady_clock::time_point> next_write_warning_;
  std::array<size_t, 2> input_{};
};

}  // namespace ai_sapiens_safety_controller

PLUGINLIB_EXPORT_CLASS(ai_sapiens_safety_controller::SafetyController,
  controller_interface::ControllerInterface)
