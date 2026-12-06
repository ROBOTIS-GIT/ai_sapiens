// Copyright 2026 ROBOTIS CO., LTD.
// SPDX-License-Identifier: Apache-2.0

#include "torque_guard.hpp"

#include <algorithm>
#include <array>
#include <exception>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"

namespace ai_sapiens_ankle_torque_controller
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

class AnkleTorqueController : public controller_interface::ControllerInterface
{
public:
  CallbackReturn on_init() override
  {
    try {
      rcl_interfaces::msg::ParameterDescriptor fixed;
      fixed.read_only = true;
      get_node()->declare_parameter<std::vector<std::string>>("joints", {}, fixed);
      get_node()->declare_parameter<std::vector<std::string>>("motor_gpios", {}, fixed);
      get_node()->declare_parameter<std::vector<double>>("yield_limits_nm", {}, fixed);
      get_node()->declare_parameter<double>("safety_factor", 1.0, fixed);
      for (const auto * name : {"first_bin_deg", "bin_width_deg", "max_torque_nm"})
      {
        get_node()->declare_parameter<double>(name, 0.0, fixed);
      }
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_node()->get_logger(), "Cannot declare ankle guard parameters: %s", e.what());
      return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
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
    std::copy(gpios.begin(), gpios.end(), motors_.begin());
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
    guard_ = {};
    return CallbackReturn::SUCCESS;
  }

  InterfaceConfiguration command_interface_configuration() const override
  {
    return {interface_configuration_type::INDIVIDUAL,
      {motors_[0] + "/Goal Torque", motors_[1] + "/Goal Torque"}};
  }

  InterfaceConfiguration state_interface_configuration() const override
  {
    return {interface_configuration_type::INDIVIDUAL,
      {joints_[0] + "/position", joints_[1] + "/position"}};
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    const auto commands = command_interface_configuration().names;
    const auto states = state_interface_configuration().names;
    for (size_t i = 0; i < joints_.size(); ++i) {
      output_[i] = find_interface(command_interfaces_, commands[i]);
      if (output_[i] == command_interfaces_.size()) {
        return CallbackReturn::ERROR;
      }
    }
    for (size_t i = 0; i < states.size(); ++i) {
      input_[i] = find_interface(state_interfaces_, states[i]);
      if (input_[i] == state_interfaces_.size()) {
        return CallbackReturn::ERROR;
      }
    }
    std::array<double, 2> initial{};
    for (size_t side = 0; side < joints_.size(); ++side) {
      const auto cap = read_limit(side);
      if (!cap) {
        RCLCPP_ERROR(get_node()->get_logger(), "No valid position for %s",
          joints_[side].c_str());
        return CallbackReturn::FAILURE;
      }
      initial[side] = *cap;
    }
    for (size_t side = 0; side < initial.size(); ++side) {
      if (!command_interfaces_[output_[side]].set_value(initial[side])) {
        return CallbackReturn::ERROR;
      }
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
    bool ok = true;
    for (size_t side = 0; side < joints_.size(); ++side) {
      const auto cap = read_limit(side);
      if (!cap || !command_interfaces_[output_[side]].set_value(*cap)) {
        ok = false;
      }
    }
    return ok ? return_type::OK : return_type::ERROR;
  }

private:
  std::optional<double> read_limit(size_t side)
  {
    const auto position = state_interfaces_[input_[side]].get_optional<double>();
    return guard_[side].update(profile_, position.value_or(std::numeric_limits<double>::quiet_NaN()));
  }

  std::array<std::string, 2> joints_, motors_;
  YieldProfile profile_;
  std::array<TorqueGuard, 2> guard_;
  std::array<size_t, 2> output_{};
  std::array<size_t, 2> input_{};
};

}  // namespace ai_sapiens_ankle_torque_controller

PLUGINLIB_EXPORT_CLASS(ai_sapiens_ankle_torque_controller::AnkleTorqueController,
  controller_interface::ControllerInterface)
