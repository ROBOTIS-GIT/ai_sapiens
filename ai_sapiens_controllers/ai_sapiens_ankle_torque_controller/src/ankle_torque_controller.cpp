// Copyright 2026 ROBOTIS CO., LTD.
// SPDX-License-Identifier: Apache-2.0

#include "torque_guard.hpp"

#include <algorithm>
#include <array>
#include <exception>
#include <limits>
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
constexpr size_t states_per_ankle = 4;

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
      for (const auto * name : {"first_bin_deg", "bin_width_deg", "max_velocity_rad_s", "max_torque_nm"})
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
      param("max_velocity_rad_s"),
      param("max_torque_nm")};
    if (!profile_.configure(bins, sf, settings)) {
      RCLCPP_ERROR(get_node()->get_logger(),
        "Invalid ankle torque curve, operating range or safety factor");
      return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
  }

  InterfaceConfiguration command_interface_configuration() const override
  {
    return {interface_configuration_type::INDIVIDUAL,
      {motors_[0] + "/Goal Torque", motors_[1] + "/Goal Torque"}};
  }

  InterfaceConfiguration state_interface_configuration() const override
  {
    InterfaceConfiguration config{interface_configuration_type::INDIVIDUAL, {}};
    for (size_t i = 0; i < joints_.size(); ++i) {
      config.names.insert(config.names.end(), {joints_[i] + "/position", joints_[i] + "/velocity",
        motors_[i] + "/Realtime Tick", motors_[i] + "/Goal Torque"});
    }
    return config;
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
    if (!write_zero()) {
      return CallbackReturn::ERROR;
    }
    for (size_t i = 0; i < states.size(); ++i) {
      input_[i] = find_interface(state_interfaces_, states[i]);
      if (input_[i] == state_interfaces_.size()) {
        return CallbackReturn::ERROR;
      }
    }
    guard_ = {};
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    guard_ = {};
    return write_zero() ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
  }

  return_type update(const rclcpp::Time &, const rclcpp::Duration & period) override
  {
    for (size_t side = 0; side < joints_.size(); ++side) {
      const auto read = [&](size_t field) {
        return state_interfaces_[input_[side * states_per_ankle + field]].get_optional<double>()
               .value_or(std::numeric_limits<double>::quiet_NaN());
      };
      const double cap = guard_[side].update(
        profile_, read(0), read(1), read(2), read(3), period.seconds());
      if (!command_interfaces_[output_[side]].set_value(cap)) {
        write_zero();
        return return_type::ERROR;
      }
    }
    return return_type::OK;
  }

private:
  bool write_zero()
  {
    bool ok = true;
    for (size_t i : output_) {
      if (!command_interfaces_[i].set_value(0.0)) {
        ok = false;
      }
    }
    return ok;
  }

  std::array<std::string, 2> joints_, motors_;
  YieldProfile profile_;
  std::array<TorqueGuard, 2> guard_;
  std::array<size_t, 2> output_{};
  std::array<size_t, 2 * states_per_ankle> input_{};
};

}  // namespace ai_sapiens_ankle_torque_controller

PLUGINLIB_EXPORT_CLASS(ai_sapiens_ankle_torque_controller::AnkleTorqueController,
  controller_interface::ControllerInterface)
