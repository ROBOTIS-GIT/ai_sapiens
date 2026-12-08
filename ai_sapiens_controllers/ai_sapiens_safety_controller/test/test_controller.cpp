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

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <future>
#include <limits>
#include <mutex>
#include <shared_mutex>
#include <string>
#include <utility>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"

using controller_interface::CallbackReturn;
using controller_interface::return_type;

class SafetyControllerTest : public ::testing::TestWithParam<bool> {};

TEST_P(SafetyControllerTest, WritesIndependentCeilingsUsingNamedInterfaces)
{
  const bool guarded = GetParam();
  rclcpp::init(0, nullptr);
  pluginlib::ClassLoader<controller_interface::ControllerInterface> loader(
    "controller_interface", "controller_interface::ControllerInterface");
  auto ctrl = loader.createSharedInstance("ai_sapiens_safety_controller/SafetyController");
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = "safety_controller_test";
  params.controller_manager_update_rate = 1000;
  params.node_options = ctrl->define_custom_node_options();
  std::vector<double> bins(94, 20.0);
  std::fill(bins.begin() + 47, bins.end(), 8.0);
  const std::vector<std::string> fixed_gpios{
    "dxl21", "dxl22", "dxl23", "dxl24", "dxl26", "dxl31", "dxl32", "dxl33", "dxl34",
    "dxl36", "dxl41"};
  const std::vector<double> fixed_limits{
    96.33, 96.33, 96.33, 96.33, 44.27, 96.33, 96.33, 96.33, 96.33, 44.27, 96.33};
  params.node_options.parameter_overrides({
    rclcpp::Parameter("ankle_torque_guard", guarded),
    rclcpp::Parameter("joints",
      std::vector<std::string>{"left_ankle_pitch_joint", "right_ankle_pitch_joint"}),
    rclcpp::Parameter("motor_gpios", std::vector<std::string>{"dxl25", "dxl35"}),
    rclcpp::Parameter("fixed_motor_gpios", fixed_gpios),
    rclcpp::Parameter("fixed_limits_nm", fixed_limits),
    rclcpp::Parameter("yield_limits_nm", bins),
    rclcpp::Parameter("first_bin_deg", -47.), rclcpp::Parameter("bin_width_deg", 1.),
    rclcpp::Parameter("max_torque_nm", 96.33)});
  ASSERT_EQ(ctrl->init(params), return_type::OK);
  rclcpp_lifecycle::State state;
  ASSERT_EQ(ctrl->on_configure(state), CallbackReturn::SUCCESS);
  EXPECT_FALSE(ctrl->get_node()->set_parameter(rclcpp::Parameter("safety_factor", 0.5)).successful);

  std::vector<std::string> expected_commands{"dxl25/Goal Torque", "dxl35/Goal Torque"};
  for (const auto & gpio : fixed_gpios) {
    expected_commands.push_back(gpio + "/Goal Torque");
  }
  EXPECT_EQ(ctrl->command_interface_configuration().names, expected_commands);

  std::vector<std::string> expected_states;
  if (guarded) {
    expected_states = {"left_ankle_pitch_joint/position", "right_ankle_pitch_joint/position"};
  }
  EXPECT_EQ(ctrl->state_interface_configuration().names, expected_states);

  const std::array<double, 2> maxima{96.33, 96.33};
  const auto expected_ankles = [&](double left, double right) {
      return guarded ? std::array<double, 2>{left, right} : maxima;
    };
  std::array<double, 2> cap{};
  std::array<double, 2> q{-0.3, 0.3};
  std::vector<hardware_interface::CommandInterface> commands;
  std::vector<hardware_interface::StateInterface> states;
  std::vector<double> fixed_commands(fixed_gpios.size(), 0.0);
  for (size_t i = fixed_gpios.size(); i > 0; --i) {
    commands.emplace_back(fixed_gpios[i - 1], "Goal Torque", &fixed_commands[i - 1]);
  }
  for (int i : {1, 0}) {
    const std::string j = i == 0 ? "left_ankle_pitch_joint" : "right_ankle_pitch_joint";
    const std::string dxl = i == 0 ? "dxl25" : "dxl35";
    commands.emplace_back(dxl, "Goal Torque", &cap[i]);
    if (guarded) {
      states.emplace_back(j, "position", &q[i]);
    }
  }
  std::vector<hardware_interface::LoanedCommandInterface> cmd_if;
  std::vector<hardware_interface::LoanedStateInterface> state_if;
  for (auto & h : commands) {
    cmd_if.emplace_back(h);
  }
  for (auto & h : states) {
    state_if.emplace_back(h);
  }
  ctrl->assign_interfaces(std::move(cmd_if), std::move(state_if));
  const double missing = std::numeric_limits<double>::quiet_NaN();
  q[1] = missing;
  if (guarded) {
    EXPECT_EQ(ctrl->on_activate(state), CallbackReturn::FAILURE);
    q = {missing, 0.3};
    EXPECT_EQ(ctrl->on_activate(state), CallbackReturn::FAILURE);
    EXPECT_EQ(cap, (std::array<double, 2>{}));
    EXPECT_EQ(fixed_commands, std::vector<double>(fixed_gpios.size(), 0.0));
  }
  q = {-0.3, 0.0};
  ASSERT_EQ(ctrl->on_activate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(cap, expected_ankles(20, 8));

  EXPECT_EQ(fixed_commands, fixed_limits);
  std::fill(fixed_commands.begin(), fixed_commands.end(), 0.0);
  auto step = [&](double dt) {
      EXPECT_EQ(ctrl->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(dt)), return_type::OK);
      EXPECT_EQ(fixed_commands, fixed_limits);
    };
  q = {0.02, -0.3};
  {
    // Hold the left ankle handle from a different thread than update().
    std::unique_lock<std::shared_mutex> lock(commands.back().get_mutex());
    auto step_with_contention = std::async(std::launch::async, [&]() {
          return ctrl->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.001));
        });
    EXPECT_EQ(step_with_contention.get(), return_type::OK);
    EXPECT_EQ(cap, expected_ankles(20, 20));
    EXPECT_EQ(fixed_commands, fixed_limits);
  }
  step(0.0021);
  EXPECT_EQ(cap, expected_ankles(8, 20));
  for (int i = 0; i < 500; ++i) {
    step(0.001);
    ASSERT_EQ(cap, expected_ankles(8, 20));
  }
  q = {missing, 0.3};
  step(0.050);
  EXPECT_EQ(cap, expected_ankles(8, 8));
  q = {-0.3, missing};
  step(0.004);
  EXPECT_EQ(cap, expected_ankles(20, 8));
  q = {0.3, -0.3};
  step(0.001);
  EXPECT_EQ(cap, expected_ankles(8, 20));
  ASSERT_EQ(ctrl->on_deactivate(state), CallbackReturn::SUCCESS);
  if (guarded) {
    q = {missing, missing};
    EXPECT_EQ(ctrl->on_activate(state), CallbackReturn::FAILURE);
    q = {0.3, -0.3};
  }
  EXPECT_EQ(cap, expected_ankles(8, 20));
  ASSERT_EQ(ctrl->on_activate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(cap, expected_ankles(8, 20));
  ctrl->release_interfaces();
  ctrl.reset();
  rclcpp::shutdown();
}

INSTANTIATE_TEST_SUITE_P(AnkleGuardModes, SafetyControllerTest, ::testing::Bool());
